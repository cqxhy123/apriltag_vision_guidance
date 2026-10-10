#include "settings_widget.h"

#include <QVBoxLayout>
#include <QGridLayout>
#include <QHBoxLayout>
#include <QFormLayout>
#include <QGroupBox>
#include <QScrollArea>
#include "tooltip_text.h"
#include <QPushButton>
#include <cmath>

#include "serial_link.h"   // list_serial_ports()

// ─── Helpers ─────────────────────────────────────────────────────────────

static QDoubleSpinBox* makeDouble(QWidget* parent, double val,
                                   double lo, double hi, double step, int dec = 2)
{
    auto* sb = new QDoubleSpinBox(parent);
    sb->setRange(lo, hi);
    sb->setSingleStep(step);
    sb->setDecimals(dec);
    sb->setValue(std::isfinite(val) ? val : lo);
    sb->setMinimumWidth(100);
    return sb;
}

static QSpinBox* makeInt(QWidget* parent, int val, int lo, int hi, int step = 1)
{
    auto* sb = new QSpinBox(parent);
    sb->setRange(lo, hi);
    sb->setSingleStep(step);
    sb->setValue(val);
    sb->setMinimumWidth(90);
    return sb;
}

// ─── Construction ────────────────────────────────────────────────────────

SettingsWidget::SettingsWidget(const FilterConfig& factoryFilter,
                               double  factoryDecimate, int factoryThreads, int factoryEdges,
                               QWidget* parent)
    : QWidget(parent),
      factoryFilter_(factoryFilter),   // current config file values = factory baseline
      factoryDecimate_(factoryDecimate),
      factoryThreads_(factoryThreads),
      factoryEdges_(factoryEdges),
      workFilter_(factoryFilter),
      workDecimate_(factoryDecimate),
      workThreads_(factoryThreads),
      workEdges_(factoryEdges)
{
    buildUi();
    setValues(factoryFilter_, factoryDecimate_, factoryThreads_, factoryEdges_);
    factoryFilter_ = workFilter_;
    factoryDecimate_ = workDecimate_;
    factoryThreads_ = workThreads_;
    factoryEdges_ = workEdges_;
}

// ─── UI construction ─────────────────────────────────────────────────────

void SettingsWidget::buildUi()
{
    auto* root = new QVBoxLayout(this);
    root->setSpacing(12);
    root->setContentsMargins(16, 12, 16, 12);

    warningLabel_ = new QLabel(
        "检测运行中：制导参数可热更；飞控链路与视觉算法维护项只读。");
    warningLabel_->setWordWrap(true);
    warningLabel_->setObjectName("bannerWarn");
    warningLabel_->setVisible(false);
    root->addWidget(warningLabel_);

    auto* infoLabel = new QLabel(
        "这里只显示飞行任务所需设置。修改后点「应用」；高级控制和视觉算法参数默认折叠，"
        "没有台架数据时请保持默认值。");
    infoLabel->setWordWrap(true);
    infoLabel->setObjectName("bannerInfo");
    root->addWidget(infoLabel);

    // ── Scroll area ───────────────────────────────────────────────────
    auto* scroll = new QScrollArea(this);
    scroll->setWidgetResizable(true);
    scroll->setFrameShape(QFrame::NoFrame);
    scroll->setStyleSheet("QScrollArea { background: transparent; border: none; }");

    auto* formWidget = new QWidget(scroll);
    auto* formLayout = new QVBoxLayout(formWidget);
    formLayout->setContentsMargins(0, 0, 0, 0);
    formLayout->setSpacing(16);

    // 左列（滤波 + 检测 上下排）与右列（PID）等高并排
    auto* leftLay = new QVBoxLayout;
    leftLay->setSpacing(16);

    visionAdvancedBtn_ = new QToolButton(formWidget);
    visionAdvancedBtn_->setText("视觉算法维护（通常保持默认）");
    visionAdvancedBtn_->setCheckable(true);
    visionAdvancedBtn_->setArrowType(Qt::RightArrow);
    visionAdvancedBtn_->setToolButtonStyle(Qt::ToolButtonTextBesideIcon);
    visionAdvancedBtn_->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
    visionAdvancedBody_ = new QWidget(formWidget);
    visionAdvancedBody_->setVisible(false);
    auto* visionAdvancedLay = new QVBoxLayout(visionAdvancedBody_);
    visionAdvancedLay->setContentsMargins(0, 0, 0, 0);
    visionAdvancedLay->setSpacing(12);
    connect(visionAdvancedBtn_, &QToolButton::toggled, visionAdvancedBody_, &QWidget::setVisible);
    connect(visionAdvancedBtn_, &QToolButton::toggled, this, [this](bool open) {
        visionAdvancedBtn_->setArrowType(open ? Qt::DownArrow : Qt::RightArrow);
    });

    // ── Helper: group box with a compact N-column grid of "标签 [控件]" cells ──
    // 竖排一行一个参数会把 15 个参数堆成 ~670px（超过可用高度就得滚动），而左列
    // 本身有 ~700px 宽、横向全浪费。改成组内多列网格：高度降到 ~350px，且每对
    // 「标签+数值」仍然紧挨着，可读性不降。窗口再矮时滚动条仍在（安全网）。
    auto addGridGroup = [&](const QString& title, int cols,
                            std::initializer_list<std::pair<QString, QWidget*>> cells,
                            bool advanced = true) {
        auto* grp = new QGroupBox(title, formWidget);
        auto* grid = new QGridLayout(grp);
        grid->setHorizontalSpacing(12);
        grid->setVerticalSpacing(4);
        grid->setContentsMargins(10, 12, 10, 8);
        int i = 0;
        for (auto& c : cells) {
            auto* cell = new QWidget(grp);
            auto* h = new QHBoxLayout(cell);
            h->setContentsMargins(0, 0, 0, 0);
            h->setSpacing(6);
            // 空标签 = 控件自带文字（勾选框），不再造一个空 QLabel
            if (!c.first.isEmpty()) {
                auto* lbl = new QLabel(c.first, cell);
                h->addWidget(lbl);
                const QString tip = c.second->toolTip();
                if (!tip.isEmpty()) {
                    lbl->setToolTip(tip);
                    c.second->setToolTip(tip);
                }
            }
            h->addWidget(c.second, 1);
            grid->addWidget(cell, i / cols, i % cols);
            i++;
        }
        (advanced ? visionAdvancedLay : leftLay)->addWidget(grp);
    };

    // ═══ Filter ───────────────────────────────────────────────────────
    alphaMin_  = makeDouble(formWidget, workFilter_.alpha_min,  0.0, 1.0, 0.01, 3);
    alphaMax_  = makeDouble(formWidget, workFilter_.alpha_max,  0.0, 1.0, 0.01, 3);
    velAlpha_  = makeDouble(formWidget, workFilter_.vel_alpha,  0.0, 1.0, 0.01, 3);
    refArea_   = makeDouble(formWidget, workFilter_.ref_area,   1.0, 100000.0, 100.0, 1);
    resetN_    = makeInt   (formWidget, workFilter_.reset_n,    1, 100);
    warmupN_   = makeInt   (formWidget, workFilter_.warmup_n,   1, 100);
    maxRpe_    = makeDouble(formWidget, workFilter_.max_rpe,    0.1, 20.0, 0.1, 2);
    roiMargin_ = makeDouble(formWidget, workFilter_.roi_margin, 0.0, 1.0, 0.05, 2);
    roiFF_     = makeInt   (formWidget, workFilter_.roi_full_frame_interval, 1, 1000);
    gateEnable_= new QCheckBox("启用创新门", formWidget);
    gateEnable_->setChecked(workFilter_.gate_enabled);
    gateEnable_->setToolTip(ui_tooltips::text("gate_enabled"));
    gateSlack_ = makeDouble(formWidget, workFilter_.gate_slack_m, 0.0, 10.0, 0.1, 2);
    gateK_     = makeDouble(formWidget, workFilter_.gate_k,       0.0, 20.0, 0.5, 1);
    reacquireN_= makeInt   (formWidget, workFilter_.reacquire_n,  1, 100);
    jointPnpEnable_ = new QCheckBox("联合角点 PnP", formWidget);
    jointPnpEnable_->setChecked(workFilter_.joint_pnp_enabled);
    jointPnpEnable_->setToolTip(ui_tooltips::text("joint_pnp_enabled"));
    jointEpsPx_   = makeDouble(formWidget, workFilter_.joint_solve_eps_px, 0.0, 10.0, 0.1, 2);
    rJumpMaxDeg_  = makeDouble(formWidget, workFilter_.r_jump_max_deg,     0.0, 180.0, 1.0, 1);

    const QList<QPair<QWidget*, QString>> visionTips = {
        {alphaMin_, "alpha_min"}, {alphaMax_, "alpha_max"},
        {refArea_, "ref_area"}, {resetN_, "reset_n"}, {warmupN_, "warmup_n"},
        {maxRpe_, "max_rpe"}, {roiMargin_, "roi_margin"},
        {roiFF_, "roi_ff_interval"}, {gateSlack_, "gate_slack_m"},
        {gateK_, "gate_k"}, {reacquireN_, "reacquire_n"},
        {jointEpsPx_, "joint_solve_eps_px"}, {rJumpMaxDeg_, "r_jump_max_deg"}
    };
    for (const auto& item : visionTips)
        item.first->setToolTip(ui_tooltips::text(item.second));

    addGridGroup("融合与质量门", 2, {
        {"弱观测平滑",  alphaMin_},
        {"强观测平滑",  alphaMax_},
        {"置信面积基准", refArea_},
        {"丢失复位帧数", resetN_},
        {"恢复渐入帧数", warmupN_},
        {"重投影阈值", maxRpe_},
        {"ROI 边距", roiMargin_},
        {"全图复查间隔", roiFF_},
        {"",             gateEnable_},
        {"创新余量", gateSlack_},
        {"速度放宽系数", gateK_},
        {"重捕连续帧数", reacquireN_},
        {"",              jointPnpEnable_},
        {"双解差阈值", jointEpsPx_},
        {"旋转跳变阈值", rJumpMaxDeg_},
    });
    connect(alphaMin_, qOverload<double>(&QDoubleSpinBox::valueChanged),
            this, [this](double value) {
                if (alphaMax_->value() < value) alphaMax_->setValue(value);
            });
    connect(alphaMax_, qOverload<double>(&QDoubleSpinBox::valueChanged),
            this, [this](double value) {
                if (alphaMin_->value() > value) alphaMin_->setValue(value);
            });
    connect(gateEnable_, &QCheckBox::toggled,
            this, &SettingsWidget::updateDependencyState);
    connect(jointPnpEnable_, &QCheckBox::toggled,
            this, &SettingsWidget::updateDependencyState);

    // ═══ Detection ────────────────────────────────────────────────────
    quadDec_  = makeDouble(formWidget, workDecimate_, 0.5, 4.0, 0.5, 1);
    nThreads_ = makeInt   (formWidget, workThreads_, 1, 16);

    refineEdges_ = new QComboBox(formWidget);
    refineEdges_->addItems({"OFF", "ON"});
    refineEdges_->setCurrentIndex(workEdges_);
    refineEdges_->setMinimumWidth(90);
    quadDec_->setToolTip(ui_tooltips::text("quad_decimate"));
    nThreads_->setToolTip(ui_tooltips::text("nthreads"));
    refineEdges_->setToolTip(ui_tooltips::text("refine_edges"));

    addGridGroup("检测性能", 3, {
        {"检测降采样", quadDec_},
        {"检测线程数", nThreads_},
        {"边缘细化", refineEdges_},
    });

    // ═══ 串口（连接参数，与检测参数一样「下次开始检测生效」）═══════════════
    // 端口必须能选：DetectionWorker 在 start() 里才开串口，而"自动"是取编号最小的
    // 那个口 —— 机器上还有别的串口（蓝牙虚拟口、板子调试口）时会连错。
    serialEnable_ = new QCheckBox("启用飞控下行", formWidget);
    serialEnable_->setToolTip(ui_tooltips::text("serial_enable"));
    serialPort_ = new QComboBox(formWidget);
    serialPort_->setMinimumWidth(110);   // 网格里只占 1/3 列宽
    serialPort_->setToolTip(ui_tooltips::text("serial_port"));
    refreshPortsBtn_ = new QPushButton("刷新", formWidget);
    refreshPortsBtn_->setCursor(Qt::PointingHandCursor);
    refreshPortsBtn_->setToolTip(ui_tooltips::text("serial_refresh"));
    connect(refreshPortsBtn_, &QPushButton::clicked, this, &SettingsWidget::onRefreshPorts);

    auto* portRow = new QWidget(formWidget);
    portRow->setToolTip(ui_tooltips::text("serial_port"));
    auto* portRowLay = new QHBoxLayout(portRow);
    portRowLay->setContentsMargins(0, 0, 0, 0);
    portRowLay->setSpacing(6);
    portRowLay->addWidget(serialPort_, 1);
    portRowLay->addWidget(refreshPortsBtn_);

    auto* linkContract = new QLabel("V3 自动 · 115200 8N1 · AUX1 授权 · 油门保持人工", formWidget);
    linkContract->setObjectName("hintText");
    linkContract->setWordWrap(true);
    addGridGroup("飞控链路（下次开始检测生效）", 2, {
        {"",       serialEnable_},   // 勾选框自带文字
        {"端口",   portRow},
        {"",       linkContract},
    }, false);
    rebuildPortList();
    leftLay->addWidget(visionAdvancedBtn_);
    leftLay->addWidget(visionAdvancedBody_);

    // ═══ PID · 视觉制导（roll/pitch 目标角 + yaw 目标角速度，可热更）══════
    auto* pidGrp = new QGroupBox("视觉制导", formWidget);
    auto* pidLay = new QVBoxLayout(pidGrp);
    pidLay->setSpacing(6);
    pidLay->setContentsMargins(10, 14, 10, 10);

    pidEnable_ = new QCheckBox("启用视觉制导");
    pidEnable_->setToolTip(ui_tooltips::text("pid_enabled"));

    auto* meta = new QHBoxLayout;
    meta->addWidget(pidEnable_);
    auto* protocolNote = new QLabel("协议由系统自动管理（V3）");
    protocolNote->setObjectName("hintText");
    meta->addWidget(protocolNote);
    meta->addStretch();
    pidLay->addLayout(meta);

    // 提示语常亮，随勾选切换：未启用时说明为何要开（而非展示映射）
    pidHint_ = new QLabel;
    pidHint_->setObjectName("hintText");
    pidHint_->setWordWrap(true);
    pidLay->addWidget(pidHint_);

    // 参数主体容器：pid_enabled 不勾时整体灰化，避免误以为改了会生效
    pidBody_ = new QWidget(pidGrp);
    auto* pidBodyLay = new QVBoxLayout(pidBody_);
    pidBodyLay->setSpacing(6);
    pidBodyLay->setContentsMargins(0, 0, 0, 0);

    // 行 label + 编辑框 tooltip（key 驱动，与 config 键一致）
    auto pidRow = [&](QFormLayout* f, const QString& label,
                      const QString& key, QWidget* w) {
        f->addRow(label + ":", w);
        const QString tip = ui_tooltips::text(key);
        if (tip.isEmpty()) return;
        if (auto* lbl = f->labelForField(w)) lbl->setToolTip(tip);
        w->setToolTip(tip);
    };

    pidStandoff_ = makeDouble(pidBody_, workFilter_.pid.standoff_m, 0.2, 20.0, 0.1, 2);
    pidFade_     = makeDouble(pidBody_, workFilter_.pid.fade_deg_per_s, 1.0, 180.0, 1.0, 1);
    pidVelLimit_ = makeDouble(pidBody_, workFilter_.pid.vel_limit_mps, 0.1, 20.0, 0.1, 2);
    pidMinTags_  = makeInt   (pidBody_, workFilter_.pid.min_tags, 1, 13);
    auto* posForm = new QFormLayout;
    posForm->setSpacing(6);
    pidRow(posForm, "目标距离 (m)", "pid_standoff", pidStandoff_);
    pidRow(posForm, "最低可靠标签数", "pid_min_tags", pidMinTags_);
    pidBodyLay->addLayout(posForm);

    controlAdvancedBtn_ = new QToolButton(pidBody_);
    controlAdvancedBtn_->setText("控制整定（台架调试）");
    controlAdvancedBtn_->setCheckable(true);
    controlAdvancedBtn_->setArrowType(Qt::RightArrow);
    controlAdvancedBtn_->setToolButtonStyle(Qt::ToolButtonTextBesideIcon);
    controlAdvancedBtn_->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
    controlAdvancedBody_ = new QWidget(pidBody_);
    controlAdvancedBody_->setVisible(false);
    auto* controlAdvancedLay = new QVBoxLayout(controlAdvancedBody_);
    controlAdvancedLay->setContentsMargins(0, 0, 0, 0);
    controlAdvancedLay->setSpacing(8);
    connect(controlAdvancedBtn_, &QToolButton::toggled,
            controlAdvancedBody_, &QWidget::setVisible);
    connect(controlAdvancedBtn_, &QToolButton::toggled, this, [this](bool open) {
        controlAdvancedBtn_->setArrowType(open ? Qt::DownArrow : Qt::RightArrow);
    });

    auto* dynamicsForm = new QFormLayout;
    dynamicsForm->setSpacing(6);
    pidRow(dynamicsForm, "丢失回中速率 (deg/s)", "pid_fade", pidFade_);
    pidRow(dynamicsForm, "D 项速度限幅 (m/s)", "pid_vel_limit", pidVelLimit_);
    pidRow(dynamicsForm, "速度平滑", "vel_alpha", velAlpha_);
    controlAdvancedLay->addLayout(dynamicsForm);

    auto* tuningHint = new QLabel(
        "先以 Kp 建立方向和响应，再从小到大增加 Kd 抑制摆动；改变速度平滑会同时改变 D 项噪声与滞后。"
        "横滚/俯仰共用最大倾角，偏航 Kp=0 表示停用。", controlAdvancedBody_);
    tuningHint->setObjectName("hintText");
    tuningHint->setWordWrap(true);
    controlAdvancedLay->addWidget(tuningHint);

    // 通道行为由类型决定，避免显示标题增加英文后漏掉限幅或露出无效参数。
    enum class PidAxis { Roll, Pitch, Yaw };
    auto channelGroup = [&](PidAxis axis, const QString& title) {
        const bool isYaw = axis == PidAxis::Yaw;
        const QString key = axis == PidAxis::Roll ? "pid_roll"
                          : axis == PidAxis::Pitch ? "pid_pitch" : "pid_yaw";
        auto* g = new QGroupBox(title);
        auto* f = new QFormLayout(g);
        f->setSpacing(4);
        f->setContentsMargins(8, 14, 8, 8);
        auto* kp = makeDouble(g, 0.0, -60.0, 60.0, 0.5, 3);
        kp->setMinimumWidth(70);
        pidRow(f, "响应 Kp", key + "_kp", kp);
        QDoubleSpinBox* ki = nullptr;
        QDoubleSpinBox* kd = nullptr;
        if (!isYaw) {
            ki = makeDouble(g, 0.0, -20.0, 20.0, 0.05, 3);
            kd = makeDouble(g, 0.0, -20.0, 20.0, 0.1, 3);
            ki->setMinimumWidth(70);
            kd->setMinimumWidth(70);
            pidRow(f, "消除静差 Ki", key + "_ki", ki);
            pidRow(f, "阻尼 Kd", key + "_kd", kd);
        }
        if (axis == PidAxis::Roll) {
            rollKp_ = kp; rollKi_ = ki; rollKd_ = kd;
        } else if (axis == PidAxis::Pitch) {
            pitchKp_ = kp; pitchKi_ = ki; pitchKd_ = kd;
        } else {
            yawKp_ = kp;
            yawLim_ = makeDouble(g, workFilter_.pid.yaw.out_limit, 1.0, 45.0, 0.5, 1);
            yawLim_->setMinimumWidth(70);
            pidRow(f, "最大角速度 (deg/s)", "pid_yaw_lim", yawLim_);
        }
        return g;
    };

    // 只保留一个倾角输入框，应用时同时写入横滚与俯仰的单轴限幅。
    rollLim_ = makeDouble(controlAdvancedBody_,
        qMin(workFilter_.pid.roll.out_limit, workFilter_.pid.pitch.out_limit),
        0.5, 30.0, 0.5, 1);
    pidRow(dynamicsForm, "横滚/俯仰单轴限幅 (deg)", "pid_roll_lim", rollLim_);

    auto* hc = new QHBoxLayout;
    hc->setSpacing(8);
    hc->addWidget(channelGroup(PidAxis::Roll, "横滚 roll"), 1);
    hc->addWidget(channelGroup(PidAxis::Pitch, "俯仰 pitch"), 1);
    hc->addWidget(channelGroup(PidAxis::Yaw, "偏航 yaw"), 1);
    controlAdvancedLay->addLayout(hc);
    pidBodyLay->addWidget(controlAdvancedBtn_);
    pidBodyLay->addWidget(controlAdvancedBody_);
    pidLay->addWidget(pidBody_);
    pidLay->addStretch();   // PID 组框内纵向撑满，与左列等高

    connect(pidEnable_, &QCheckBox::toggled,
            this, &SettingsWidget::updatePidEnabledState);
    updatePidEnabledState();   // 初始（未勾选默认灰化 + 未启用提示）

    // 左右分栏：左 = 飞控链路/视觉维护，右 = 视觉制导；两列等高、同起
    leftLay->addStretch();   // 左列内容置顶，底部留白吸收等高余量
    auto* pidCol = new QVBoxLayout;
    pidCol->addWidget(pidGrp, 1);   // PID 组框拉伸至与左列同高

    auto* hRow = new QHBoxLayout;
    hRow->setSpacing(16);
    hRow->addLayout(leftLay, 1);
    hRow->addLayout(pidCol, 1);
    formLayout->addLayout(hRow);

    scroll->setWidget(formWidget);
    root->addWidget(scroll, 1);

    // ── Bottom buttons (Apply emits applied(); Restore only resets UI) ─
    auto* btnRow = new QHBoxLayout;
    btnRow->setSpacing(10);

    restoreBtn_ = new QPushButton("恢复默认");
    restoreBtn_->setToolTip(ui_tooltips::text("restore"));
    connect(restoreBtn_, &QPushButton::clicked, this, &SettingsWidget::onRestoreDefaults);

    applyBtn_ = new QPushButton("应用");
    applyBtn_->setObjectName("applyButton");
    applyBtn_->setToolTip(ui_tooltips::text("apply"));
    connect(applyBtn_, &QPushButton::clicked, this, &SettingsWidget::onApply);

    btnRow->addWidget(restoreBtn_);
    btnRow->addStretch();
    btnRow->addWidget(applyBtn_);
    root->addLayout(btnRow);
    updateDependencyState();
}

// ─── Lock ────────────────────────────────────────────────────────────────

void SettingsWidget::setDetecting(bool detecting)
{
    if (detecting_ == detecting) return;
    detecting_ = detecting;
    warningLabel_->setVisible(detecting);
    applyLock();
}

void SettingsWidget::applyLock()
{
    // velAlpha_ 不在锁内：FusionPipeline::updateConfig 只替换参数、保留滤波状态，
    // 运行中改它不会让融合状态跳变；而它正是台架调 kd 时要对着 vx/vy 反复试的旋钮，
    // 锁住会逼用户每改一次就停一次检测、丢掉实时读数。
    QList<QWidget*> editors = {
        alphaMin_, alphaMax_, refArea_, resetN_, warmupN_, maxRpe_,
        roiMargin_, roiFF_, gateEnable_, gateSlack_, gateK_, reacquireN_,
        jointPnpEnable_, jointEpsPx_, rJumpMaxDeg_,
        quadDec_, nThreads_, refineEdges_,
        serialEnable_, serialPort_, refreshPortsBtn_
    };
    for (auto* w : editors)
        if (w) w->setEnabled(!detecting_);
    // PID 组不在 editors 内 → 运行中仍可编辑。
    // vel_alpha 同样不在内（理由见上）。
    // 主「应用」始终可用：空闲全量生效；运行中把 PID 与速度平滑参数热更进 worker。
    if (applyBtn_)    applyBtn_->setEnabled(true);
    if (restoreBtn_)  restoreBtn_->setEnabled(!detecting_);
    updateDependencyState();
}

void SettingsWidget::updateDependencyState()
{
    const bool visionEditable = !detecting_;
    const bool gateOn = visionEditable && gateEnable_ && gateEnable_->isChecked();
    const QList<QWidget*> gateEditors = {gateSlack_, gateK_, reacquireN_};
    for (QWidget* w : gateEditors)
        if (w) w->setEnabled(gateOn);

    const bool pnpOn = visionEditable && jointPnpEnable_ && jointPnpEnable_->isChecked();
    const QList<QWidget*> pnpEditors = {jointEpsPx_, rJumpMaxDeg_};
    for (QWidget* w : pnpEditors)
        if (w) w->setEnabled(pnpOn);
}

// ─── Value sync ──────────────────────────────────────────────────────────

void SettingsWidget::setValues(const FilterConfig& filter, double decimate,
                               int threads, int edges)
{
    workFilter_ = filter;
    // 历史设置可能超范围或非有限。控件负责范围/精度，工作副本必须取同一值。
    const FilterConfig defaults;
    const auto finite = [](double& value, double fallback) {
        if (!std::isfinite(value)) value = fallback;
    };
    for (auto member : {&FilterConfig::alpha_min, &FilterConfig::alpha_max,
                       &FilterConfig::vel_alpha, &FilterConfig::ref_area,
                       &FilterConfig::max_rpe, &FilterConfig::roi_margin,
                       &FilterConfig::gate_slack_m, &FilterConfig::gate_k,
                       &FilterConfig::joint_solve_eps_px, &FilterConfig::r_jump_max_deg})
        finite(workFilter_.*member, defaults.*member);
    finite(workFilter_.pid.standoff_m, defaults.pid.standoff_m);
    finite(workFilter_.pid.fade_deg_per_s, defaults.pid.fade_deg_per_s);
    finite(workFilter_.pid.vel_limit_mps, defaults.pid.vel_limit_mps);
    for (auto member : {&PidConfig::roll, &PidConfig::pitch, &PidConfig::yaw}) {
        auto& tuning = workFilter_.pid.*member;
        const auto& fallback = defaults.pid.*member;
        finite(tuning.kp, fallback.kp);
        finite(tuning.ki, fallback.ki);
        finite(tuning.kd, fallback.kd);
        finite(tuning.out_limit, fallback.out_limit);
    }
    workFilter_.pose_feedback_enabled = false;
    workFilter_.guidance_v2_enabled = true;
    workFilter_.guidance_v3_enabled = true;
    workDecimate_ = std::isfinite(decimate) ? decimate : 1.0;
    workThreads_ = threads;
    workEdges_ = edges == 0 ? 0 : 1;
    wireUiFromWork();
    wireUiToWork();
}

// ─── 串口连接参数 ─────────────────────────────────────────────────────────

void SettingsWidget::rebuildPortList()
{
    const QString keep = serialPort();   // 当前选择（还没建项时 getter 返回 "auto"）
    serialPort_->clear();
    serialPort_->addItem("自动（首个可用）", QString("auto"));
    for (const auto& p : list_serial_ports())
        serialPort_->addItem(QString::fromStdString(p), QString::fromStdString(p));

    int idx = serialPort_->findData(keep);
    if (idx < 0 && keep != "auto") {
        // 选中的口当前不在线（设备拔了）：保留这一条并标注，别静默改成别的口
        serialPort_->addItem(keep + "（当前不在线）", keep);
        idx = serialPort_->count() - 1;
    }
    serialPort_->setCurrentIndex(idx < 0 ? 0 : idx);
}

void SettingsWidget::onRefreshPorts()
{
    rebuildPortList();
}

QString SettingsWidget::serialPort() const
{
    if (!serialPort_) return QString("auto");
    const QVariant v = serialPort_->currentData();
    return v.isValid() ? v.toString() : QString("auto");
}

int SettingsWidget::serialBaud() const
{
    return 115200;
}

bool SettingsWidget::serialEnabled() const
{
    return serialEnable_ ? serialEnable_->isChecked() : false;
}

void SettingsWidget::setSerialConfig(bool enabled, const QString& port, int baud)
{
    Q_UNUSED(baud);
    if (serialEnable_) serialEnable_->setChecked(enabled);
    if (!serialPort_) return;
    rebuildPortList();                 // 端口列表按当前系统状态重建
    const QString want = port.isEmpty() ? QString("auto") : port;
    int idx = serialPort_->findData(want);
    if (idx < 0) {                     // 注册表里存的口已不在线 → 补一条并选中
        serialPort_->addItem(want + "（当前不在线）", want);
        idx = serialPort_->count() - 1;
    }
    serialPort_->setCurrentIndex(idx);
}

void SettingsWidget::wireToDefaults()
{
    serialEnable_->setChecked(false);
    serialPort_->setCurrentIndex(serialPort_->findData(QString("auto")));
    alphaMin_ ->setValue(factoryFilter_.alpha_min);
    alphaMax_ ->setValue(factoryFilter_.alpha_max);
    velAlpha_ ->setValue(factoryFilter_.vel_alpha);
    refArea_  ->setValue(factoryFilter_.ref_area);
    resetN_   ->setValue(factoryFilter_.reset_n);
    warmupN_  ->setValue(factoryFilter_.warmup_n);
    maxRpe_   ->setValue(factoryFilter_.max_rpe);
    roiMargin_->setValue(factoryFilter_.roi_margin);
    roiFF_    ->setValue(factoryFilter_.roi_full_frame_interval);
    gateEnable_->setChecked(factoryFilter_.gate_enabled);
    gateSlack_ ->setValue(factoryFilter_.gate_slack_m);
    gateK_     ->setValue(factoryFilter_.gate_k);
    reacquireN_->setValue(factoryFilter_.reacquire_n);
    jointPnpEnable_->setChecked(factoryFilter_.joint_pnp_enabled);
    jointEpsPx_  ->setValue(factoryFilter_.joint_solve_eps_px);
    rJumpMaxDeg_ ->setValue(factoryFilter_.r_jump_max_deg);
    quadDec_  ->setValue(factoryDecimate_);
    nThreads_ ->setValue(factoryThreads_);
    refineEdges_->setCurrentIndex(factoryEdges_);
    pidToUi(factoryFilter_.pid);
    updateDependencyState();
}

void SettingsWidget::wireUiFromWork()
{
    alphaMin_ ->setValue(workFilter_.alpha_min);
    alphaMax_ ->setValue(workFilter_.alpha_max);
    velAlpha_ ->setValue(workFilter_.vel_alpha);
    refArea_  ->setValue(workFilter_.ref_area);
    resetN_   ->setValue(workFilter_.reset_n);
    warmupN_  ->setValue(workFilter_.warmup_n);
    maxRpe_   ->setValue(workFilter_.max_rpe);
    roiMargin_->setValue(workFilter_.roi_margin);
    roiFF_    ->setValue(workFilter_.roi_full_frame_interval);
    gateEnable_->setChecked(workFilter_.gate_enabled);
    gateSlack_ ->setValue(workFilter_.gate_slack_m);
    gateK_     ->setValue(workFilter_.gate_k);
    reacquireN_->setValue(workFilter_.reacquire_n);
    jointPnpEnable_->setChecked(workFilter_.joint_pnp_enabled);
    jointEpsPx_  ->setValue(workFilter_.joint_solve_eps_px);
    rJumpMaxDeg_ ->setValue(workFilter_.r_jump_max_deg);
    quadDec_  ->setValue(workDecimate_);
    nThreads_ ->setValue(workThreads_);
    refineEdges_->setCurrentIndex(workEdges_);
    pidToUi(workFilter_.pid);
    updateDependencyState();
}

void SettingsWidget::wireUiToWork()
{
    workFilter_.alpha_min  = alphaMin_->value();
    workFilter_.alpha_max  = alphaMax_->value();
    workFilter_.vel_alpha  = velAlpha_->value();
    workFilter_.ref_area   = refArea_->value();
    workFilter_.reset_n    = resetN_->value();
    workFilter_.warmup_n   = warmupN_->value();
    workFilter_.max_rpe    = maxRpe_->value();
    workFilter_.roi_margin = roiMargin_->value();
    workFilter_.roi_full_frame_interval = roiFF_->value();
    workFilter_.gate_enabled = gateEnable_->isChecked();
    workFilter_.gate_slack_m = gateSlack_->value();
    workFilter_.gate_k       = gateK_->value();
    workFilter_.reacquire_n  = reacquireN_->value();
    workFilter_.joint_pnp_enabled  = jointPnpEnable_->isChecked();
    workFilter_.joint_solve_eps_px = jointEpsPx_->value();
    workFilter_.r_jump_max_deg     = rJumpMaxDeg_->value();

    workDecimate_ = quadDec_->value();
    workThreads_  = nThreads_->value();
    workEdges_    = refineEdges_->currentIndex();
    workFilter_.pose_feedback_enabled = false;
    workFilter_.guidance_v2_enabled    = true;
    workFilter_.guidance_v3_enabled    = true;
    pidFromUi(workFilter_.pid);
}

void SettingsWidget::pidToUi(const PidConfig& p)
{
    pidEnable_->setChecked(p.enabled);
    pidStandoff_->setValue(p.standoff_m);
    pidFade_->setValue(p.fade_deg_per_s);
    pidVelLimit_->setValue(p.vel_limit_mps);
    pidMinTags_->setValue(p.min_tags);
    rollKp_->setValue(p.roll.kp);  rollKi_->setValue(p.roll.ki);
    rollKd_->setValue(p.roll.kd);
    const double sharedTiltLimit = qMin(p.roll.out_limit, p.pitch.out_limit);
    rollLim_->setValue(sharedTiltLimit);
    pitchKp_->setValue(p.pitch.kp); pitchKi_->setValue(p.pitch.ki);
    pitchKd_->setValue(p.pitch.kd);
    yawKp_->setValue(p.yaw.kp);
    yawLim_->setValue(p.yaw.out_limit);
}

void SettingsWidget::pidFromUi(PidConfig& p)
{
    p.enabled = pidEnable_->isChecked();
    p.standoff_m = pidStandoff_->value();
    p.fade_deg_per_s = pidFade_->value();
    p.vel_limit_mps = pidVelLimit_->value();
    p.min_tags = pidMinTags_->value();
    p.roll.kp = rollKp_->value();  p.roll.ki = rollKi_->value();
    p.roll.kd = rollKd_->value();  p.roll.out_limit = rollLim_->value();
    p.pitch.kp = pitchKp_->value(); p.pitch.ki = pitchKi_->value();
    p.pitch.kd = pitchKd_->value(); p.pitch.out_limit = rollLim_->value();
    p.yaw.kp = yawKp_->value();    p.yaw.ki = 0.0;
    p.yaw.kd = 0.0;                p.yaw.out_limit = yawLim_->value();
}

void SettingsWidget::onApply()
{
    // 默认按钮/键盘触发应用时，先提交仍在编辑的数字文本。
    for (auto* editor : findChildren<QAbstractSpinBox*>()) editor->interpretText();
    wireUiToWork();
    emit applied();
}

void SettingsWidget::onRestoreDefaults()
{
    wireToDefaults();
}

void SettingsWidget::updatePidEnabledState()
{
    const bool on = pidEnable_ && pidEnable_->isChecked();
    if (pidBody_) pidBody_->setEnabled(on);   // 未勾选 → 参数区灰化
    if (pidHint_) {
        pidHint_->setText(on
            ? QString::fromUtf8(
                "映射：俯仰角 ← (px − D) 保持距离 · 横滚角 ← py 对中 · 偏航误差 → 目标角速率（默认 Kp=0）。\n"
                "竖直板正对约定，符号反了须 Kp 与 Kd 同时翻负号（D 是相加项，单独翻 Kp 会让 D 变正反馈）。运行中点「应用」即可热更 PID；\n"
                "未点应用直接开始检测时，将沿用上次应用的值。")
            : QString::fromUtf8(
                "制导未启用：不会下行姿态/偏航速率指令，下面参数不参与。\n"
                "需同时启用飞控下行并完成可靠视觉锁定，才会发送 V3 MSG_GUIDANCE_TARGET；油门始终由遥控器独立控制。"));
    }
}
