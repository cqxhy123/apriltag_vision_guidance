#include "settings_widget.h"

#include <QVBoxLayout>
#include <QGridLayout>
#include <QHBoxLayout>
#include <QFormLayout>
#include <QGroupBox>
#include <QScrollArea>
#include <QHash>
#include <QPushButton>

#include "serial_link.h"   // list_serial_ports()

// ─── Helpers ─────────────────────────────────────────────────────────────

static QDoubleSpinBox* makeDouble(QWidget* parent, double val,
                                   double lo, double hi, double step, int dec = 2)
{
    auto* sb = new QDoubleSpinBox(parent);
    sb->setRange(lo, hi);
    sb->setSingleStep(step);
    sb->setDecimals(dec);
    sb->setValue(val);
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

// 参数含义 tooltip（与 config/filter_config.txt 注释保持一致）
static const char* paramTip(const QString& key)
{
    static const QHash<QString, const char*> tips = {
        {"alpha_min",   "EWMA 平滑系数下限 (0~1)。置信度低时偏向此值——更平滑、抗抖动。"},
        {"alpha_max",   "EWMA 平滑系数上限 (0~1)。置信度高时接近此值——响应更快。"},
        {"vel_alpha",   "速度平滑系数 (0~1)。速度是原始位置的差分、噪声大；调大跟得快但 D 项会被噪声驱动，调小平滑但滞后。同时影响丢失外推的位移增量。"},
        {"ref_area",    "置信度归一化参考面积(px)。置信度 = min(1, 标签总面积/ref_area)。越大越保守。"},
        {"reset_n",     "连续丢失多少帧后触发滤波器暖启动复位。"},
        {"warmup_n",    "重新捕获后 alpha 渐升(恢复到正常平滑)所需帧数。"},
        {"max_rpe",     "重投影误差阈值(px)。误差超过此值的标签被拒绝参与融合。"},
        {"roi_margin",  "ROI 边距(标签包围盒倍数, 0~1)。越大越安全但检测越慢；代码内强制 ≥50px。"},
        {"roi_ff_interval", "每 N 帧强制全图检测一次，防止 ROI 漂移导致平台丢失。"},
        {"quad_decimate",   "AprilTag 降采样倍数。2 = 半分辨率；越大越快，但远距离精度下降。"},
        {"nthreads",        "AprilTag 检测并行线程数。"},
        {"refine_edges",    "是否细化标签边缘解算精度（OFF 更快）。"},
        {"pose_feedback_enabled",
         "定点自稳定用：把位姿当「量测」下行(MSG_POSE_FEEDBACK, 30B) —— 板心在机体系的位置 + "
         "机体相对板的真航向 + 时间戳 + 质量位，供飞控自己的估计器融合，补 IMU/GPS 长期漂移。"
         "与 pid_enabled 相互独立：那个是 PC 闭完位置环下发的「指令」，本项是给飞控的「量测」。"
         "外推帧照样发但 valid=0，飞控必须丢弃。"},
        {"pid_enabled",  "总开关：勾选后检测运行时下行目标姿态角帧(MSG_GUIDANCE_TARGET, 13B)。"},
        {"pid_standoff", "期望悬停距离 D(m)：pitch 通道误差 = px − D，维持相机离竖直板 D 米。"},
        {"pid_fade",     "视觉丢失时目标角回中速率(°/s)。注意是滑行不是刹停：姿态归零 = 横向力归零，飞机会保持最后的相对速度漂移，需靠遥控接手。"},
        {"pid_vel_limit","送入 D 项的速度幅值上限(m/s)，防离群尖峰。速度是原始位置的差分、噪声大，先看飞行页 vx/vy 再定。"},
        {"pid_roll_kp",  "横滚通道 Kp(deg/m)：由 平台右向偏移 py → 目标横滚。方向反则取负 —— 必须 Kp 与 Kd 同时翻，D 是相加项不是乘 Kp。"},
        {"pid_roll_ki",  "横滚通道 Ki(deg/(m·s))，消除稳态横向偏差。外推帧不积分。"},
        {"pid_roll_kd",  "横滚通道 Kd(deg/(m/s))：吃实测右向相对速度 vy，为双积分器提供阻尼。速度噪声大，从小值起调。"},
        {"pid_roll_lim", "横滚通道输出目标角限幅(°)。"},
        {"pid_pitch_kp", "俯仰通道 Kp(deg/m)：由 距离误差 px−D → 目标俯仰。方向反则取负 —— 必须 Kp 与 Kd 同时翻。"},
        {"pid_pitch_ki", "俯仰通道 Ki(deg/(m·s))，消除稳态距离偏差。外推帧不积分。"},
        {"pid_pitch_kd", "俯仰通道 Kd(deg/(m/s))：吃实测前向相对速度 vx。注意相机 Z 轴(深度)是最差的观测轴，vx 噪声最大。"},
        {"pid_pitch_lim","俯仰通道输出目标角限幅(°)。"},
        {"pid_yaw_kp",   "偏航通道 Kp(deg/°)：由 平台相对偏航 → 目标偏航(对正机头)。默认 0=停用，按现场基准标定后启用；方向反则取负。"},
        {"pid_yaw_ki",   "偏航通道 Ki(deg/(°·s))。"},
        {"pid_yaw_kd",   "偏航通道 Kd — 无效：融合只出平动速度，没有姿态角速率估计，该项恒按 0 处理。"},
        {"pid_yaw_lim",  "偏航通道输出目标角限幅(°)。"},
    };
    auto it = tips.constFind(key);
    return it != tips.cend() ? it.value() : "";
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
}

// ─── UI construction ─────────────────────────────────────────────────────

void SettingsWidget::buildUi()
{
    auto* root = new QVBoxLayout(this);
    root->setSpacing(12);
    root->setContentsMargins(16, 12, 16, 12);

    // ── Warning banner (visible only when detecting) ──────────────────
    warningLabel_ = new QLabel(
        "⚠ 检测运行中：滤波/检测参数只读；PID 与定点量测开关可改，点「应用」即时热更。");
    warningLabel_->setWordWrap(true);
    warningLabel_->setObjectName("bannerWarn");
    warningLabel_->setVisible(false);
    root->addWidget(warningLabel_);

    auto* infoLabel = new QLabel(
        "说明：改动须点「应用」才生效。PID 与定点量测开关运行中即可热更；滤波/检测运行中只读，"
        "开始检测时生效。未点应用直接开始检测，会回退到上次应用的值。");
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

    // ── Helper: group box with a compact N-column grid of "标签 [控件]" cells ──
    // 竖排一行一个参数会把 15 个参数堆成 ~670px（超过可用高度就得滚动），而左列
    // 本身有 ~700px 宽、横向全浪费。改成组内多列网格：高度降到 ~350px，且每对
    // 「标签+数值」仍然紧挨着，可读性不降。窗口再矮时滚动条仍在（安全网）。
    auto addGridGroup = [&](const QString& title, int cols,
                            std::initializer_list<std::pair<QString, QWidget*>> cells) {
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
                const QString tip = QString::fromUtf8(paramTip(c.first));
                if (!tip.isEmpty()) {
                    lbl->setToolTip(tip);
                    c.second->setToolTip(tip);
                }
            }
            h->addWidget(c.second, 1);
            grid->addWidget(cell, i / cols, i % cols);
            i++;
        }
        leftLay->addWidget(grp);
    };

    // ═══ Filter ───────────────────────────────────────────────────────
    alphaMin_  = makeDouble(formWidget, workFilter_.alpha_min,  0.0, 1.0, 0.01, 3);
    alphaMax_  = makeDouble(formWidget, workFilter_.alpha_max,  0.0, 1.0, 0.01, 3);
    velAlpha_  = makeDouble(formWidget, workFilter_.vel_alpha,  0.0, 1.0, 0.01, 3);
    refArea_   = makeDouble(formWidget, workFilter_.ref_area,   0.0, 100000.0, 100.0, 1);
    resetN_    = makeInt   (formWidget, workFilter_.reset_n,    1, 100);
    warmupN_   = makeInt   (formWidget, workFilter_.warmup_n,   1, 100);
    maxRpe_    = makeDouble(formWidget, workFilter_.max_rpe,    0.1, 20.0, 0.1, 2);
    roiMargin_ = makeDouble(formWidget, workFilter_.roi_margin, 0.0, 1.0, 0.05, 2);
    roiFF_     = makeInt   (formWidget, workFilter_.roi_full_frame_interval, 1, 1000);

    addGridGroup("滤波参数", 2, {
        {"alpha_min",  alphaMin_},
        {"alpha_max",  alphaMax_},
        {"vel_alpha",  velAlpha_},
        {"ref_area",   refArea_},
        {"reset_n",    resetN_},
        {"warmup_n",   warmupN_},
        {"max_rpe",    maxRpe_},
        {"roi_margin", roiMargin_},
        {"roi_ff_interval", roiFF_},
    });

    // ═══ Detection ────────────────────────────────────────────────────
    quadDec_  = makeDouble(formWidget, workDecimate_, 0.5, 4.0, 0.5, 1);
    nThreads_ = makeInt   (formWidget, workThreads_, 1, 16);

    refineEdges_ = new QComboBox(formWidget);
    refineEdges_->addItems({"OFF", "ON"});
    refineEdges_->setCurrentIndex(workEdges_);
    refineEdges_->setMinimumWidth(90);

    addGridGroup("检测参数", 3, {
        {"quad_decimate", quadDec_},
        {"nthreads",      nThreads_},
        {"refine_edges",  refineEdges_},
    });

    // ═══ 串口（连接参数，与检测参数一样「下次开始检测生效」）═══════════════
    // 端口必须能选：DetectionWorker 在 start() 里才开串口，而"自动"是取编号最小的
    // 那个口 —— 机器上还有别的串口（蓝牙虚拟口、板子调试口）时会连错。
    serialEnable_ = new QCheckBox("启用串口", formWidget);
    serialEnable_->setToolTip("串口总开关（这是唯一入口，菜单里那个快捷项已取消）。\n"
                              "默认关闭以保证地面安全，且**不记忆**：每次启动都回到关闭。\n"
                              "改动与端口/波特率一样，点「应用」后下次按「开始」时生效。\n"
                              "运行中要立刻停发帧，请用「启用 PID 下行」/「定点量测下行」（即时热更）。");
    serialPort_ = new QComboBox(formWidget);
    serialPort_->setMinimumWidth(110);   // 网格里只占 1/3 列宽
    serialPort_->setToolTip("USB-RF / 串口设备所在的 COM 口。\n"
                            "「自动」＝按编号取第一个能打开的口，多串口机器上可能挑错，"
                            "建议明确选中自己的设备；刚插上设备时点「刷新」重新枚举。");
    serialBaud_ = new QComboBox(formWidget);
    for (int b : {9600, 14400, 19200, 38400, 57600, 115200, 128000, 256000})
        serialBaud_->addItem(QString::number(b), b);
    serialBaud_->setToolTip("两端必须一致；USB-RF 模块自己的串口速率也要设成这个值，\n"
                            "否则 PC 显示「已连接」但对端收不到。");
    refreshPortsBtn_ = new QPushButton("刷新", formWidget);
    refreshPortsBtn_->setCursor(Qt::PointingHandCursor);
    refreshPortsBtn_->setToolTip("重新枚举系统串口（设备刚插上/刚拔掉时用）");
    connect(refreshPortsBtn_, &QPushButton::clicked, this, &SettingsWidget::onRefreshPorts);

    auto* portRow = new QWidget(formWidget);
    auto* portRowLay = new QHBoxLayout(portRow);
    portRowLay->setContentsMargins(0, 0, 0, 0);
    portRowLay->setSpacing(6);
    portRowLay->addWidget(serialPort_, 1);
    portRowLay->addWidget(refreshPortsBtn_);

    addGridGroup("串口（下次开始检测生效）", 3, {
        {"",       serialEnable_},   // 勾选框自带文字
        {"端口",   portRow},
        {"波特率", serialBaud_},
    });
    rebuildPortList();
    serialBaud_->setCurrentIndex(serialBaud_->findData(57600));

    // ═══ PID · 视觉制导（目标姿态角，可运行中热更）═══════════════════════
    auto* pidGrp = new QGroupBox("PID · 目标姿态角（视觉制导）", formWidget);
    auto* pidLay = new QVBoxLayout(pidGrp);
    pidLay->setSpacing(6);
    pidLay->setContentsMargins(10, 14, 10, 10);

    pidEnable_ = new QCheckBox("启用 PID 下行");
    pidEnable_->setToolTip(QString::fromUtf8(paramTip("pid_enabled")));

    auto* meta = new QHBoxLayout;
    meta->addWidget(pidEnable_);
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
    auto pidRow = [&](QFormLayout* f, const QString& key, QWidget* w) {
        f->addRow(key + ":", w);
        const QString tip = QString::fromUtf8(paramTip(key));
        if (tip.isEmpty()) return;
        if (auto* lbl = f->labelForField(w)) lbl->setToolTip(tip);
        w->setToolTip(tip);
    };

    pidStandoff_ = makeDouble(pidBody_, workFilter_.pid.standoff_m, 0.2, 20.0, 0.1, 2);
    pidFade_     = makeDouble(pidBody_, workFilter_.pid.fade_deg_per_s, 1.0, 180.0, 1.0, 1);
    pidVelLimit_ = makeDouble(pidBody_, workFilter_.pid.vel_limit_mps, 0.1, 20.0, 0.1, 2);
    auto* posForm = new QFormLayout;
    posForm->setSpacing(6);
    pidRow(posForm, "pid_standoff", pidStandoff_);
    pidRow(posForm, "pid_fade",     pidFade_);
    pidRow(posForm, "pid_vel_limit", pidVelLimit_);
    pidBodyLay->addLayout(posForm);

    auto channelGroup = [&](const QString& title,
                            const QString& kpKey, QDoubleSpinBox*& kp,
                            const QString& kiKey, QDoubleSpinBox*& ki,
                            const QString& kdKey, QDoubleSpinBox*& kd,
                            const QString& limKey, QDoubleSpinBox*& lim) {
        auto* g = new QGroupBox(title);
        auto* f = new QFormLayout(g);
        f->setSpacing(4);
        f->setContentsMargins(8, 14, 8, 8);
        kp  = makeDouble(g, 0.0, -60.0, 60.0, 0.5, 3);
        ki  = makeDouble(g, 0.0, 0.0, 20.0, 0.05, 3);
        kd  = makeDouble(g, 0.0, 0.0, 20.0, 0.1, 3);
        lim = makeDouble(g, 45.0, 1.0, 90.0, 1.0, 1);
        // 右列较窄：PID 数值框收窄，三通道并排才放得下
        for (QDoubleSpinBox* s : {kp, ki, kd, lim}) s->setMinimumWidth(70);
        pidRow(f, kpKey,  kp);  pidRow(f, kiKey,  ki);
        pidRow(f, kdKey,  kd);  pidRow(f, limKey, lim);
        return g;
    };

    auto* hc = new QHBoxLayout;
    hc->setSpacing(8);
    hc->addWidget(channelGroup("横滚 roll",
        "pid_roll_kp", rollKp_, "pid_roll_ki", rollKi_,
        "pid_roll_kd", rollKd_, "pid_roll_lim", rollLim_), 1);
    hc->addWidget(channelGroup("俯仰 pitch",
        "pid_pitch_kp", pitchKp_, "pid_pitch_ki", pitchKi_,
        "pid_pitch_kd", pitchKd_, "pid_pitch_lim", pitchLim_), 1);
    hc->addWidget(channelGroup("偏航 yaw",
        "pid_yaw_kp", yawKp_, "pid_yaw_ki", yawKi_,
        "pid_yaw_kd", yawKd_, "pid_yaw_lim", yawLim_), 1);
    pidBodyLay->addLayout(hc);
    pidLay->addWidget(pidBody_);
    pidLay->addStretch();   // PID 组框内纵向撑满，与左列等高

    connect(pidEnable_, &QCheckBox::toggled,
            this, &SettingsWidget::updatePidEnabledState);
    updatePidEnabledState();   // 初始（未勾选默认灰化 + 未启用提示）

    // ═══ 定点量测下行（位姿当量测，飞控侧融合；可运行中热更）═════════════
    // 与 PID 组同属右列，但完全独立：PID 是「指令」，本项是「量测」。
    auto* poseGrp = new QGroupBox("定点量测下行（定点自稳定）", formWidget);
    auto* poseLay = new QVBoxLayout(poseGrp);
    poseLay->setSpacing(6);
    poseLay->setContentsMargins(10, 14, 10, 10);

    poseEnable_ = new QCheckBox("启用 MSG_POSE_FEEDBACK 下行");
    poseEnable_->setToolTip(QString::fromUtf8(paramTip("pose_feedback_enabled")));
    // 建时即取工作值：与同组数值框（makeDouble 直接吃 workFilter_）保持一致，
    // 不依赖后面 wireUiFromWork 的调用时机。
    poseEnable_->setChecked(workFilter_.pose_feedback_enabled);
    poseLay->addWidget(poseEnable_);

    auto* poseHint = new QLabel(QString::fromUtf8(
        "把视觉位姿当「量测」下发：板心在机体系的位置 + 机体相对板航向 + 时间戳 + 质量位，"
        "由飞控自身估计器融合，补 IMU/GPS 的长期漂移。\n"
        "与 PID 组互不影响：PID 是 PC 闭位置环后下发的「指令」，本项是给飞控的「量测」；"
        "两帧都发，由飞控按当前模式订阅。\n"
        "外推帧照样下发但 valid=0 —— 外推位置是猜的，飞控必须丢弃。"));
    poseHint->setObjectName("hintText");
    poseHint->setWordWrap(true);
    poseLay->addWidget(poseHint);
    poseLay->addStretch();

    // 左右分栏：左 = 滤波+检测（上下），右 = 定点量测 + PID；两列等高、同起
    leftLay->addStretch();   // 左列内容置顶，底部留白吸收等高余量
    auto* pidCol = new QVBoxLayout;
    pidCol->addWidget(poseGrp, 0);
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
    restoreBtn_->setToolTip("将各输入框恢复出厂默认值（仍须点「应用」才生效）");
    connect(restoreBtn_, &QPushButton::clicked, this, &SettingsWidget::onRestoreDefaults);

    applyBtn_ = new QPushButton("应用");
    applyBtn_->setObjectName("applyButton");
    applyBtn_->setToolTip("保存并生效：滤波/PID 立即热更（运行中 PID 也可），检测参数下次开始检测生效");
    connect(applyBtn_, &QPushButton::clicked, this, &SettingsWidget::onApply);

    btnRow->addWidget(restoreBtn_);
    btnRow->addStretch();
    btnRow->addWidget(applyBtn_);
    root->addLayout(btnRow);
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
        roiMargin_, roiFF_, quadDec_, nThreads_, refineEdges_,
        serialEnable_, serialPort_, serialBaud_, refreshPortsBtn_   // 串口连接参数：下次开始生效
    };
    for (auto* w : editors)
        if (w) w->setEnabled(!detecting_);
    // PID 组与定点量测开关不在 editors 内 → 运行中仍可编辑。
    // vel_alpha 同样不在内（理由见上）。
    // 主「应用」始终可用：空闲全量生效；运行中把 PID(+滤波+PoseFeedback 开关) 热更进 worker。
    if (applyBtn_)    applyBtn_->setEnabled(true);
    if (restoreBtn_)  restoreBtn_->setEnabled(!detecting_);
}

// ─── Value sync ──────────────────────────────────────────────────────────

void SettingsWidget::setValues(const FilterConfig& filter, double decimate,
                               int threads, int edges)
{
    workFilter_ = filter;
    workDecimate_ = decimate;
    workThreads_ = threads;
    workEdges_ = edges;
    wireUiFromWork();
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
    if (!serialBaud_) return 57600;
    const QVariant v = serialBaud_->currentData();
    return v.isValid() ? v.toInt() : 57600;
}

bool SettingsWidget::serialEnabled() const
{
    return serialEnable_ ? serialEnable_->isChecked() : false;
}

void SettingsWidget::setSerialConfig(bool enabled, const QString& port, int baud)
{
    if (serialEnable_) serialEnable_->setChecked(enabled);
    if (serialBaud_) {
        const int bi = serialBaud_->findData(baud);
        if (bi >= 0) serialBaud_->setCurrentIndex(bi);
    }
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
    alphaMin_ ->setValue(factoryFilter_.alpha_min);
    alphaMax_ ->setValue(factoryFilter_.alpha_max);
    velAlpha_ ->setValue(factoryFilter_.vel_alpha);
    refArea_  ->setValue(factoryFilter_.ref_area);
    resetN_   ->setValue(factoryFilter_.reset_n);
    warmupN_  ->setValue(factoryFilter_.warmup_n);
    maxRpe_   ->setValue(factoryFilter_.max_rpe);
    roiMargin_->setValue(factoryFilter_.roi_margin);
    roiFF_    ->setValue(factoryFilter_.roi_full_frame_interval);
    quadDec_  ->setValue(factoryDecimate_);
    nThreads_ ->setValue(factoryThreads_);
    refineEdges_->setCurrentIndex(factoryEdges_);
    pidToUi(factoryFilter_.pid);
    poseEnable_->setChecked(factoryFilter_.pose_feedback_enabled);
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
    quadDec_  ->setValue(workDecimate_);
    nThreads_ ->setValue(workThreads_);
    refineEdges_->setCurrentIndex(workEdges_);
    pidToUi(workFilter_.pid);
    poseEnable_->setChecked(workFilter_.pose_feedback_enabled);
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

    workDecimate_ = quadDec_->value();
    workThreads_  = nThreads_->value();
    workEdges_    = refineEdges_->currentIndex();
    workFilter_.pose_feedback_enabled = poseEnable_->isChecked();
    pidFromUi(workFilter_.pid);
}

void SettingsWidget::pidToUi(const PidConfig& p)
{
    pidEnable_->setChecked(p.enabled);
    pidStandoff_->setValue(p.standoff_m);
    pidFade_->setValue(p.fade_deg_per_s);
    pidVelLimit_->setValue(p.vel_limit_mps);
    rollKp_->setValue(p.roll.kp);  rollKi_->setValue(p.roll.ki);
    rollKd_->setValue(p.roll.kd);  rollLim_->setValue(p.roll.out_limit_deg);
    pitchKp_->setValue(p.pitch.kp); pitchKi_->setValue(p.pitch.ki);
    pitchKd_->setValue(p.pitch.kd); pitchLim_->setValue(p.pitch.out_limit_deg);
    yawKp_->setValue(p.yaw.kp);    yawKi_->setValue(p.yaw.ki);
    yawKd_->setValue(p.yaw.kd);    yawLim_->setValue(p.yaw.out_limit_deg);
}

void SettingsWidget::pidFromUi(PidConfig& p)
{
    p.enabled = pidEnable_->isChecked();
    p.standoff_m = pidStandoff_->value();
    p.fade_deg_per_s = pidFade_->value();
    p.vel_limit_mps = pidVelLimit_->value();
    p.roll.kp = rollKp_->value();  p.roll.ki = rollKi_->value();
    p.roll.kd = rollKd_->value();  p.roll.out_limit_deg = rollLim_->value();
    p.pitch.kp = pitchKp_->value(); p.pitch.ki = pitchKi_->value();
    p.pitch.kd = pitchKd_->value(); p.pitch.out_limit_deg = pitchLim_->value();
    p.yaw.kp = yawKp_->value();    p.yaw.ki = yawKi_->value();
    p.yaw.kd = yawKd_->value();    p.yaw.out_limit_deg = yawLim_->value();
}

void SettingsWidget::onApply()
{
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
                "映射：俯仰 ← (px − D) 保持距离 · 横滚 ← py 对中 · 偏航默认停用(Kp=0)。\n"
                "竖直板正对约定，符号反了须 Kp 与 Kd 同时翻负号（D 是相加项，单独翻 Kp 会让 D 变正反馈）。运行中点「应用」即可热更 PID；\n"
                "未点应用直接开始检测时，将沿用上次应用的值。")
            : QString::fromUtf8(
                "PID 未启用：不会下行目标姿态角，下面参数不参与。\n"
                "需勾选此项 + 串口「发送」都开，检测时才下发 MSG_GUIDANCE_TARGET (13B)。"));
    }
}
