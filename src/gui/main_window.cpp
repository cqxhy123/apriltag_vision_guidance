#include "main_window.h"
#include "serial_panel.h"
#include "theme.h"
#include "platform_utils.h"
#include "help_guide.h"

#include <QApplication>
#include <QCoreApplication>
#include <QDateTime>
#include <QStringList>
#include <QMessageBox>
#include <QDialog>
#include <QFile>
#include <QPushButton>
#include <QStyle>
#include <QPixmap>
#include <QPainter>
#include <QPolygon>
#include <QIcon>
#include <algorithm>
#include <chrono>
#include <QStackedWidget>
#include <QHBoxLayout>
#include <QVBoxLayout>
#include <QButtonGroup>
#include <QTimer>

#include "device_picker_dialog.h"
#include "device_store.h"
#include "serial_link.h"     // list_serial_ports()（未启用时的串口提示）
#include "settings_widget.h"
#include "monitor_page.h"
#include "pose_3d_widget.h"
#include "qt_meta_types.h"

// ─── Icon helper — flat linear glyphs drawn on a pixmap (no system media icons) ──
namespace {
// GUI 每帧耗时计量：per-frame 槽各自把自己在 GUI 线程上花掉的毫秒累加给
// MainWindow::guiCostAccMs_（由 onStatusChanged 结算成滑动平均，见其注释）。
struct ScopedGuiCost {
    double* acc;
    std::chrono::steady_clock::time_point t0 = std::chrono::steady_clock::now();
    explicit ScopedGuiCost(double* a) : acc(a) {}
    ~ScopedGuiCost()
    {
        *acc += std::chrono::duration<double, std::milli>(
                    std::chrono::steady_clock::now() - t0).count();
    }
};

QIcon tintedIcon(const QString& shape, const QColor& color)
{
    // Device-pixel-ratio aware so glyphs stay crisp on high-DPI displays.
    qreal dpr = qApp ? qApp->devicePixelRatio() : 1.0;
    int size = token::iconSize(dpr);
    QPixmap pm(size, size);
    pm.setDevicePixelRatio(dpr);
    pm.fill(Qt::transparent);
    {
        QPainter p(&pm);
        p.setRenderHint(QPainter::Antialiasing, true);
        p.setPen(Qt::NoPen);
        p.setBrush(color);
        if (shape == "play") {
            QPolygonF tri;
            tri << QPointF(size * 0.32, size * 0.22)
                << QPointF(size * 0.32, size * 0.78)
                << QPointF(size * 0.76, size * 0.50);
            p.drawPolygon(tri);
        } else if (shape == "stop") {
            p.drawRoundedRect(QRectF(size * 0.26, size * 0.26,
                                     size * 0.48, size * 0.48), 2.0, 2.0);
        } else if (shape == "columns") {
            p.drawRoundedRect(QRectF(size * 0.16, size * 0.22,
                                     size * 0.30, size * 0.56), 2.0, 2.0);
            p.drawRoundedRect(QRectF(size * 0.54, size * 0.22,
                                     size * 0.30, size * 0.56), 2.0, 2.0);
        }
    }
    return QIcon(pm);
}
}

MainWindow::MainWindow(QWidget* parent)
    : QMainWindow(parent)
{
    setMinimumSize(1100, 720);
    resize(1500, 880);
    loadConfigFiles();
    setupUi();
    setupMenus();
    setupWorker();
    loadSettings();
    applyTheme();

    // 空闲时也刷新端口提示；否则 USB 插拔后状态栏会一直显示启动时的枚举结果。
    auto* portHintTimer = new QTimer(this);
    portHintTimer->setInterval(2500);
    connect(portHintTimer, &QTimer::timeout, this, [this]() {
        if (lastState_ == DetectionStatus::Idle) {
            DetectionStatus idle;
            renderSerialState(idle);
        }
    });
    portHintTimer->start();

    // Ops shortcut: launch straight into the flight monitor (--flight).
    if (QCoreApplication::arguments().contains("--flight"))
        setFlightMode(true);

    // Re-apply token-driven colours that live outside the QSS whenever the
    // theme flips (GL clear colour, HUD palette).
    connect(this, &MainWindow::themeChanged, this, [this]() {
        if (pose3D_)       pose3D_->applyTheme();
        if (flightPose3D_) flightPose3D_->applyTheme();
    });
}

MainWindow::~MainWindow()
{
    saveSettings();

    if (worker_) {
        QMetaObject::invokeMethod(worker_, "stop", Qt::BlockingQueuedConnection);
    }

    if (workerThread_) {
        workerThread_->quit();
        workerThread_->wait(5000);
    }
}

// ─── Config loading ─────────────────────────────────────────────────────

void MainWindow::loadConfigFiles()
{
    // Load filter config as factory baseline
    FilterConfig fc;
    if (read_filter_config(resolvePath("config/filter_config.txt"), fc)) {
        filterDefaults_ = fc;
    } else {
        filterDefaults_ = FilterConfig{};  // hardcoded defaults
    }
    workFilter_ = filterDefaults_;
}

// ─── Layout ───────────────────────────────────────────────────────────

void MainWindow::setupUi()
{
    // Container: content + status bar
    auto* container = new QWidget(this);
    auto* rootLayout = new QVBoxLayout(container);
    rootLayout->setContentsMargins(0, 0, 0, 0);
    rootLayout->setSpacing(0);

    // ═══ System Bar — LIVE metrics ribbon ═════════════════════════
    setupSystemBar(rootLayout);

    // ═══ Mode pages: Debug | Flight ═══════════════════════════════════
    modeStack_ = new QStackedWidget(container);

    // ─────────────── Debug page (index 0) — tools + bottom PIP strip ───
    auto* debugPage = new QWidget;
    auto* debugH = new QHBoxLayout(debugPage);
    debugH->setContentsMargins(0, 0, 0, 0);
    debugH->setSpacing(0);

    // Left rail — the two tool pages (参数 / 串口)
    auto* rail = new QWidget;
    rail->setObjectName("rail");
    rail->setFixedWidth(100);
    auto* railLay = new QVBoxLayout(rail);
    railLay->setContentsMargins(10, 12, 10, 12);
    railLay->setSpacing(6);

    auto addRailBtn = [&](const QString& text, QPushButton** out) {
        auto* b = new QPushButton(text);
        b->setObjectName("railBtn");
        b->setCursor(Qt::PointingHandCursor);
        b->setCheckable(true);
        if (out) *out = b;
        railLay->addWidget(b);
        return b;
    };
    auto* railGrp = new QButtonGroup(this);
    railGrp->setExclusive(true);
    addRailBtn("参数", &railView_[0]);
    addRailBtn("串口", &railView_[1]);
    for (int i = 0; i < 2; i++) {
        railGrp->addButton(railView_[i]);
        connect(railView_[i], &QPushButton::clicked, this, [this, i]() { setDebugView(i); });
    }
    railLay->addStretch(1);

    // Main column: tool pages on top, live-camera + 3D PIP strip below.
    auto* rightCol = new QWidget(debugPage);
    auto* rightLay = new QVBoxLayout(rightCol);
    rightLay->setContentsMargins(0, 0, 0, 0);
    rightLay->setSpacing(0);

    // 调试页只有两个工具页：参数 / 串口。标定不再有常驻页 —— 它只在
    // 「开始 → 设备选择器 → 新建设备/重新标定」链里由 CalibrationDialog 发起。
    debugStack_ = new QStackedWidget(debugPage);
    settingsWiz_    = new SettingsWidget(filterDefaults_, 1.0, 2, 1, debugStack_);
    serialPanel_    = new SerialPanel(debugStack_);
    debugStack_->addWidget(settingsWiz_);      // index 0 — 参数
    debugStack_->addWidget(serialPanel_);      // index 1 — 串口
    rightLay->addWidget(debugStack_, 1);

    auto* pipStrip = new QWidget(rightCol);
    pipStrip->setMaximumHeight(190);
    auto* pipLay = new QHBoxLayout(pipStrip);
    pipLay->setContentsMargins(8, 4, 8, 6);
    pipLay->setSpacing(10);
    videoWidgetA_ = new VideoWidget(pipStrip);
    pose3D_       = new Pose3DWidget(pipStrip);
    videoWidgetA_->setFixedSize(320, 176);
    pose3D_->setFixedSize(320, 176);
    pipLay->addWidget(videoWidgetA_);
    pipLay->addWidget(pose3D_);
    pipLay->addStretch(1);
    rightLay->addWidget(pipStrip, 0);

    debugH->addWidget(rail);
    debugH->addWidget(rightCol, 1);
    modeStack_->addWidget(debugPage);

    // ─────────────── Flight page (index 1) — real-time monitor only ───
    flightMonitor_ = new MonitorPage(modeStack_);
    flightPose3D_ = flightMonitor_->pose();
    flightCamPiP_ = flightMonitor_->pip();
    modeStack_->addWidget(flightMonitor_);

    modeStack_->setCurrentIndex(0);   // default Debug view
    rootLayout->addWidget(modeStack_, 1);

    railView_[0]->setChecked(true);   // default: 参数
    setDebugView(0);

    // ── Status bar — flat bar ────────────────────────────────────────
    statusBar()->setObjectName("statusBar");

    auto* leftGroup = new QWidget;
    auto* leftLayout = new QHBoxLayout(leftGroup);
    leftLayout->setContentsMargins(0, 0, 0, 0);
    leftLayout->setSpacing(0);

    distLabel_ = new QLabel("-- m");
    distLabel_->setObjectName("statusDist");
    distLabel_->setToolTip("相机到竖直板的垂直距离(沿光轴) ≈ 前向 px；与 PID 期望悬停 D 对照（EWMA 滤波后）");
    confLabel_ = new QLabel("置信:--%");
    confLabel_->setObjectName("statusConf");
    confLabel_->setToolTip("融合置信度 0~100% = min(1, 标签总面积/ref_area)");
    tagQtyLabel_ = new QLabel("标签:--");
    tagQtyLabel_->setObjectName("statusTagQty");
    tagQtyLabel_->setToolTip("识别标签数/总数 · RPE=最大重投影误差(px)，越小越准");

    auto sep = []() {
        auto* s = new QLabel("·");
        s->setObjectName("statusSep");
        return s;
    };

    // Core telemetry only — serial & TX live in the system bar so this
    // strip stays scannable at a glance.
    leftLayout->addWidget(distLabel_);
    leftLayout->addWidget(sep());
    leftLayout->addWidget(confLabel_);
    leftLayout->addWidget(sep());
    leftLayout->addWidget(tagQtyLabel_);

    statusBar()->addWidget(leftGroup);

    statusHintLabel_ = new QLabel("参数：点「应用」生效；未点应用点「开始」会回退 · 检测/串口/CSV 下次开始生效");
    statusHintLabel_->setObjectName("statusHint");
    statusHintLabel_->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
    statusBar()->addPermanentWidget(statusHintLabel_, 1);

    setCentralWidget(container);
}

// ─── System Bar — LIVE / FPS / CAM / Latency + Start/Stop ───────────

void MainWindow::setupSystemBar(QVBoxLayout* rootLayout)
{
    auto* bar = new QWidget;
    bar->setObjectName("systemBar");

    auto* row = new QHBoxLayout(bar);
    row->setContentsMargins(0, 0, 0, 0);
    row->setSpacing(0);
    row->setAlignment(Qt::AlignVCenter);

    // ── LIVE indicator ──────────────────────────────────────────────
    sysLiveLabel_ = new QLabel("● IDLE");
    sysLiveLabel_->setObjectName("sysLiveIdle");  // starts idle
    sysLiveLabel_->setToolTip("仅表示检测是否运行；标签锁定状态请看任务概览。");
    row->addWidget(sysLiveLabel_);

    // Helper: metric = LABEL: VALUE pair
    auto addMetric = [&](const QString& label, QLabel*& valLabel,
                         const QString& objName, const QString& tooltip,
                         QLabel** nameOut = nullptr, QLabel** sepOut = nullptr) {
        auto* lbl = new QLabel(label);
        if (nameOut) *nameOut = lbl;
        lbl->setObjectName("sysMetricLabel");
        lbl->setToolTip(tooltip);
        row->addWidget(lbl);

        valLabel = new QLabel("--");
        valLabel->setObjectName(objName);
        valLabel->setToolTip(tooltip);
        row->addWidget(valLabel);

        auto* sep = new QLabel("·");
        if (sepOut) *sepOut = sep;
        sep->setObjectName("sysSeparator");
        row->addWidget(sep);
    };

    addMetric("FPS", sysFpsValue_, "sysMetricAccent", "每秒处理的帧数（越高越流畅）");
    addMetric("CAM", sysCamValue_, "sysMetricValue",
              "采集源 · 实际分辨率 · 协商后端 · 实测采集帧率（与 FPS 对照可分辨瓶颈在采集侧还是检测/显示侧）",
              &sysCamLabel_);
    latTipBase_ = "检测帧间隔（≈1000/检测FPS，并非端到端延迟）· 处理 = 单帧计算耗时（不含等帧）· "
                  "吃紧时附 UI = GUI 线程每帧刷新耗时。处理+唤醒间隔超过相机周期就会掉一半帧。"
                  "悬浮可见分项明细";
    addMetric("LAT", sysLatencyValue_, "sysMetricValue", latTipBase_,
              &sysLatencyLabel_, &sysLatencySeparator_);
    sysTxLabel_ = new QLabel("TX --");
    sysTxLabel_->setObjectName("sysMetricLabel");
    sysTxLabel_->setToolTip("实测下行帧率：每秒真正写到串口线上的协议帧数（MSG_GUIDANCE_TARGET + MSG_POSE_FEEDBACK 各算一帧）。两帧都开时约为视觉帧率的 2 倍；不是发送线程的轮询节拍。");
    row->addWidget(sysTxLabel_);
    auto* sepTx = new QLabel("·");
    sepTx->setObjectName("sysSeparator");
    row->addWidget(sepTx);

    sysSerialLabel_ = new QLabel("串口 --");
    sysSerialLabel_->setObjectName("sysMetricLabel");
    sysSerialLabel_->setToolTip("串口三态：绿=已连接 · 黄=自动重连 · 红=失败原因；未启用时右侧提示系统检测到的串口（每 2s 扫一次）");
    row->addWidget(sysSerialLabel_);
    auto* sepSerial = new QLabel("·");
    sepSerial->setObjectName("sysSeparator");
    row->addWidget(sepSerial);

    row->addStretch();

    // ── Start / Stop buttons ────────────────────────────────────────
    auto makeBtn = [&](const QString& text, const QString& objName) {
        auto* btn = new QPushButton(text);
        btn->setObjectName(objName);
        btn->setFixedHeight(34);
        btn->setMinimumWidth(68);
        btn->setCursor(Qt::PointingHandCursor);
        return btn;
    };

    sysStartBtn_ = makeBtn("开始", "actionBtn");
    sysStopBtn_  = makeBtn("停止", "actionBtn");
    sysStartBtn_->setToolTip("开始检测");
    sysStopBtn_->setToolTip("停止检测");
    // Shared neutral icon colour — the glyph shape carries the meaning.
    sysStartBtn_->setIcon(tintedIcon("play", token::textPrimary()));
    sysStopBtn_->setIcon(tintedIcon("stop", token::textPrimary()));
    connect(sysStartBtn_, &QPushButton::clicked, this, &MainWindow::onOpenCamera);
    connect(sysStopBtn_,  &QPushButton::clicked, this, &MainWindow::onStop);

    row->addWidget(sysStartBtn_);
    row->addWidget(sysStopBtn_);

    // ── Flight / Debug mode toggle ──────────────────────────────────
    // Button text mirrors the CURRENT mode (状态指示); clicking switches.
    flightModeBtn_ = makeBtn("调试模式", "actionBtn");
    flightModeBtn_->setIcon(tintedIcon("columns", token::textPrimary()));
    flightModeBtn_->setToolTip("当前模式：调试。点击切换到飞行模式");
    connect(flightModeBtn_, &QPushButton::clicked, this, [this]() {
        setFlightMode(!flightMode_);
    });
    row->addWidget(flightModeBtn_);

    rootLayout->addWidget(bar);
}

void MainWindow::updateSysBarLive(bool active)
{
    if (!sysLiveLabel_) return;
    if (active) {
        sysLiveLabel_->setText(flightMode_ ? "● 检测中" : "● LIVE");
        sysLiveLabel_->setObjectName("sysLive");
        sysLiveLabel_->style()->unpolish(sysLiveLabel_);
        sysLiveLabel_->style()->polish(sysLiveLabel_);
    } else {
        sysLiveLabel_->setText(flightMode_ ? "● 待机" : "● IDLE");
        sysLiveLabel_->setObjectName("sysLiveIdle");
        sysLiveLabel_->style()->unpolish(sysLiveLabel_);
        sysLiveLabel_->style()->polish(sysLiveLabel_);
    }
}

void MainWindow::updateCameraMetric(const QString& info)
{
    camInfoFull_ = info;
    if (!sysCamValue_) return;
    QString shown = info;
    if (flightMode_) {
        shown = info.section(QStringLiteral(" · "), 0, 0);
        const QString captureRate = info.section(QStringLiteral(" · "), -1);
        if (captureRate.startsWith(QStringLiteral("采集 ")))
            shown += QStringLiteral(" · ") + captureRate;
    }
    sysCamValue_->setText(shown);
    const QString detail = QStringLiteral("采集源 · 实际分辨率 · 协商后端 · 实测采集帧率");
    sysCamValue_->setToolTip(info == "--" ? detail : detail + QStringLiteral("\n") + info);
}

// Swap a label's objectName to a status-tier QSS class and force a restyle.
// Mirrors the existing sysLive -> sysLiveIdle pattern (no inline HTML colors).
void MainWindow::applyStatusTier(QLabel* label, const QString& base, const QString& tier)
{
    if (!label) return;
    const QString name = tier.isEmpty() ? base : (base + tier);
    if (label->objectName() == name) return;
    label->setObjectName(name);
    label->style()->unpolish(label);
    label->style()->polish(label);
}

// ─── Menus ────────────────────────────────────────────────────────────

void MainWindow::setupMenus()
{
    QMenu* fileMenu = menuBar()->addMenu("文件(&F)");

    QAction* openCam = fileMenu->addAction("打开摄像头(&C)");
    openCam->setIcon(tintedIcon("play", token::accentBlue()));
    connect(openCam, &QAction::triggered, this, &MainWindow::onOpenCamera);

    QAction* openVideo = fileMenu->addAction("打开视频(&V)");
    connect(openVideo, &QAction::triggered, this, &MainWindow::onOpenVideo);

    fileMenu->addSeparator();
    QAction* stopAct = fileMenu->addAction("停止(&S)");
    stopAct->setIcon(tintedIcon("stop", token::statusError()));
    connect(stopAct, &QAction::triggered, this, &MainWindow::onStop);

    fileMenu->addSeparator();
    QAction* exitAct = fileMenu->addAction("退出(&X)");
    connect(exitAct, &QAction::triggered, qApp, &QApplication::quit);

    // ── 设置菜单 ────────────────────────────────────────────────────
    QMenu* settingsMenu = menuBar()->addMenu("设置(&S)");

    csvToggleAction_ = settingsMenu->addAction("CSV 日志");
    csvToggleAction_->setCheckable(true);
    csvToggleAction_->setChecked(enableCsv_);
    connect(csvToggleAction_, &QAction::toggled, this, [this](bool on) {
        enableCsv_ = on;
    });

    QMenu* helpMenu = menuBar()->addMenu("帮助(&H)");
    QAction* aboutAct = helpMenu->addAction("使用说明(&A)");
    connect(aboutAct, &QAction::triggered, this, [this]() {
        showHelpDialog(this);
    });
}

// 调试「参数」页内嵌应用：把页面控件值写入工作参数。
// 空闲：全量生效并推 worker；运行中：滤波/检测只读，仅 PID 可改，点「应用」
// 把 PID 热更进 worker（检测参数仍下次开始生效）。
void MainWindow::applySettingsValues()
{
    if (!settingsWiz_) return;
    workFilter_     = settingsWiz_->filterConfig();
    detectDecimate_ = settingsWiz_->quadDecimate();
    detectThreads_  = settingsWiz_->nThreads();
    detectEdges_    = settingsWiz_->refineEdges();
    serialPort_     = settingsWiz_->serialPort();   // 下次开始检测生效（与其它一致）
    serialBaud_     = settingsWiz_->serialBaud();
    enableSerial_   = settingsWiz_->serialEnabled();   // 串口开关的唯一入口（参数页）
    if (worker_)
        QMetaObject::invokeMethod(worker_, "updateFilterConfig",
            Qt::QueuedConnection, Q_ARG(FilterConfig, workFilter_));
    if (statusHintLabel_)
        statusHintLabel_->setText(lastState_ != DetectionStatus::Idle
            ? "✓ 已应用：PID/速度滤波/量测开关立即生效；检测、串口与协议版本下次开始生效"
            : (enableSerial_
                ? "✓ 参数已应用；飞控下行将在下次开始检测时启用，请核对端口与 AUX1 授权"
                : "✓ 参数已应用；飞控下行未启用"));
    if (lastState_ == DetectionStatus::Idle) {
        DetectionStatus idle;
        renderSerialState(idle);
        forwardSerialPanels(idle);
    }
}

void MainWindow::refreshSettingsWidget()
{
    if (!settingsWiz_) return;
    settingsWiz_->setValues(workFilter_, detectDecimate_,
                            detectThreads_, detectEdges_);
    settingsWiz_->setSerialConfig(enableSerial_, serialPort_, serialBaud_);
}

// ─── Worker ───────────────────────────────────────────────────────────

void MainWindow::setupWorker()
{
    workerThread_ = new QThread(this);
    worker_ = new DetectionWorker();
    worker_->moveToThread(workerThread_);

    connect(worker_, &DetectionWorker::frameReady,        this, &MainWindow::onFrameReady);
    connect(worker_, &DetectionWorker::uiFrameReady, this, &MainWindow::onUiFrameReady);
    connect(worker_, &DetectionWorker::statusChanged,      this, &MainWindow::onStatusChanged);
    connect(worker_, &DetectionWorker::errorOccurred,      this, &MainWindow::onDetectionError);
    // The debug serial monitor follows detection traffic when visible.
    connect(worker_, &DetectionWorker::serialTraffic, serialPanel_, &SerialPanel::followTraffic);

    // Embedded settings page (调试「参数」) — same write-back as the dialog.
    if (settingsWiz_)
        connect(settingsWiz_, &SettingsWidget::applied,
                this, &MainWindow::applySettingsValues);

    connect(workerThread_, &QThread::finished, this, [this]() {
        if (worker_) {
            worker_->deleteLater();
            worker_ = nullptr;
        }
    }, Qt::DirectConnection);

    workerThread_->start();
}

// ─── Detection Slots ──────────────────────────────────────────────────

void MainWindow::onOpenCamera()
{
    DevicePickerDialog dlgA(DevicePickerDialog::Mode::Camera, this);
    if (dlgA.exec() != QDialog::Accepted) return;

    const CalibDevice dev = dlgA.chosenDevice();   // copy — dialog 已结束
    QString calFile = dlgA.chosenCalibrationFile();
    if (dev.key.empty() || calFile.isEmpty()) return;

    DetectionConfig config;
    config.mode = DetectionConfig::Camera;
    config.cameraIndexA = dev.camera < 0 ? 0 : dev.camera;
    config.calibrationFile = calFile.toStdString();
    config.camWidth = dev.width;
    config.camHeight = dev.height;
    if (!startDetection(config))
        return;
    updateCameraMetric(QString("CAM %1").arg(config.cameraIndexA));
}

void MainWindow::onOpenVideo()
{
    DevicePickerDialog dlg(DevicePickerDialog::Mode::Video, this);
    if (dlg.exec() != QDialog::Accepted) return;

    const CalibDevice dev = dlg.chosenDevice();
    QString videoPath = dlg.videoPath();
    QString calFile = dlg.chosenCalibrationFile();
    if (dev.key.empty() || videoPath.isEmpty() || calFile.isEmpty()) return;

    DetectionConfig config;
    config.mode = DetectionConfig::Video;
    config.videoPath = videoPath.toStdString();
    config.cameraIndexA = dev.camera < 0 ? 0 : dev.camera;
    config.calibrationFile = calFile.toStdString();
    config.camWidth = dev.width;
    config.camHeight = dev.height;
    if (!startDetection(config))
        return;
    updateCameraMetric("VIDEO");
}

void MainWindow::onStop()
{
    if (worker_)
        QMetaObject::invokeMethod(worker_, "stop", Qt::QueuedConnection);
    setWindowTitle("AprilTag 位姿检测");
    updateSysBarLive(false);
    if (statusHintLabel_)
        statusHintLabel_->setText("参数：点「应用」生效；未点应用点「开始」会回退 · 检测/串口/CSV 下次开始生效");
    if (sysFpsValue_)     sysFpsValue_->setText("--");
    updateCameraMetric("--");
    if (sysLatencyValue_) sysLatencyValue_->setText("--");
    // 状态栏其余标签由 worker 的 Idle 状态统一复位（onStatusChanged）
}

bool MainWindow::startDetection(const DetectionConfig& config)
{
    // 开始前回刷参数页到上次应用值：未点「应用」的改动在此丢弃，
    // 显示与实际使用都沿用上次应用值，二者保持一致。
    refreshSettingsWidget();

    std::map<int, TagConfig> cfgs;
    if (!read_tag_config(resolvePath("config/tag_config.txt"), cfgs)) {
        QMessageBox::warning(this, "错误", "无法加载 tag_config.txt");
        return false;
    }

    {
        std::vector<TagLayoutInfo> layout;
        for (const auto& kv : cfgs)
            layout.push_back({kv.second.id, kv.second.x, kv.second.y, kv.second.tag_size});
        if (pose3D_)       pose3D_->setTagLayout(layout);
        if (flightPose3D_) flightPose3D_->setTagLayout(layout);
    }

    DetectionConfig cfg = config;
    cfg.tagConfigs = cfgs;
    cfg.filterConfig = workFilter_;         // current working params
    // CSV 属运行期数据：只认 exe 旁（不随 CWD 漂移），否则日志会分裂到多个目录。
    cfg.csvOutputPath = resolveRuntimePath("output/csv");
    cfg.serialPort  = serialPort_.toStdString();
    cfg.serialBaud  = serialBaud_;
    cfg.enableSerial = enableSerial_;
    cfg.enableCsv    = enableCsv_;

    // Detection params from MainWindow storage
    cfg.quadDecimate = detectDecimate_;
    cfg.nThreads     = detectThreads_;
    cfg.refineEdges  = detectEdges_;

    // 标定对话框是模态的、且在设备选择器内部就已关闭（析构释放相机），
    // 走到这里时它不可能还占着摄像头，故无需再显式让它放手。
    // （反过来：检测正在跑时去「重新标定」会打不开摄像头 —— 标定预览会
    //   明说“可能正被其他程序占用”并给「重试摄像头」；先按停止即可。）
    if (worker_)
        QMetaObject::invokeMethod(worker_, "stop", Qt::QueuedConnection);
    QMetaObject::invokeMethod(worker_, "start", Qt::QueuedConnection, Q_ARG(DetectionConfig, cfg));

    QString title = "AprilTag 检测";
    if (config.mode == DetectionConfig::Camera)
        title += QString(" — 摄像头 %1").arg(config.cameraIndexA);
    else
        title += QString(" — %1").arg(QString::fromStdString(config.videoPath));
    setWindowTitle(title);
    return true;
}

void MainWindow::onDetectionData(const DetectionSnapshot& snapshot)
{
    ScopedGuiCost _guiCost(&guiCostAccMs_);

    if (pose3D_)       pose3D_->updatePose(snapshot);   // debug PIP 3D
    if (flightPose3D_) flightPose3D_->updatePose(snapshot);  // 飞行监控 3D
    if (flightMonitor_) flightMonitor_->updateDetection(snapshot);
}

void MainWindow::onUiFrameReady(const DetectionSnapshot& snapshot, const DetectionStatus& status)
{
    onDetectionData(snapshot);
    onStatusChanged(status);
    if (worker_) worker_->uiUpdateAcknowledged();
}

void MainWindow::onFrameReady(const QImage& frame)
{
    ScopedGuiCost _guiCost(&guiCostAccMs_);

    // Live feed is always routed to both live views (debug bottom PIP camera
    // and the flight monitor PiP); hidden widgets just don't repaint.
    if (videoWidgetA_) videoWidgetA_->displayFrame(frame);
    if (flightCamPiP_) flightCamPiP_->displayFrame(frame);

    // 解除 worker 的 frameReady 在途标志（背压）。本槽只在 GUI 事件循环空闲时运行，
    // 故 paintEvent 拖慢时标志持续为真，worker 自动丢显示帧而不再积压队列。
    if (worker_) worker_->frameAcknowledged();
}

void MainWindow::onStatusChanged(const DetectionStatus& status)
{
    ScopedGuiCost _guiCost(&guiCostAccMs_);

    bool wasIdle = (lastState_ == DetectionStatus::Idle);
    bool nowIdle = (status.state == DetectionStatus::Idle);

    // ── Idle: stop / start gap — reset UI cleanly, don't fake "running" ──
    if (nowIdle) {
        if (!wasIdle) {
            lastState_ = DetectionStatus::Idle;
            guiCostAccMs_ = 0.0;      // 会话结束：GUI 耗时读数一并归零
            guiCostEwmaMs_ = 0.0;
            updateSysBarLive(false);
            if (statusHintLabel_)
                statusHintLabel_->setText("参数：点「应用」生效；未点应用点「开始」会回退 · 检测/串口/CSV 下次开始生效");
            if (sysFpsValue_)     sysFpsValue_->setText("--");
            if (sysLatencyValue_) {
                sysLatencyValue_->setText("--");
                applyStatusTier(sysLatencyValue_, "sysMetric", "");
            }
            distLabel_->setText("-- m");
            confLabel_->setText("置信:--%");
            tagQtyLabel_->setText("标签:--");
            applyStatusTier(confLabel_, "statusConf", "");
            applyStatusTier(tagQtyLabel_, "statusTagQty", "");
            if (sysTxLabel_) sysTxLabel_->setText("TX --");
            renderSerialState(status);
            forwardSerialPanels(status);

            // 会话结束 — 复位数据面，避免下一个视频"继承"上一段的量
            if (pose3D_)       pose3D_->resetScene();
            if (flightPose3D_) flightPose3D_->resetScene();
            if (flightMonitor_) flightMonitor_->clear();
            if (videoWidgetA_) videoWidgetA_->clear();
            if (flightCamPiP_) flightCamPiP_->clear();
            if (serialPanel_)       serialPanel_->clearLogs();

            // 解锁调试参数编辑
            if (settingsWiz_) settingsWiz_->setDetecting(false);
        }
        return;
    }

    // ── Entering running state — driven only by real worker status ──
    if (wasIdle) {
        updateSysBarLive(true);
        if (settingsWiz_) settingsWiz_->setDetecting(true);
        if (statusHintLabel_)
            statusHintLabel_->setText("检测运行中：滤波/检测参数只读 · PID 可改，点「应用」即时热更");
    }
    lastState_ = status.state;

    // 结算视频帧、数据与状态槽耗时；绘制发生在 Qt paint 阶段，不计入此读数。
    // 本槽自身那点耗时算进下一轮（差一帧，对读数无意义）。
    guiCostEwmaMs_ = guiCostEwmaMs_ * 0.8 + guiCostAccMs_ * 0.2;
    guiCostAccMs_ = 0.0;

    // ── System bar updates ──────────────────────────────────────────
    if (sysFpsValue_)
        sysFpsValue_->setText(QString::number(status.fps, 'f', 1));

    // CAM：源 + 实际分辨率（由 worker 上报）
    if (!status.camInfo.empty())
        updateCameraMetric(QString::fromStdString(status.camInfo));

    if (sysLatencyValue_ && status.fps > 0.5) {
        double latMs = 1000.0 / status.fps;
        QString txt = QString("%1 ms").arg(latMs, 0, 'f', 1);
        // 三段预算：LAT = 整周期(1000/检测FPS)；处理 = 单帧计算耗时（不含等帧）；
        // UI = GUI 线程每帧刷新耗时（只在吃紧时显示）。
        // 「处理 + 定时器间隔」超过一个相机周期就会掉一半帧 —— 见 worker 定时器注释。
        if (status.procMs > 0.0)
            txt += QString(" · 处理 %1 ms").arg(status.procMs, 0, 'f', 0);
        if (guiCostEwmaMs_ >= 8.0)
            txt += QString(" · UI %1 ms").arg(guiCostEwmaMs_, 0, 'f', 0);
        sysLatencyValue_->setText(txt);
        // 分项明细（每秒刷新）放 tooltip：悬浮 LAT 即可看到处理耗时花在哪一段
        if (!status.procDetail.empty())
            sysLatencyValue_->setToolTip(latTipBase_ + QStringLiteral("\n\n")
                                         + QString::fromStdString(status.procDetail));
        // Latency matters more than raw FPS — highlight anomalies with the
        // same three-tier pattern used for confidence / tag quality.
        QString latTier = latMs <= 50.0 ? "" : latMs <= 100.0 ? "Warn" : "Error";
        applyStatusTier(sysLatencyValue_, "sysMetric", latTier);
    }

    // ── Status bar updates ──────────────────────────────────────────
    distLabel_->setText(QString("%1 m").arg(status.distance, 0, 'f', 2));

    // Confidence — three semantic tiers, color driven by QSS class (see style_*.qss)
    QString confTier = status.confidence >= 80 ? "Ok"
                     : status.confidence >= 50 ? "Warn"
                     : "Error";
    confLabel_->setText(QString("置信: %1%").arg(status.confidence));
    applyStatusTier(confLabel_, "statusConf", confTier);

    // Tag quality / RPE — three semantic tiers (good when low)
    double rpe = status.tagMaxRpe;
    QString rpeTier;
    if (rpe < 0.01)      rpeTier = QString();   // no data yet
    else if (rpe <= 1.0) rpeTier = "Ok";
    else if (rpe <= 3.0) rpeTier = "Warn";
    else                 rpeTier = "Error";
    tagQtyLabel_->setText(QString("标签: %1/%2  RPE: %3px")
        .arg(status.tagCount).arg(status.tagTotal)
        .arg(status.tagMaxRpe, 0, 'f', 1));
    applyStatusTier(tagQtyLabel_, "statusTagQty", rpeTier);

    // Serial link — tri-state feedback in the system bar and debug serial panel
    renderSerialState(status);
    forwardSerialPanels(status);

    if (flightMonitor_) flightMonitor_->updateStatus(status);
}

// 系统栏串口标签：三态（已连接 Ok / 重连中 Warn / 失败原因 Error / 停用中性）
void MainWindow::renderSerialState(const DetectionStatus& status)
{
    if (sysTxLabel_) {
        const bool on = (status.serialState == DetectionStatus::LinkConnected);
        // txHz 是实测值，每秒才结算一次；刚连上还没测出来时显示 "--" 而不是 "0Hz"
        sysTxLabel_->setText(on && status.txHz > 0 ? QString("TX %1Hz").arg(status.txHz)
                                                   : QString("TX --"));
    }
    if (!sysSerialLabel_) return;

    QString txt;
    QString tier;
    switch (status.serialState) {
    case DetectionStatus::LinkConnected:
        txt = QString("串口 %1 已连接")
                  .arg(QString::fromStdString(status.serialPort));
        if (!workFilter_.pid.enabled)
            txt += " · PID 未启用(无下行)";
        sysSerialLabel_->setToolTip(QString("已连接端口：%1；TX 显示实际写入帧率。").arg(
            QString::fromStdString(status.serialPort)));
        tier = "Ok";
        break;
    case DetectionStatus::LinkConnecting:
        txt = QString("串口 重连中(%1)").arg(status.serialRetryAttempt);
        sysSerialLabel_->setToolTip("串口正在自动重连。");
        tier = "Warn";
        break;
    case DetectionStatus::LinkFailed:
        txt = QString("串口 %1").arg(QString::fromStdString(status.serialReason));
        if (status.serialRetrying && status.serialRetryAttempt > 0)
            txt += QString("·重试%1").arg(status.serialRetryAttempt);
        sysSerialLabel_->setToolTip(QString("端口：%1；%2%3")
            .arg(QString::fromStdString(status.serialPort),
                 QString::fromStdString(status.serialReason),
                 status.serialRetrying ? "；正在自动重连" : ""));
        tier = "Error";
        break;
    default:   // LinkIdle — 本次运行没启用串口，或检测已停止
        // 「启用串口」只在参数页、且运行中该组锁定 → enableSerial_ 与 worker 快照
        // 不可能在运行中不一致，故不需要"待生效"那套提示（曾经的菜单快捷开关已删）。
        txt = (status.serialEnabled || enableSerial_)
            ? (lastState_ == DetectionStatus::Idle ? "串口 已启用 · 待开始" : "串口 未连接")
            : "串口 未启用";
        {
            const QString hint = serialPortHint();
            txt += hint.size() > 42
                ? QString(" · 检测到 %1 个串口").arg(hint.count('/') + 1)
                : hint;
            sysSerialLabel_->setToolTip(QStringLiteral("串口三态：已连接 / 自动重连 / 失败。%1").arg(hint));
        }
        break;
    }
    sysSerialLabel_->setText(txt);
    applyStatusTier(sysSerialLabel_, "serialState", tier);
}

// 「未启用」时顺带提示系统里检测到的串口：现场起飞前一眼就能发现「忘了勾选启用串口」
// （或"线没插好"）。枚举走 QueryDosDevice，2s 缓存一次即可，不必每帧扫。
QString MainWindow::serialPortHint()
{
    const qint64 now = QDateTime::currentMSecsSinceEpoch();
    if (detectedPortsText_.isEmpty() || now - portScanMs_ > 2000) {
        portScanMs_ = now;
        const auto ports = list_serial_ports();
        if (ports.empty()) {
            detectedPortsText_ = " · 未检测到串口";
        } else {
            QStringList names;
            for (const auto& p : ports)
                names << QString::fromStdString(p);
            detectedPortsText_ = " · 检测到 " + names.join('/');
        }
    }
    return detectedPortsText_;
}

// 转发检测串口链路状态给调试串口面板（跟随检测模式下显示）
void MainWindow::forwardSerialPanels(const DetectionStatus& status)
{
    auto forward = [&](SerialPanel* p) {
        if (!p) return;
        if (status.serialState == DetectionStatus::LinkIdle) {
            p->setFollowIdle(enableSerial_);
        } else {
            p->setFollowLink(status.serialState == DetectionStatus::LinkConnected,
                             status.serialRetrying,
                             status.serialRetryAttempt,
                             QString::fromStdString(status.serialReason),
                             QString::fromStdString(status.serialPort));
        }
    };
    forward(serialPanel_);
}

void MainWindow::setFlightMode(bool flight)
{
    if (flightMode_ == flight)
        return;
    flightMode_ = flight;

    if (modeStack_)
        modeStack_->setCurrentIndex(flight ? 1 : 0);   // 1 = Flight, 0 = Debug
    statusBar()->setVisible(!flight);                  // debug-only strip
    if (sysCamLabel_) sysCamLabel_->setText(flight ? "相机" : "CAM");
    updateCameraMetric(camInfoFull_);
    if (sysLatencyLabel_) sysLatencyLabel_->setVisible(!flight);
    if (sysLatencyValue_) sysLatencyValue_->setVisible(!flight);
    if (sysLatencySeparator_) sysLatencySeparator_->setVisible(!flight);
    updateSysBarLive(lastState_ != DetectionStatus::Idle);

    if (flightModeBtn_) {
        flightModeBtn_->setText(flight ? "飞行模式" : "调试模式");
        flightModeBtn_->setToolTip(QString("当前模式：%1。点击切换到%2")
            .arg(flight ? "飞行" : "调试")
            .arg(flight ? "调试模式" : "飞行模式"));
    }
}

void MainWindow::setDebugView(int index)
{
    if (index < 0 || index > 1 || !debugStack_)
        return;
    debugStack_->setCurrentIndex(index);
    if (railView_[index])
        railView_[index]->setChecked(true);
}

void MainWindow::onDetectionError(const QString& msg)
{
    QMessageBox::warning(this, "检测错误", msg);
}

void MainWindow::saveSettings()
{
    QSettings s("BUAA", "AprilTagTest");
    s.setValue("geometry", saveGeometry());
    // enableSerial 不持久化：串口下行是安全相关的，每次启动都回到关闭（与帮助里
    // "默认关闭以保证地面安全"一致 —— 持久化会让"开过一次"变成永久开）。
    // 顺手删掉旧版本留下的键，免得它继续误导。
    s.remove("enableSerial");
    // enableCsv 也不持久化 — 每次启动默认开启，会话内关闭只影响本次运行

    // Detection / serial params — survive restarts
    s.setValue("detectDecimate", detectDecimate_);
    s.setValue("detectThreads",  detectThreads_);
    s.setValue("detectEdges",    detectEdges_);
    s.setValue("serialPort",     serialPort_);
    s.remove("serialBaud"); // 工程链路契约固定 115200，不再保留可漂移的历史值

    // Filter working params — survive restarts (config file stays the factory baseline)
    s.setValue("filterAlphaMin",     workFilter_.alpha_min);
    s.setValue("filterAlphaMax",     workFilter_.alpha_max);
    s.setValue("filterVelAlpha",     workFilter_.vel_alpha);
    s.setValue("filterRefArea",      workFilter_.ref_area);
    s.setValue("filterResetN",       workFilter_.reset_n);
    s.setValue("filterWarmupN",      workFilter_.warmup_n);
    s.setValue("filterMaxRpe",       workFilter_.max_rpe);
    s.setValue("filterRoiMargin",    workFilter_.roi_margin);
    s.setValue("filterRoiFfInterval", workFilter_.roi_full_frame_interval);
    s.setValue("filterGateEnabled",   workFilter_.gate_enabled);
    s.setValue("filterGateSlackM",    workFilter_.gate_slack_m);
    s.setValue("filterGateK",         workFilter_.gate_k);
    s.setValue("filterReacquireN",    workFilter_.reacquire_n);
    s.setValue("filterJointPnpEnabled", workFilter_.joint_pnp_enabled);
    s.setValue("filterJointEpsPx",      workFilter_.joint_solve_eps_px);
    s.setValue("filterRJumpMaxDeg",     workFilter_.r_jump_max_deg);

    // PID (视觉制导)
    s.setValue("pidEnabled",   workFilter_.pid.enabled);
    s.setValue("pidStandoff",  workFilter_.pid.standoff_m);
    s.setValue("pidFadeDegPerS", workFilter_.pid.fade_deg_per_s);
    s.setValue("pidVelLimitMps", workFilter_.pid.vel_limit_mps);
    s.setValue("pidMinTags",    workFilter_.pid.min_tags);
    s.setValue("pidRollKp",    workFilter_.pid.roll.kp);
    s.setValue("pidRollKi",    workFilter_.pid.roll.ki);
    s.setValue("pidRollKd",    workFilter_.pid.roll.kd);
    s.setValue("pidRollLim",   workFilter_.pid.roll.out_limit);
    s.setValue("pidPitchKp",   workFilter_.pid.pitch.kp);
    s.setValue("pidPitchKi",   workFilter_.pid.pitch.ki);
    s.setValue("pidPitchKd",   workFilter_.pid.pitch.kd);
    s.setValue("pidPitchLim",  workFilter_.pid.pitch.out_limit);
    s.setValue("pidYawKp",     workFilter_.pid.yaw.kp);
    s.setValue("pidYawKi",     workFilter_.pid.yaw.ki);
    s.setValue("pidYawKd",     workFilter_.pid.yaw.kd);
    s.setValue("pidYawLim",    workFilter_.pid.yaw.out_limit);

    // 当前软硬件组合固定使用 V3；v5 没有 MSG_POSE_FEEDBACK 消费方。
    // 删除旧版本可选项，避免隐藏设置继续影响后台。
    s.remove("poseFeedbackEnabled");
    s.remove("guidanceV2Enabled");
    s.remove("guidanceV3Enabled");
}

void MainWindow::loadSettings()
{
    QSettings s("BUAA", "AprilTagTest");
    if (s.contains("geometry"))  restoreGeometry(s.value("geometry").toByteArray());

    enableSerial_   = false; // 不持久化：每次启动都回到关闭（安全默认）；旧注册表键已弃用
    enableCsv_      = true;  // 每次启动默认开启 CSV；会话内取消勾选仅对本次生效

    // Restore detection / serial params
    detectDecimate_ = s.value("detectDecimate", 1.0).toDouble();
    detectThreads_  = s.value("detectThreads",  2).toInt();
    detectEdges_    = s.value("detectEdges",    1).toInt();
    serialPort_     = s.value("serialPort",     QString("auto")).toString();
    serialBaud_     = 115200;

    // Restore filter working params (default to the factory baseline read earlier)
    workFilter_.alpha_min  = s.value("filterAlphaMin",     workFilter_.alpha_min).toDouble();
    workFilter_.alpha_max  = s.value("filterAlphaMax",     workFilter_.alpha_max).toDouble();
    workFilter_.vel_alpha  = s.value("filterVelAlpha",     workFilter_.vel_alpha).toDouble();
    workFilter_.ref_area   = s.value("filterRefArea",      workFilter_.ref_area).toDouble();
    workFilter_.reset_n    = s.value("filterResetN",       workFilter_.reset_n).toInt();
    workFilter_.warmup_n   = s.value("filterWarmupN",      workFilter_.warmup_n).toInt();
    workFilter_.max_rpe    = s.value("filterMaxRpe",       workFilter_.max_rpe).toDouble();
    workFilter_.roi_margin = s.value("filterRoiMargin",    workFilter_.roi_margin).toDouble();
    workFilter_.roi_full_frame_interval = s.value("filterRoiFfInterval",
                                                  workFilter_.roi_full_frame_interval).toInt();
    workFilter_.gate_enabled = s.value("filterGateEnabled", workFilter_.gate_enabled).toBool();
    workFilter_.gate_slack_m = s.value("filterGateSlackM",  workFilter_.gate_slack_m).toDouble();
    workFilter_.gate_k       = s.value("filterGateK",       workFilter_.gate_k).toDouble();
    workFilter_.reacquire_n  = s.value("filterReacquireN",  workFilter_.reacquire_n).toInt();
    workFilter_.joint_pnp_enabled  = s.value("filterJointPnpEnabled", workFilter_.joint_pnp_enabled).toBool();
    workFilter_.joint_solve_eps_px = s.value("filterJointEpsPx",      workFilter_.joint_solve_eps_px).toDouble();
    workFilter_.r_jump_max_deg     = s.value("filterRJumpMaxDeg",     workFilter_.r_jump_max_deg).toDouble();

    // PID (视觉制导) — 缺省回落到 config/filter_config.txt 基线
    workFilter_.pid.enabled = s.value("pidEnabled",  workFilter_.pid.enabled).toBool();
    workFilter_.pid.standoff_m = s.value("pidStandoff", workFilter_.pid.standoff_m).toDouble();
    workFilter_.pid.fade_deg_per_s = s.value("pidFadeDegPerS", workFilter_.pid.fade_deg_per_s).toDouble();
    workFilter_.pid.vel_limit_mps = s.value("pidVelLimitMps", workFilter_.pid.vel_limit_mps).toDouble();
    workFilter_.pid.min_tags = s.value("pidMinTags", workFilter_.pid.min_tags).toInt();
    workFilter_.pid.roll.kp  = s.value("pidRollKp",  workFilter_.pid.roll.kp).toDouble();
    workFilter_.pid.roll.ki  = s.value("pidRollKi",  workFilter_.pid.roll.ki).toDouble();
    workFilter_.pid.roll.kd  = s.value("pidRollKd",  workFilter_.pid.roll.kd).toDouble();
    workFilter_.pid.roll.out_limit = s.value("pidRollLim", workFilter_.pid.roll.out_limit).toDouble();
    workFilter_.pid.pitch.kp = s.value("pidPitchKp", workFilter_.pid.pitch.kp).toDouble();
    workFilter_.pid.pitch.ki = s.value("pidPitchKi", workFilter_.pid.pitch.ki).toDouble();
    workFilter_.pid.pitch.kd = s.value("pidPitchKd", workFilter_.pid.pitch.kd).toDouble();
    workFilter_.pid.pitch.out_limit = s.value("pidPitchLim", workFilter_.pid.pitch.out_limit).toDouble();
    workFilter_.pid.yaw.kp   = s.value("pidYawKp",   workFilter_.pid.yaw.kp).toDouble();
    workFilter_.pid.yaw.ki   = s.value("pidYawKi",   workFilter_.pid.yaw.ki).toDouble();
    workFilter_.pid.yaw.kd   = s.value("pidYawKd",   workFilter_.pid.yaw.kd).toDouble();
    workFilter_.pid.yaw.out_limit = s.value("pidYawLim", workFilter_.pid.yaw.out_limit).toDouble();

    // 旧版本曾把 PC 外环限幅保存为 30°。首次阶段只允许小角度修正；加载持久设置时
    // 同样执行 UI 的工作包线，防止旧注册表值绕过新界面直接用于飞行。
    workFilter_.pid.roll.out_limit = std::clamp(workFilter_.pid.roll.out_limit, 0.5, 10.0);
    workFilter_.pid.pitch.out_limit = std::clamp(workFilter_.pid.pitch.out_limit, 0.5, 10.0);
    const double sharedTiltLimit = std::min(workFilter_.pid.roll.out_limit,
                                            workFilter_.pid.pitch.out_limit);
    workFilter_.pid.roll.out_limit = sharedTiltLimit;
    workFilter_.pid.pitch.out_limit = sharedTiltLimit;
    workFilter_.pid.yaw.out_limit = std::clamp(workFilter_.pid.yaw.out_limit, 1.0, 45.0);
    workFilter_.pid.yaw.ki = 0.0; // 当前无偏航积分整定流程
    workFilter_.pid.yaw.kd = 0.0; // 当前融合不提供角速度，D 项没有有效输入

    workFilter_.pose_feedback_enabled = false;
    workFilter_.guidance_v2_enabled = true;
    workFilter_.guidance_v3_enabled = true;

    // Menu toggles must reflect the restored state (fixes stale checkmarks)
    if (csvToggleAction_)    csvToggleAction_->setChecked(enableCsv_);

    // Keep the embedded 参数 page in sync with restored values.
    refreshSettingsWidget();
    // Neutral serial label until a worker status arrives.
    DetectionStatus idle;
    renderSerialState(idle);
    forwardSerialPanels(idle);
}

void MainWindow::applyTheme()
{
    QFile styleFile(ThemeManager::activeQssPrefix());
    if (styleFile.open(QFile::ReadOnly | QFile::Text)) {
        qApp->setStyleSheet(QString::fromUtf8(styleFile.readAll()));
        styleFile.close();
    }

    if (videoWidgetA_) videoWidgetA_->update();
    if (flightCamPiP_) flightCamPiP_->update();
    if (pose3D_)       pose3D_->update();
    if (flightPose3D_) flightPose3D_->update();
    if (menuBar())     menuBar()->update();
    if (statusBar())   statusBar()->update();
    emit themeChanged();   // child widgets re-apply token colours outside QSS
    update();
}
