#pragma once

#include <QMainWindow>
#include <QThread>
#include <QLabel>
#include <QMenuBar>
#include <QStatusBar>
#include <QAction>
#include <QSettings>
#include <QPushButton>
#include <memory>

#include "types.h"
#include "detection_snapshot.h"
#include "video_widget.h"
#include "detection_worker.h"

class QStackedWidget;
class QVBoxLayout;
class Pose3DWidget;
class VideoWidget;
class FlightView;
class SerialPanel;
class MonitorPage;
class CalibrationWizardWidget;
class SettingsWidget;

// ── Main window ─────────────────────────────────────────────────────────
// Two pages behind a top QStackedWidget (modeStack_):
//   index 0 = Debug view  — left rail [标定|参数|串口] + tool pages +
//             always-visible bottom PIP strip (live camera + 3D)
//   index 1 = Flight view — left rail [实时监控|数据显示] + pages:
//             monitor (big 3D + camera PiP overlay) | data (cards + serial)
// The shared System Bar (LIVE/FPS/CAM/LAT/TX/serial + Start/Stop + mode
// toggle) sits above both; the QStatusBar is debug-only.

class MainWindow : public QMainWindow
{
    Q_OBJECT
public:
    explicit MainWindow(QWidget* parent = nullptr);
    ~MainWindow();

signals:
    // Emitted from applyTheme() so child widgets (3D scene, GL clear colour) can
    // re-apply token-driven colours that live outside the QSS.
    void themeChanged();

private slots:
    void onOpenCamera();
    void onOpenVideo();
    void onStop();
    void onFrameReady(const QImage& frame);
    void onDetectionData(const DetectionSnapshot& snapshot);
    void onStatusChanged(const DetectionStatus& status);
    void onDetectionError(const QString& msg);
    void onOpenSettings();

private:
    void setupMenus();
    void setupUi();
    void setupSystemBar(QVBoxLayout* rootLayout);
    void setupWorker();
    bool startDetection(const DetectionConfig& config);
    void loadConfigFiles();
    void saveSettings();
    void loadSettings();
    void applyTheme();
    void updateSysBarLive(bool active);
    void applyStatusTier(QLabel* label, const QString& base, const QString& tier);
    void setFlightMode(bool flight);
    void setDebugView(int index);          // 0=标定 1=参数 2=串口
    void setFlightView(int index);         // 0=实时监控 1=数据显示
    void applySettingsValues();            // embedded settings -> members (+hot update)
    void refreshSettingsWidget();          // members -> embedded settings UI
    void updateCalibrationActive();        // start/stop calibration preview
    void renderSerialState(const DetectionStatus& status);   // sysbar serial tri-state
    void forwardSerialPanels(const DetectionStatus& status); // follow-mode panels

    // Mode switch: Debug (index 0) | Flight (index 1)
    QStackedWidget* modeStack_ = nullptr;
    QStackedWidget* debugStack_ = nullptr;  // inside the Debug page: 标定|参数|串口
    QPushButton*    railView_[3] = {nullptr, nullptr, nullptr};  // debug rail buttons
    FlightView*     flightView_ = nullptr;   // target-data cards (飞行·数据显示 left)
    bool            flightMode_ = false;

    // Debug main views (bottom PIP strip: live camera + 3D under the tool pages)
    VideoWidget* videoWidgetA_ = nullptr;
    Pose3DWidget* pose3D_ = nullptr;
    CalibrationWizardWidget* calibrationWiz_ = nullptr;
    SettingsWidget* settingsWiz_ = nullptr;
    SerialPanel* serialPanel_ = nullptr;   // 串口 tool page

    // Flight pages (rail 实时监控/数据显示 + stack)
    QStackedWidget* flightStack_ = nullptr;
    QPushButton*    flightRail_[2] = {nullptr, nullptr};
    MonitorPage*    flightMonitor_ = nullptr;
    Pose3DWidget*   flightPose3D_ = nullptr;  // == flightMonitor_->pose()
    VideoWidget*    flightCamPiP_ = nullptr;  // == flightMonitor_->pip()
    SerialPanel*    flightSerialPanel_ = nullptr;

    // System bar labels
    QLabel* sysLiveLabel_ = nullptr;
    QLabel* sysFpsValue_ = nullptr;
    QLabel* sysCamValue_ = nullptr;
    QLabel* sysLatencyValue_ = nullptr;
    QLabel* sysSerialLabel_ = nullptr;   // lives in the system bar, not the status bar
    QLabel* sysTxLabel_ = nullptr;       // lives in the system bar, not the status bar
    QPushButton* sysStartBtn_ = nullptr;
    QPushButton* sysStopBtn_ = nullptr;
    QPushButton* flightModeBtn_ = nullptr;

    // Status bar labels
    QLabel* distLabel_ = nullptr;
    QLabel* confLabel_ = nullptr;
    QLabel* tagQtyLabel_ = nullptr;
    QLabel* statusHintLabel_ = nullptr;

    // Detection worker
    QThread* workerThread_ = nullptr;
    DetectionWorker* worker_ = nullptr;

    // ── Parameter storage ────────────────────────────────────────────
    // Factory defaults — loaded once from config files, never changed
    FilterConfig filterDefaults_;
    // Working params — applied from SettingsDialog; used by startDetection()
    FilterConfig workFilter_;
    double  detectDecimate_ = 1.0;
    int     detectThreads_  = 2;
    int     detectEdges_    = 1;     // 0=OFF, 1=ON
    QString serialPort_     = "auto";
    int     serialBaud_     = 57600;

    // Mode toggles (mirrored in menu) — refs kept so loadSettings can restore check state
    bool enableSerial_ = false;   // 持久化到注册表（安全默认：关闭）
    bool enableCsv_    = true;    // 不持久化 — 每次启动默认开启，会话内关闭只影响本次
    QAction* serialToggleAction_ = nullptr;
    QAction* csvToggleAction_    = nullptr;

    DetectionStatus::State lastState_ = DetectionStatus::Idle;

    // ── GUI 线程每帧耗时（诊断读数）──
    // 三个 per-frame 槽各自累加自己在 GUI 线程上花的毫秒，onStatusChanged 结算成
    // 滑动平均。这是「界面卡不卡」的直接读数：偏高 = 显示/刷新把 GUI 线程吃满
    // （按钮/菜单/切页变钝而画面照旧），与 CAM 里的采集帧率一对照即可分辨瓶颈在
    // 显示侧还是采集侧。低于显示阈值时不占界面地方。
    double guiCostAccMs_ = 0.0;
    double guiCostEwmaMs_ = 0.0;
};
