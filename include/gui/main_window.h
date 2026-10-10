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
class SerialPanel;
class MonitorPage;
class SettingsWidget;

// ── Main window ─────────────────────────────────────────────────────────
// Two pages behind a top QStackedWidget (modeStack_):
//   index 0 = Debug view  — left rail [参数|串口] + tool pages +
//             always-visible bottom PIP strip (live camera + 3D)
//   index 1 = Flight view — full-width real-time monitor
// The shared System Bar shows compact flight metrics or full debug metrics;
// the QStatusBar is debug-only.
// 标定不在这里：它只在「开始 → 设备选择器 → 新建设备/重新标定」链里由
// CalibrationDialog（模态）发起，见 device_picker_dialog.cpp。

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
    void onUiFrameReady(const DetectionSnapshot& snapshot, const DetectionStatus& status);
    void onDetectionData(const DetectionSnapshot& snapshot);
    void onStatusChanged(const DetectionStatus& status);
    void onDetectionError(const QString& msg);

private:
    void setupMenus();
    void setupUi();
    void setupSystemBar(QVBoxLayout* rootLayout);
    void setupWorker();
    bool startDetection(const DetectionConfig& config);
    void loadConfigFiles();
    bool saveSettings();
    void loadSettings();
    void applyTheme();
    void updateSysBarLive(bool active);
    void updateCameraMetric(const QString& info);
    void applyStatusTier(QLabel* label, const QString& base, const QString& tier);
    void setFlightMode(bool flight);
    void setDebugView(int index);          // 0=参数 1=串口
    void applySettingsValues();            // embedded settings -> members (+hot update)
    void refreshSettingsWidget();          // members -> embedded settings UI
    void updateDetectionControls();
    void renderSerialState(const DetectionStatus& status);   // sysbar serial tri-state
    QString serialPortHint();   // 「未启用」时附带提示检测到的串口（2s 缓存）
    void forwardSerialPanels(const DetectionStatus& status); // follow-mode panels

    // Mode switch: Debug (index 0) | Flight (index 1)
    QStackedWidget* modeStack_ = nullptr;
    QStackedWidget* debugStack_ = nullptr;  // inside the Debug page: 参数|串口
    QPushButton*    railView_[2] = {nullptr, nullptr};       // debug rail buttons
    bool            flightMode_ = false;

    // Debug main views (bottom PIP strip: live camera + 3D under the tool pages)
    VideoWidget* videoWidgetA_ = nullptr;
    Pose3DWidget* pose3D_ = nullptr;
    SettingsWidget* settingsWiz_ = nullptr;
    SerialPanel* serialPanel_ = nullptr;   // 串口 tool page

    // Full-width flight monitor
    MonitorPage*    flightMonitor_ = nullptr;
    Pose3DWidget*   flightPose3D_ = nullptr;  // == flightMonitor_->pose()
    VideoWidget*    flightCamPiP_ = nullptr;  // == flightMonitor_->pip()

    // System bar labels
    QLabel* sysLiveLabel_ = nullptr;
    QLabel* sysFpsValue_ = nullptr;
    QLabel* sysCamLabel_ = nullptr;
    QLabel* sysCamValue_ = nullptr;
    QLabel* sysLatencyLabel_ = nullptr;
    QLabel* sysLatencyValue_ = nullptr;
    QLabel* sysLatencySeparator_ = nullptr;
    QString camInfoFull_ = "--";
    QLabel* sysSerialLabel_ = nullptr;   // lives in the system bar, not the status bar
    QString detectedPortsText_;          // 「未启用」提示的串口扫描结果（2s 缓存）
    qint64  portScanMs_ = 0;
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
    // Working params — applied from the 调试「参数」页; used by startDetection()
    FilterConfig workFilter_;
    double  detectDecimate_ = 1.0;
    int     detectThreads_  = 2;
    int     detectEdges_    = 1;     // 0=OFF, 1=ON
    QString serialPort_     = "auto";
    int     serialBaud_     = 115200;

    // Mode toggles (mirrored in menu) — refs kept so loadSettings can restore check state
    bool enableSerial_ = false;   // 飞控下行开关（唯一入口=参数页「启用飞控下行」；不持久化）
    bool enableCsv_    = true;    // 不持久化 — 每次启动默认开启，会话内关闭只影响本次
    QAction* csvToggleAction_    = nullptr;

    DetectionStatus::State lastState_ = DetectionStatus::Idle;
    bool detectionBusy_ = false; // 从提交开始到停止确认，包含等待首帧的阶段。
    bool stopPending_ = false;
    bool sourceDialogOpen_ = false;
    QAction* openCameraAction_ = nullptr;
    QAction* openVideoAction_ = nullptr;
    QAction* stopAction_ = nullptr;

    // ── GUI 线程每帧耗时（诊断读数）──
    // 视频帧、数据与状态槽累计自身耗时，onStatusChanged 结算成滑动平均。
    // 不含 QWidget/QOpenGLWidget 的 paint 耗时，不能当作完整的 GUI 线程占用。
    double guiCostAccMs_ = 0.0;
    double guiCostEwmaMs_ = 0.0;
};
