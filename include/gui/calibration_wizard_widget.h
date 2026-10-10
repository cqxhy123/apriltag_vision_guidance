#pragma once

#include <QWidget>
#include <QComboBox>
#include <QSpinBox>
#include <QDoubleSpinBox>
#include <QLabel>
#include <QPushButton>
#include <QProgressBar>
#include <QTimer>

#include <opencv2/opencv.hpp>
#include <cstdint>
#include <string>
#include <vector>

class QShortcut;

// ─── Chessboard calibration wizard (body of the modal CalibrationDialog) ──
// 唯一的宿主是模态 CalibrationDialog，而它只在「开始 → 设备选择器 → 新建设备…
// / 重新标定…」这条链里被打开（见 device_picker_dialog.cpp）—— 调试页没有常驻
// 标定页，所以本向导不参与页面切换，也不会与检测长期共存。
// The calibration target is a 登记设备（device key）: result is written to
// calibration/<key>.yml and the registry row's camera/分辨率 are updated to
// the actual values used. Empty deviceKey → the top combo picks the target.
// Camera index selection + preview start lazily on setActive(true). Completion is
// reported through calibrationSaved(path); the dialog wrapper turns that into
// an Accept action and owns its bottom button row.
// 空格 = 捕获：仅在向导 active 且焦点不在输入框/按钮时启用；控件保留原生空格行为。

class CalibrationWizardWidget : public QWidget
{
    Q_OBJECT
public:
    explicit CalibrationWizardWidget(const QString& deviceKey = QString(),
                                     QWidget* parent = nullptr);
    ~CalibrationWizardWidget() override;

    // 对话框显示/关闭时调用：启停预览 + 占用/释放摄像头 + 启用空格快捷键。
    // 对话框析构会调 setActive(false)，故关掉对话框就等于把摄像头交还出去。
    void setActive(bool active);
    // 清空本批采集（等价"重新采集"），供宿主"再标一次"按钮调用。
    void resetCollection();

signals:
    // Emitted after a successful compute + auto-save.
    void calibrationSaved(const QString& path);
    // Emitted when the user restarts collection (internal state reset).
    void collectingReset();

private slots:
    void updatePreview();
    void onCapture();
    void onCompute();
    void onRetry();
    void onCameraChanged(int index);
    void onCameraRetry();
    void onDeviceChanged(int index);

private:
    void populateDevices();           // 从登记表填设备下拉
    void populateCameras();
    void selectInitialCamera(int index);
    void startPreview();
    void stopPreview();
    void drawOverlay(cv::Mat& frame, const std::vector<cv::Point2f>& corners, bool found);
    QImage matToQImage(const cv::Mat& mat);
    void applyDeviceCamera();         // 按目标设备刷新相机索引/预览分辨率
    void updateCaptureShortcutState(); // 焦点在可交互控件时不抢占空格

    // ── Lifecycle ──
    bool active_ = false;
    bool camerasPopulated_ = false;
    QString initialDeviceKey_;

    // ── Device (calibration target) ──
    QComboBox* deviceCombo_ = nullptr;    // 现有登记设备；选新建设备请先走「摄像头」入口
    QString targetKey_;

    // ── Camera ──
    int activeCamera_ = 0;
    cv::VideoCapture* cap_ = nullptr;
    QTimer* previewTimer_ = nullptr;
    QLabel* previewLabel_ = nullptr;
    bool previewRunning_ = false;

    // ── Chessboard params ──
    QSpinBox* colsSpin_ = nullptr;
    QSpinBox* rowsSpin_ = nullptr;
    QDoubleSpinBox* sizeSpin_ = nullptr;  // square size in meters
    QSpinBox* countSpin_ = nullptr;       // target image count

    // ── Capture state ──
    std::vector<std::vector<cv::Point2f>> imagePoints_;
    std::vector<std::vector<cv::Point3f>> objectPoints_;
    cv::Size boardSize_;
    float squareSize_ = 0.029f;
    int targetCount_ = 15;
    bool boardFound_ = false;
    std::vector<cv::Point2f> lastCorners_;
    uint64_t previewFrameId_ = 0;      // 成功读到的预览帧序号
    uint64_t lastCapturedFrameId_ = 0; // 同一帧至多采集一次
    int sampleW_ = 640;   // 预览相机实际采样尺寸（标定时内参贴它，写入 yml）
    int sampleH_ = 480;

    // ── UI elements ──
    QComboBox* cameraCombo_ = nullptr;
    QPushButton* captureBtn_ = nullptr;
    QPushButton* computeBtn_ = nullptr;
    QPushButton* retryBtn_ = nullptr;
    QPushButton* cameraRetryBtn_ = nullptr;   // 摄像头打开失败后手动重试
    QShortcut* captureShortcut_ = nullptr;    // Space → 捕获（不依赖按钮焦点）
    QProgressBar* progressBar_ = nullptr;
    QLabel* statusLabel_ = nullptr;
    QLabel* hintLabel_ = nullptr;
    QLabel* resultLabel_ = nullptr;

    // ── Result ──
    cv::Mat K_, D_;
    double rms_ = 0.0;
    bool calibrated_ = false;
    bool computing_ = false;
    QString savedPath_;
};
