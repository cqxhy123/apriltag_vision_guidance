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
#include <string>
#include <vector>

// ─── Chessboard calibration wizard (embeddable page) ────────────────────
// Body extracted from the old CalibrationDialog so the flow can run both as
// an in-page widget (调试模式「标定」页) and inside the modal CalibrationDialog
// (camera/video open flow). Camera probing + preview start lazily on
// setActive(true) — the constructor never grabs a camera. Completion is
// reported through calibrationSaved(); the dialog wrapper turns that into an
// Accept action and owns its bottom button row.

class CalibrationWizardWidget : public QWidget
{
    Q_OBJECT
public:
    explicit CalibrationWizardWidget(int cameraIndex = 0, QWidget* parent = nullptr);
    ~CalibrationWizardWidget() override;

    // Start/stop preview + camera ownership (page shown/hidden, detection run).
    void setActive(bool active);
    // 检测运行中占用同一摄像头时页面仍可见：显示明确的暂停原因（替代"启动中"假象）。
    void setOccupiedByDetection(bool occupied);
    bool isCalibrated() const { return calibrated_; }
    QString lastCalibrationPath() const { return savedPath_; }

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

private:
    void populateCameras();
    void selectInitialCamera(int index);
    void startPreview();
    void stopPreview();
    void drawOverlay(cv::Mat& frame, const std::vector<cv::Point2f>& corners, bool found);
    QImage matToQImage(const cv::Mat& mat);

    // ── Lifecycle ──
    bool active_ = false;
    bool camerasPopulated_ = false;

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

    // ── UI elements ──
    QComboBox* cameraCombo_ = nullptr;
    QPushButton* captureBtn_ = nullptr;
    QPushButton* computeBtn_ = nullptr;
    QPushButton* retryBtn_ = nullptr;
    QPushButton* cameraRetryBtn_ = nullptr;   // 摄像头打开失败后手动重试
    QProgressBar* progressBar_ = nullptr;
    QLabel* statusLabel_ = nullptr;
    QLabel* hintLabel_ = nullptr;
    QLabel* resultLabel_ = nullptr;

    // ── Result ──
    cv::Mat K_, D_;
    double rms_ = 0.0;
    bool calibrated_ = false;
    QString savedPath_;
};
