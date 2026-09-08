#pragma once

#include <QDialog>
#include <QComboBox>
#include <QLabel>
#include <QTimer>
#include <QImage>
#include <memory>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/videoio.hpp>

struct CameraSelectorDialog : QDialog
{
    Q_OBJECT
public:
    explicit CameraSelectorDialog(QWidget* parent = nullptr);
    ~CameraSelectorDialog() override;

    int selectedCameraIndex() const;
    QString selectedCalibrationFile() const;

private slots:
    void onCameraChanged(int index);
    void updatePreview();
    void onAccept();

private:
    void populateCameras();
    void populateCalibrations();
    void stopPreview();

    QComboBox* cameraCombo_ = nullptr;
    QComboBox* calibCombo_ = nullptr;
    QLabel* previewLabel_ = nullptr;
    QLabel* calibInfoLabel_ = nullptr;
    QTimer* previewTimer_ = nullptr;

    std::vector<int> cameraIndices_;
    int activeCameraIndex_ = -1;
    cv::VideoCapture* previewCap_ = nullptr;
};
