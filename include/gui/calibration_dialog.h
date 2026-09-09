#pragma once

#include <QDialog>
#include <QDialogButtonBox>
#include <QString>

class CalibrationWizardWidget;

// ─── Chessboard calibration wizard (modal wrapper) ────────────────────
// Thin QDialog around CalibrationWizardWidget. The wizard targets a 登记设备
// (deviceKey); 标定结果写 calibration/<key>.yml 并回写登记表。包装层只负责
// 底栏：标定完成前只有「取消」，完成后给出「使用此标定」。Camera probing /
// preview lazily starts on showEvent (wizard setActive).

class CalibrationDialog : public QDialog
{
    Q_OBJECT
public:
    // deviceKey: 标定目标设备（登记表里的 key）；空 = 让向导选（默认上次使用）
    explicit CalibrationDialog(const QString& deviceKey, QWidget* parent = nullptr);
    ~CalibrationDialog() override;

    // After accept(): calibration was saved to this path
    QString savedCalibrationPath() const { return savedPath_; }
    // 完成标定的目标设备 key（向导顶栏可能被用户改选）
    QString calibratedDeviceKey() const { return deviceKey_; }

protected:
    void showEvent(QShowEvent* event) override;

private:
    void setupButtonsInitial();
    void setupButtonsCalibrated();

    CalibrationWizardWidget* wiz_ = nullptr;
    QDialogButtonBox* buttonBox_ = nullptr;
    QString savedPath_;
    QString deviceKey_;
};
