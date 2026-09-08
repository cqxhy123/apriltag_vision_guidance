#pragma once

#include <QDialog>
#include <QDialogButtonBox>

class CalibrationWizardWidget;

// ─── Chessboard calibration wizard (modal wrapper) ────────────────────
// Thin QDialog around CalibrationWizardWidget so the camera/video open flow
// (`CalibrationDialog d(cam, this); if (d.exec() == Accepted) ...`) stays
// unchanged. The wizard body itself is reusable as an in-page widget
// (调试模式「标定」页). Camera probing/preview is lazily started on showEvent.

class CalibrationDialog : public QDialog
{
    Q_OBJECT
public:
    explicit CalibrationDialog(int cameraIndex, QWidget* parent = nullptr);
    ~CalibrationDialog() override;

    // After accept(): calibration was saved to this path
    QString savedCalibrationPath() const { return savedPath_; }

protected:
    void showEvent(QShowEvent* event) override;

private:
    void setupButtonsInitial();
    void setupButtonsCalibrated();

    CalibrationWizardWidget* wiz_ = nullptr;
    QDialogButtonBox* buttonBox_ = nullptr;
    QString savedPath_;
};
