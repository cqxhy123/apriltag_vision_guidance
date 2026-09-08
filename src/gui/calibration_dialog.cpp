#include "calibration_dialog.h"
#include "calibration_wizard_widget.h"
#include "calibration.h"
#include "platform_utils.h"

#include <QVBoxLayout>
#include <QPushButton>
#include <QMessageBox>
#include <QFileDialog>
#include <QShowEvent>

CalibrationDialog::CalibrationDialog(int cameraIndex, QWidget* parent)
    : QDialog(parent)
{
    setWindowTitle("摄像头标定向导");
    setMinimumSize(700, 600);
    resize(750, 650);

    auto* root = new QVBoxLayout(this);
    root->setContentsMargins(0, 0, 0, 0);
    root->setSpacing(0);

    wiz_ = new CalibrationWizardWidget(cameraIndex, this);
    root->addWidget(wiz_, 1);

    buttonBox_ = new QDialogButtonBox(this);
    root->addWidget(buttonBox_);

    connect(wiz_, &CalibrationWizardWidget::calibrationSaved,
            this, [this](const QString& path) {
                savedPath_ = path;
                setupButtonsCalibrated();
            });
    connect(wiz_, &CalibrationWizardWidget::collectingReset,
            this, [this]() {
                savedPath_.clear();
                setupButtonsInitial();
            });

    setupButtonsInitial();
}

CalibrationDialog::~CalibrationDialog()
{
    wiz_->setActive(false);
}

void CalibrationDialog::showEvent(QShowEvent* event)
{
    QDialog::showEvent(event);
    wiz_->setActive(true);
}

void CalibrationDialog::setupButtonsInitial()
{
    if (!buttonBox_) return;
    buttonBox_->clear();
    buttonBox_->addButton(QDialogButtonBox::Cancel)->setText("取消");
    auto* skipBtn = buttonBox_->addButton("跳过标定，选择现有文件...", QDialogButtonBox::ActionRole);
    connect(skipBtn, &QPushButton::clicked, this, [this]() {
        QString path = QFileDialog::getOpenFileName(this, "选择标定文件",
            resolvePath("calibration").c_str(), "YAML files (*.yml)");
        if (!path.isEmpty()) {
            cv::Mat K, D;
            if (load_calibration(path.toStdString(), K, D)) {
                savedPath_ = path;
                accept();
            } else {
                QMessageBox::warning(this, "错误", "无法读取标定文件。");
            }
        }
    });
    connect(buttonBox_, &QDialogButtonBox::rejected, this, &QDialog::reject);
}

void CalibrationDialog::setupButtonsCalibrated()
{
    if (!buttonBox_) return;
    buttonBox_->clear();
    auto* useBtn = buttonBox_->addButton("使用此标定", QDialogButtonBox::AcceptRole);
    useBtn->setObjectName("applyButton");
    connect(useBtn, &QPushButton::clicked, this, &QDialog::accept);
    auto* cancelBtn = buttonBox_->addButton("取消", QDialogButtonBox::RejectRole);
    connect(cancelBtn, &QPushButton::clicked, this, &QDialog::reject);
}
