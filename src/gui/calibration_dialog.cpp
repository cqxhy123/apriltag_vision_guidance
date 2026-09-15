#include "calibration_dialog.h"
#include "calibration_wizard_widget.h"

#include <QVBoxLayout>
#include <QPushButton>
#include <QShowEvent>

CalibrationDialog::CalibrationDialog(const QString& deviceKey, QWidget* parent)
    : QDialog(parent)
{
    setWindowTitle("摄像头标定");
    setMinimumSize(700, 620);
    resize(760, 680);

    auto* root = new QVBoxLayout(this);
    root->setContentsMargins(0, 0, 0, 0);
    root->setSpacing(0);

    wiz_ = new CalibrationWizardWidget(deviceKey, this);
    root->addWidget(wiz_, 1);

    buttonBox_ = new QDialogButtonBox(this);
    root->addWidget(buttonBox_);

    // 包装层只负责底栏按钮；标定结果由向导自己写盘 + 回写登记表。
    connect(wiz_, &CalibrationWizardWidget::calibrationSaved,
            this, [this]() { setupButtonsCalibrated(); });
    connect(wiz_, &CalibrationWizardWidget::collectingReset,
            this, [this]() { setupButtonsInitial(); });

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
    auto* cancelBtn = buttonBox_->addButton("取消", QDialogButtonBox::RejectRole);
    connect(cancelBtn, &QPushButton::clicked, this, &QDialog::reject);
    connect(buttonBox_, &QDialogButtonBox::rejected, this, &QDialog::reject);
}

void CalibrationDialog::setupButtonsCalibrated()
{
    if (!buttonBox_) return;
    buttonBox_->clear();
    auto* useBtn = buttonBox_->addButton("使用此标定", QDialogButtonBox::AcceptRole);
    useBtn->setObjectName("applyButton");
    connect(useBtn, &QPushButton::clicked, this, &QDialog::accept);
    auto* againBtn = buttonBox_->addButton("再标一次", QDialogButtonBox::ActionRole);
    connect(againBtn, &QPushButton::clicked, this, [this]() {
        setupButtonsInitial();
        wiz_->resetCollection();
    });
}
