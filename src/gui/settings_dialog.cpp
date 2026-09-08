#include "settings_dialog.h"
#include "settings_widget.h"

#include <QVBoxLayout>
#include <QHBoxLayout>
#include <QPushButton>

SettingsDialog::SettingsDialog(const FilterConfig& workFilter,
                               double  workDecimate, int workThreads, int workEdges,
                               bool detecting,
                               QWidget* parent)
    : QDialog(parent),
      workFilter_(workFilter),
      workDecimate_(workDecimate),
      workThreads_(workThreads),
      workEdges_(workEdges)
{
    setWindowTitle("参数设置");
    setMinimumSize(460, 420);
    resize(500, 560);

    auto* root = new QVBoxLayout(this);
    root->setContentsMargins(0, 0, 0, 0);
    root->setSpacing(0);

    wiz_ = new SettingsWidget(workFilter_, workDecimate_,
                              workThreads_, workEdges_, this);
    wiz_->setDetecting(detecting);
    root->addWidget(wiz_, 1);

    auto* cancelRow = new QHBoxLayout;
    cancelRow->setSpacing(10);
    cancelRow->setContentsMargins(16, 0, 16, 16);
    auto* cancelBtn = new QPushButton("取消", this);
    cancelBtn->setObjectName("dialogCancel");
    connect(cancelBtn, &QPushButton::clicked, this, &QDialog::reject);
    cancelRow->addStretch();
    cancelRow->addWidget(cancelBtn);
    root->addLayout(cancelRow);

    connect(wiz_, &SettingsWidget::applied, this, [this]() {
        workFilter_    = wiz_->filterConfig();
        workDecimate_  = wiz_->quadDecimate();
        workThreads_   = wiz_->nThreads();
        workEdges_     = wiz_->refineEdges();
        accept();
    });
}
