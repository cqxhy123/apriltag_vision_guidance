#include "monitor_page.h"
#include "pose_3d_widget.h"
#include "video_widget.h"

#include <QVBoxLayout>
#include <QResizeEvent>

MonitorPage::MonitorPage(QWidget* parent)
    : QWidget(parent)
{
    auto* lay = new QVBoxLayout(this);
    lay->setContentsMargins(0, 0, 0, 0);
    lay->setSpacing(0);

    pose_ = new Pose3DWidget(this);
    pose_->setMinimumSize(0, 0);          // let it fill the page freely
    lay->addWidget(pose_, 1);

    pip_ = new VideoWidget(this);
    pip_->setMinimumSize(0, 0);
    pip_->setSizePolicy(QSizePolicy::Fixed, QSizePolicy::Fixed);
    pip_->raise();                        // sibling above the GL surface
}

void MonitorPage::resizeEvent(QResizeEvent* event)
{
    QWidget::resizeEvent(event);
    placePip();
}

void MonitorPage::placePip()
{
    if (!pip_) return;
    pip_->setFixedSize(pipW_, pipH_);
    pip_->move(std::max(0, width() - pipW_ - pipMargin_),
               std::max(0, height() - pipH_ - pipMargin_));
    pip_->raise();
}
