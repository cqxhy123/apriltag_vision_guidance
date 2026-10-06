#include "monitor_page.h"
#include "pose_3d_widget.h"
#include "video_widget.h"
#include "detection_snapshot.h"
#include "detection_worker.h"

#include <QEvent>
#include <QGridLayout>
#include <QHBoxLayout>
#include <QLabel>
#include <QVBoxLayout>
#include <QResizeEvent>
#include <QStyle>

#include <algorithm>

namespace {
void setTier(QLabel* label, const char* name)
{
    if (label->objectName() == QLatin1String(name)) return;
    label->setObjectName(QLatin1String(name));
    label->style()->unpolish(label);
    label->style()->polish(label);
}

void showNumber(QLabel* label, bool valid, double value, int decimals, const QString& unit)
{
    setTier(label, valid ? "monitorValue" : "monitorValueDim");
    label->setText(valid ? QString("%1 %2").arg(value, 0, 'f', decimals).arg(unit) : QStringLiteral("—"));
}
}

MonitorPage::MonitorPage(QWidget* parent)
    : QWidget(parent)
{
    auto* lay = new QHBoxLayout(this);
    lay->setContentsMargins(16, 16, 16, 16);
    lay->setSpacing(16);

    scene_ = new QWidget(this);
    scene_->setObjectName("monitorScene");
    scene_->installEventFilter(this);
    auto* sceneLay = new QVBoxLayout(scene_);
    sceneLay->setContentsMargins(1, 1, 1, 1);
    sceneLay->setSpacing(0);

    pose_ = new Pose3DWidget(scene_);
    pose_->setMinimumSize(0, 0);          // let it fill the page freely
    sceneLay->addWidget(pose_, 1);
    lay->addWidget(scene_, 1);

    pip_ = new VideoWidget(scene_);
    pip_->setObjectName("monitorPip");
    pip_->setMinimumSize(0, 0);
    pip_->setSizePolicy(QSizePolicy::Fixed, QSizePolicy::Fixed);
    pip_->raise();                        // sibling above the GL surface

    auto* side = new QWidget(this);
    side->setObjectName("monitorSidebar");
    side->setFixedWidth(344);
    auto* sideLay = new QVBoxLayout(side);
    sideLay->setContentsMargins(20, 20, 20, 18);
    sideLay->setSpacing(12);

    auto* title = new QLabel(QStringLiteral("任务概览"), side);
    title->setObjectName("monitorTitle");
    sideLay->addWidget(title);
    state_ = new QLabel(QStringLiteral("◌ 未启动"), side);
    state_->setObjectName("monitorStateNeutral");
    state_->setMinimumHeight(40);
    state_->setAlignment(Qt::AlignCenter);
    sideLay->addWidget(state_);
    quality_ = new QLabel(QStringLiteral("标签 —  ·  置信度 —"), side);
    quality_->setObjectName("monitorMeta");
    sideLay->addWidget(quality_);

    auto addMetric = [side](QGridLayout* grid, int row, int col, const QString& caption, QLabel*& value) {
        auto* card = new QWidget(side);
        card->setObjectName("monitorMetric");
        auto* cardLay = new QVBoxLayout(card);
        cardLay->setContentsMargins(13, 10, 13, 10);
        cardLay->setSpacing(5);
        auto* name = new QLabel(caption, card);
        name->setObjectName("monitorCaption");
        value = new QLabel(QStringLiteral("—"), card);
        value->setObjectName("monitorValueDim");
        cardLay->addWidget(name);
        cardLay->addWidget(value);
        grid->addWidget(card, row, col);
    };
    auto* poseTitle = new QLabel(QStringLiteral("相对标签板 · 机体 FRD"), side);
    poseTitle->setObjectName("monitorSection");
    sideLay->addWidget(poseTitle);
    auto* poseGrid = new QGridLayout;
    poseGrid->setSpacing(8);
    addMetric(poseGrid, 0, 0, QStringLiteral("前向距离"), distance_);
    addMetric(poseGrid, 0, 1, QStringLiteral("右向偏差"), lateral_);
    addMetric(poseGrid, 1, 0, QStringLiteral("下向偏差"), vertical_);
    addMetric(poseGrid, 1, 1, QStringLiteral("板系航向"), heading_);
    sideLay->addLayout(poseGrid);

    auto* guidanceTitle = new QLabel(QStringLiteral("视觉制导输出"), side);
    guidanceTitle->setObjectName("monitorSection");
    sideLay->addWidget(guidanceTitle);
    auto* guidanceGrid = new QGridLayout;
    guidanceGrid->setSpacing(8);
    addMetric(guidanceGrid, 0, 0, QStringLiteral("ROLL · 目标角"), roll_);
    addMetric(guidanceGrid, 0, 1, QStringLiteral("PITCH · 目标角"), pitch_);
    addMetric(guidanceGrid, 1, 0, QStringLiteral("YAW · 目标角速率"), yawRate_);
    sideLay->addLayout(guidanceGrid);
    sideLay->addStretch(1);
    auto* note = new QLabel(QStringLiteral("位置为板心相对机体；飞控授权状态无回读。"), side);
    note->setObjectName("monitorNote");
    note->setWordWrap(true);
    sideLay->addWidget(note);
    lay->addWidget(side, 0);
}

void MonitorPage::resizeEvent(QResizeEvent* event)
{
    QWidget::resizeEvent(event);
    placePip();
}

bool MonitorPage::eventFilter(QObject* watched, QEvent* event)
{
    if (watched == scene_ && event->type() == QEvent::Resize) placePip();
    return QWidget::eventFilter(watched, event);
}

void MonitorPage::updateDetection(const DetectionSnapshot& snapshot)
{
    const bool valid = snapshot.fused_valid;
    showNumber(distance_, valid, snapshot.fused_distance_m, 2, QStringLiteral("m"));
    showNumber(lateral_, valid, snapshot.fused_y_m, 2, QStringLiteral("m"));
    showNumber(vertical_, valid, snapshot.fused_z_m, 2, QStringLiteral("m"));
    showNumber(heading_, valid, snapshot.fused_yaw_board_deg, 1, QStringLiteral("°"));
    showNumber(roll_, snapshot.pid_valid, snapshot.pid_roll_deg, 1, QStringLiteral("°"));
    showNumber(pitch_, snapshot.pid_valid, snapshot.pid_pitch_deg, 1, QStringLiteral("°"));
    showNumber(yawRate_, snapshot.pid_valid, snapshot.pid_yaw_rate_dps, 1, QStringLiteral("°/s"));
}

void MonitorPage::updateStatus(const DetectionStatus& status)
{
    switch (status.state) {
    case DetectionStatus::Idle:
        setTier(state_, "monitorStateNeutral"); state_->setText(QStringLiteral("◌ 未启动")); break;
    case DetectionStatus::OK:
        if (status.confidence >= 80) {
            setTier(state_, "monitorStateOk"); state_->setText(QStringLiteral("● 已锁定"));
        } else {
            setTier(state_, "monitorStateNeutral"); state_->setText(QStringLiteral("◌ 搜索标签"));
        }
        break;
    case DetectionStatus::Predicting:
        setTier(state_, "monitorStateWarn"); state_->setText(QStringLiteral("▲ 预测跟踪")); break;
    case DetectionStatus::Lost:
        setTier(state_, "monitorStateError"); state_->setText(QStringLiteral("✕ 信号丢失")); break;
    }
    quality_->setText(status.state == DetectionStatus::Idle
        ? QStringLiteral("标签 —  ·  置信度 —")
        : QStringLiteral("标签 %1/%2  ·  置信度 %3%")
              .arg(status.tagCount).arg(status.tagTotal).arg(status.confidence));
}

void MonitorPage::clear()
{
    updateDetection(DetectionSnapshot{});
    updateStatus(DetectionStatus{});
}

void MonitorPage::placePip()
{
    if (!pip_) return;
    const int width = std::min(pipW_, std::max(160, scene_->width() / 3));
    const int height = width * pipH_ / pipW_;
    pip_->setFixedSize(width, height);
    pip_->move(std::max(0, scene_->width() - width - pipMargin_),
               std::max(0, scene_->height() - height - pipMargin_));
    pip_->raise();
}
