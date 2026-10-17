#include "flight_view.h"

#include "detection_snapshot.h"
#include "detection_worker.h"   // DetectionStatus
#include "platform_utils.h"
#include "theme.h"

#include <QHBoxLayout>
#include <QGridLayout>
#include <QVBoxLayout>
#include <QLabel>
#include <QFont>
#include <QStyle>

#include <cmath>

namespace {

void retier(QLabel* label, const char* name)
{
    if (label->objectName() != QLatin1String(name)) {
        label->setObjectName(QLatin1String(name));
        label->style()->unpolish(label);
        label->style()->polish(label);
    }
}

} // namespace

FlightView::FlightView(QWidget* parent)
    : QWidget(parent)
{
    status_ = std::make_unique<DetectionStatus>();
    snap_   = std::make_unique<DetectionSnapshot>();

    auto* root = new QVBoxLayout(this);
    root->setContentsMargins(20, 16, 20, 16);
    root->setSpacing(14);

    // ── Global status pill + alert band ─────────────────────────────
    auto* topRow = new QHBoxLayout;
    topRow->setSpacing(12);

    pill_ = new QLabel("◌ 未启动");
    pill_->setObjectName("flightPillNeutral");
    pill_->setFixedHeight(42);
    pill_->setAlignment(Qt::AlignCenter);
    pill_->setContentsMargins(18, 0, 18, 0);
    topRow->addWidget(pill_);

    alert_ = new QLabel("✕ 视觉信号丢失 — 位姿为预测或无效");
    alert_->setObjectName("flightAlertCrit");
    alert_->setFixedHeight(42);
    alert_->setAlignment(Qt::AlignCenter);
    alert_->setVisible(false);
    topRow->addWidget(alert_, 1);
    root->addLayout(topRow);

    // ── Channel cards, config-driven ────────────────────────────────
    std::vector<FlightChannel> channels;
    read_flight_channels(resolvePath("config/flight_channels.txt"), channels);

    struct NewCard { QWidget* widget; QLabel* label; QLabel* value; QLabel* unit; };
    auto makeCard = [this](const FlightChannel& def, bool hero) {
        NewCard nc;
        nc.widget = new QWidget(this);
        nc.widget->setObjectName("flightCard");
        nc.widget->setMinimumHeight(hero ? 132 : 92);

        auto* lay = new QVBoxLayout(nc.widget);
        lay->setContentsMargins(16, 12, 16, 12);
        lay->setSpacing(6);

        nc.label = new QLabel(QString::fromStdString(def.label), nc.widget);
        nc.label->setObjectName("flightLabel");
        QFont lf(token::fontUi());
        lf.setPixelSize(hero ? 16 : 14);
        lf.setWeight(QFont::DemiBold);
        nc.label->setFont(lf);
        lay->addWidget(nc.label);

        nc.value = new QLabel("--", nc.widget);
        nc.value->setObjectName("flightValue");
        QFont vf(token::fontMono());
        vf.setPixelSize(hero ? 60 : 34);
        vf.setWeight(QFont::Bold);
        nc.value->setFont(vf);
        nc.value->setAlignment(Qt::AlignLeft | Qt::AlignBottom);

        nc.unit = new QLabel(QString::fromStdString(def.unit), nc.widget);
        nc.unit->setObjectName("flightUnit");
        QFont uf(token::fontUi());
        uf.setPixelSize(hero ? 18 : 14);
        nc.unit->setFont(uf);
        nc.unit->setAlignment(Qt::AlignLeft | Qt::AlignBottom);

        auto* row = new QHBoxLayout;
        row->setSpacing(8);
        row->addWidget(nc.value, 1);
        row->addWidget(nc.unit, 0);
        row->addStretch(0);
        lay->addLayout(row);
        lay->addStretch(1);
        return nc;
    };

    auto* heroRow = new QHBoxLayout;
    heroRow->setSpacing(14);
    auto* normalGrid = new QGridLayout;
    normalGrid->setSpacing(12);

    for (const auto& def : channels) {
        if (!def.enabled) continue;
        bool hero = def.hero && heroes_.size() < 2;   // at most two heroes
        NewCard nc = makeCard(def, hero);
        Card c;
        c.def = def;
        c.hero = hero;
        c.label = nc.label;
        c.value = nc.value;
        c.unit  = nc.unit;
        if (hero) {
            heroes_.push_back(c);
            heroRow->addWidget(nc.widget, 1);
        } else {
            normals_.push_back(c);
            const int index = static_cast<int>(normals_.size()) - 1;
            normalGrid->addWidget(nc.widget, index / 3, index % 3);
        }
    }
    if (!heroes_.empty())  root->addLayout(heroRow);
    if (!normals_.empty()) root->addLayout(normalGrid);

    root->addStretch(1);

    render();
}

bool FlightView::resolve(const FlightChannel& def, double& out) const
{
    if (!status_ || status_->state == DetectionStatus::Idle)
        return false;

    const bool validPose = snap_ && snap_->fused_valid;

    if      (def.key == "conf") { out = status_->confidence;                       return true; }
    else if (def.key == "fps")  { if (status_->fps > 0.0) { out = status_->fps; return true; } }
    else if (def.key == "tags") { out = status_->tagCount;                          return true; }
    else if (def.key == "rpe")  { if (status_->tagMaxRpe >= 0.0) { out = status_->tagMaxRpe; return true; } }
    else if (def.key == "dist") { if (validPose) { out = snap_->fused_distance_m; return true; } }
    else if (def.key == "x")    { if (validPose) { out = snap_->fused_x_m;        return true; } }
    else if (def.key == "y")    { if (validPose) { out = snap_->fused_y_m;        return true; } }
    else if (def.key == "z")    { if (validPose) { out = snap_->fused_z_m;        return true; } }
    else if (def.key == "roll") { if (validPose) { out = snap_->fused_roll_deg;   return true; } }
    else if (def.key == "pitch"){ if (validPose) { out = snap_->fused_pitch_deg;  return true; } }
    else if (def.key == "yaw")  { if (validPose) { out = snap_->fused_yaw_deg;    return true; } }
    // 默认前视安装下机头相对板面的航向；报文用四元数表达完整实际姿态
    else if (def.key == "vyaw") { if (validPose) { out = snap_->fused_yaw_board_deg; return true; } }
    else if (def.key == "vx")   { if (validPose) { out = snap_->fused_vx_mps;     return true; } }
    else if (def.key == "vy")   { if (validPose) { out = snap_->fused_vy_mps;     return true; } }
    // 制导输出：pid_valid 为真即显示（含视觉丢失回中期间，此时数值正在按速率归零）
    else if (def.key == "pid_roll") { if (snap_->pid_valid) { out = snap_->pid_roll_deg;  return true; } }
    else if (def.key == "pid_pitch"){ if (snap_->pid_valid) { out = snap_->pid_pitch_deg; return true; } }
    else if (def.key == "pid_yaw")  { if (snap_->pid_valid) { out = snap_->pid_yaw_rate_dps; return true; } }
    return false;
}

void FlightView::render()
{
    // Global pill + alert from the cached status.
    if (!status_ || status_->state == DetectionStatus::Idle) {
        retier(pill_, "flightPillNeutral");
        pill_->setText("◌ 未启动");
        alert_->setVisible(false);
    } else {
        QString text; const char* name = "flightPillNeutral";
        bool showAlert = false;
        switch (status_->state) {
        case DetectionStatus::OK:
            if (status_->confidence >= 80) { name = "flightPillOk";   text = "● 已锁定"; }
            else                           { name = "flightPillNeutral"; text = "◌ 搜索标签"; }
            break;
        case DetectionStatus::Predicting:
            name = "flightPillWarn"; text = "▲ 预测跟踪"; break;
        case DetectionStatus::Lost:
            name = "flightPillCrit"; text = "✕ 信号丢失"; showAlert = true; break;
        default:
            break;
        }
        retier(pill_, name);
        pill_->setText(text);
        alert_->setVisible(showAlert);
    }

    // Channel cards.
    auto setCard = [this](Card& card) {
        double v = 0.0;
        if (resolve(card.def, v)) {
            retier(card.value, "flightValue");
            card.value->setText(QString::number(v, 'f', card.def.decimals));
        } else {
            retier(card.value, "flightValueDim");
            card.value->setText("--");
        }
    };
    for (auto& c : heroes_)  setCard(c);
    for (auto& c : normals_) setCard(c);
}

void FlightView::updateDetection(const DetectionSnapshot& snap)
{
    *snap_ = snap;
    render();
}

void FlightView::updateStatus(const DetectionStatus& status)
{
    *status_ = status;
    render();
}

void FlightView::clear()
{
    *status_ = DetectionStatus{};
    *snap_   = DetectionSnapshot{};
    render();
}
