#pragma once

#include <QWidget>

#include <memory>
#include <vector>

#include "flight_channels.h"

class QLabel;
struct DetectionSnapshot;
struct DetectionStatus;

// Flight target-data panel (数据显示 left column): global status pill and
// config-driven numeric channels (see config/flight_channels.txt). Live
// camera/3D live elsewhere (MonitorPage / debug PIP strip), not here.
class FlightView : public QWidget
{
    Q_OBJECT
public:
    explicit FlightView(QWidget* parent = nullptr);

    void updateDetection(const DetectionSnapshot& snap);
    void updateStatus(const DetectionStatus& status);
    void clear();

private:
    struct Card {
        FlightChannel def;
        bool hero = false;
        QLabel* label = nullptr;   // name/label text
        QLabel* value = nullptr;   // numeric text
        QLabel* unit = nullptr;    // unit text
    };

    void rebuildChannels();
    void render();

    // Resolve a channel def to its current value. Returns false when the
    // value is not meaningful right now (idle / not valid), in which case the
    // card shows "--".
    bool resolve(const FlightChannel& def, double& out) const;

    QLabel* pill_ = nullptr;
    QLabel* alert_ = nullptr;

    std::vector<Card> heroes_;
    std::vector<Card> normals_;

    std::unique_ptr<DetectionSnapshot> snap_;
    std::unique_ptr<DetectionStatus> status_;
};
