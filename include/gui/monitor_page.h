#pragma once

#include <QWidget>

class Pose3DWidget;
class VideoWidget;

// ─── Flight "实时监控" page ─────────────────────────────────────────────
// Large 3D pose scene fills the page; a small live-camera PiP is overlaid in
// the bottom-right corner. The PiP must stay a SIBLING of the OpenGL widget
// (a child of MonitorPage, never of Pose3DWidget) so it paints above the GL
// surface; position is recomputed in resizeEvent.

class MonitorPage : public QWidget
{
    Q_OBJECT
public:
    explicit MonitorPage(QWidget* parent = nullptr);

    Pose3DWidget* pose() const { return pose_; }
    VideoWidget*  pip()  const { return pip_; }

protected:
    void resizeEvent(QResizeEvent* event) override;

private:
    void placePip();

    Pose3DWidget* pose_ = nullptr;
    VideoWidget*  pip_  = nullptr;

    int pipW_ = 300;
    int pipH_ = 180;
    int pipMargin_ = 14;
};
