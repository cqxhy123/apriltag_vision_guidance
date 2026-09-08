#pragma once

#include <QOpenGLWidget>
#include <QOpenGLFunctions>
#include <QMatrix4x4>
#include <QVector3D>
#include <QMouseEvent>
#include <QWheelEvent>
#include <QTimer>
#include <QDateTime>
#include <QWidget>
#include <QPainter>
#include <vector>
#include <deque>

#include "detection_snapshot.h"

struct TagLayoutInfo {
    int    id;
    double x_m, y_m;
    double size_m;
};

// ── Transparent HUD overlay on top of the GL widget ──────────────────

class PoseHudOverlay : public QWidget
{
    Q_OBJECT
public:
    explicit PoseHudOverlay(QWidget* parent = nullptr);
    void setSnapshot(const DetectionSnapshot& snap);
    void reset();   // 会话结束 — 回到"等待数据"

protected:
    void paintEvent(QPaintEvent*) override;

private:
    DetectionSnapshot snap_;
    bool hasData_ = false;
    QTimer* hudTimer_ = nullptr;
};

// ── 3D viewport — pure OpenGL, no QPainter ───────────────────────────

class Pose3DWidget : public QOpenGLWidget, protected QOpenGLFunctions
{
    Q_OBJECT
public:
    explicit Pose3DWidget(QWidget* parent = nullptr);

    void setTagLayout(const std::vector<TagLayoutInfo>& tags);
    void updatePose(const DetectionSnapshot& snapshot);
    void resetScene();   // 会话结束 — 清空轨迹 / 数据 / HUD

    // Re-read token-driven colours after a theme switch (GL clear colour,
    // backdrop gradient, HUD palette). Scene data is untouched.
    void applyTheme();

protected:
    void initializeGL() override;
    void resizeGL(int w, int h) override;
    void paintGL() override;

    void mousePressEvent(QMouseEvent* event) override;
    void mouseMoveEvent(QMouseEvent* event) override;
    void mouseReleaseEvent(QMouseEvent* event) override;
    void wheelEvent(QWheelEvent* event) override;

    void resizeEvent(QResizeEvent* e) override;

private:
    void drawGrid();
    void drawTagMarkers();
    void drawCameraFrustum();
    void drawTrajectory();

    QVector3D cameraPosition() const;

    DetectionSnapshot latest_;
    std::vector<TagLayoutInfo> tagLayout_;
    std::deque<QVector3D> trajectory_;
    bool hasData_ = false;

    // Orbit camera
    float camYaw_   = 25.0f;
    float camPitch_ = 35.0f;
    float camDist_  = 0.7f;
    QVector3D camTarget_ = {0, 0, 0.4f};

    // Mouse
    bool orbiting_ = false;
    bool panning_  = false;
    QPoint lastMouse_;

    QMatrix4x4 proj_, view_;

    PoseHudOverlay* hud_ = nullptr;
    QTimer* clockTimer_ = nullptr;
    QElapsedTimer paintTimer_;   // throttle GL repaint rate
    bool pendingPaint_ = false;

    static constexpr int kMaxTrajectory = 500;
    static constexpr int kMinPaintIntervalMs = 33;   // ~30 fps max for GL
};
