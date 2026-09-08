#include "pose_3d_widget.h"
#include "theme.h"

#include <QPainter>
#include <QSurfaceFormat>
#include <QDateTime>
#include <QResizeEvent>
#include <QtMath>
#include <cmath>
#include <algorithm>

// ── GL helper ───────────────────────────────────────────────────────────
static inline void glColorQ(const QColor& c)  { glColor4f((float)c.redF(), (float)c.greenF(), (float)c.blueF(), (float)c.alphaF()); }
static inline void glColorQ(const QColor& c, float aMul) { glColor4f((float)c.redF(), (float)c.greenF(), (float)c.blueF(), (float)c.alphaF() * aMul); }

// ══════════════════════════════════════════════════════════════════════════
//  PoseHudOverlay — low-frequency transparent overlay (avoids GL readback)
// ══════════════════════════════════════════════════════════════════════════

PoseHudOverlay::PoseHudOverlay(QWidget* parent)
    : QWidget(parent)
{
    setAttribute(Qt::WA_TransparentForMouseEvents);
    setAttribute(Qt::WA_NoSystemBackground);
    setAttribute(Qt::WA_TranslucentBackground);
    setStyleSheet("background: transparent;");

    // Refresh at 10 Hz — smooth clock + status without GPU→CPU readback
    hudTimer_ = new QTimer(this);
    connect(hudTimer_, &QTimer::timeout, this, QOverload<>::of(&QWidget::update));
    hudTimer_->start(100);
}

void PoseHudOverlay::setSnapshot(const DetectionSnapshot& snap)
{
    snap_ = snap;
    hasData_ = true;
}

void PoseHudOverlay::reset()
{
    hasData_ = false;
    update();
}

void PoseHudOverlay::paintEvent(QPaintEvent*)
{
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing);

    int W = width(), H = height();

    // ── Corner brackets ─────────────────────────────────────────────
    {
        QColor brCol = token::poseHudBracket();
        float brLen = 18.0f, brGap = 10.0f;
        QPen brPen(brCol, 1.5f);
        p.setPen(brPen);

        p.drawLine(QPointF(brGap, brGap + brLen), QPointF(brGap, brGap));
        p.drawLine(QPointF(brGap, brGap), QPointF(brGap + brLen, brGap));
        p.drawLine(QPointF(W - brGap - brLen, brGap), QPointF(W - brGap, brGap));
        p.drawLine(QPointF(W - brGap, brGap), QPointF(W - brGap, brGap + brLen));
        p.drawLine(QPointF(brGap, H - brGap - brLen), QPointF(brGap, H - brGap));
        p.drawLine(QPointF(brGap, H - brGap), QPointF(brGap + brLen, H - brGap));
        p.drawLine(QPointF(W - brGap - brLen, H - brGap), QPointF(W - brGap, H - brGap));
        p.drawLine(QPointF(W - brGap, H - brGap), QPointF(W - brGap, H - brGap - brLen));
    }

    // ── Status pill (top-left) ───────────────────────────────────────
    {
        QString status;
        QColor statusColor, pillBg;
        if (!hasData_) {
            status = "等待数据";
            statusColor = token::textTertiary();
            pillBg = QColor(255,255,255,6);
        } else if (!snap_.fused_valid) {
            status = "● 丢失";
            statusColor = token::statusError();
            pillBg = QColor(255,82,82,20);
        } else if (snap_.fused_predicted) {
            status = "● 预测中";
            statusColor = token::statusWarn();
            pillBg = QColor(255,179,64,20);
        } else {
            status = QString("● 追踪中  |  %1 m  |  %2 标签")
                         .arg(snap_.fused_distance_m, 0, 'f', 2)
                         .arg(snap_.tag_count);
            statusColor = token::statusOk();
            pillBg = QColor(0,200,150,20);
        }

        p.setFont(QFont("Microsoft YaHei", 9, QFont::Bold));
        QFontMetrics fm(p.font());
        int txtW = fm.horizontalAdvance(status) + 18;
        int txtH = 24;
        int padX = 14, padY = 10;

        p.setPen(Qt::NoPen);
        p.setBrush(pillBg);
        p.drawRoundedRect(QRect(padX, padY, txtW, txtH), 8, 8);

        p.setBrush(Qt::NoBrush);
        p.setPen(QPen(statusColor, 0.5));
        p.drawRoundedRect(QRect(padX, padY, txtW, txtH), 8, 8);

        p.setPen(statusColor);
        p.drawText(QRect(padX, padY, txtW, txtH), Qt::AlignCenter, status);
    }

    // ── FPS counter (top-right) ──────────────────────────────────────
    if (hasData_) {
        QString fpsText = QString("%1 FPS").arg(snap_.fps, 0, 'f', 1);
        p.setFont(QFont("Consolas, Microsoft YaHei", 10, QFont::Bold));
        QFontMetrics fm(p.font());
        int fw = fm.horizontalAdvance(fpsText) + 18;
        int fh = 24;
        int fx = W - fw - 14, fy = 10;

        p.setPen(Qt::NoPen);
        p.setBrush(QColor(0,229,255,14));
        p.drawRoundedRect(QRect(fx, fy, fw, fh), 8, 8);

        p.setBrush(Qt::NoBrush);
        p.setPen(QPen(token::poseHudFps(), 0.5));
        p.drawRoundedRect(QRect(fx, fy, fw, fh), 8, 8);

        p.setPen(token::poseHudFps());
        p.drawText(QRect(fx, fy, fw, fh), Qt::AlignCenter, fpsText);
    }

    // ── Hint (bottom-left) — drag instructions ───────────────────────
    {
        p.setPen(token::textTertiary());
        p.setFont(QFont("Microsoft YaHei", 7));
        p.drawText(QRect(14, H - 22, W - 28, 16),
                   Qt::AlignLeft | Qt::AlignBottom,
                   "左键拖拽: 旋转  |  右键拖拽: 平移  |  滚轮: 缩放  |  双击: 复位");
    }

    // ── Axis legend (bottom-right) ───────────────────────────────────
    {
        p.setFont(QFont("Microsoft YaHei", 8, QFont::Bold));
        int lx = W - 160, ly = H - 38;
        QColor xc = token::poseLegendX(), yc = token::poseLegendY(), zc = token::poseLegendZ();
        p.setPen(xc); p.drawText(QRect(lx, ly, 50, 16), Qt::AlignLeft, "X →");
        p.setPen(yc); p.drawText(QRect(lx + 52, ly, 50, 16), Qt::AlignLeft, "Y ↑");
        p.setPen(zc); p.drawText(QRect(lx + 104, ly, 56, 16), Qt::AlignLeft, "Z ⊙");
    }

    // ── Real-time clock (bottom-right, above axis legend) — de-emphasised
    // small readout; shown only while a session is live so it never
    // competes with the tracked target for attention. ───────────────
    if (hasData_) {
        QString timeStr = QDateTime::currentDateTime().toString("HH:mm:ss");
        QFont clockFont(token::fontMono(), 9);
        clockFont.setStyleHint(QFont::Monospace);
        p.setFont(clockFont);
        p.setPen(token::poseLegendClock());
        p.drawText(QRect(W - 174, H - 56, 160, 14), Qt::AlignRight, timeStr);
    }

    p.end();
}

// ══════════════════════════════════════════════════════════════════════════
//  Pose3DWidget — pure OpenGL, no QPainter
// ══════════════════════════════════════════════════════════════════════════

Pose3DWidget::Pose3DWidget(QWidget* parent)
    : QOpenGLWidget(parent)
{
    QSurfaceFormat fmt;
    fmt.setVersion(2, 1);
    fmt.setProfile(QSurfaceFormat::CompatibilityProfile);
    fmt.setDepthBufferSize(24);
    fmt.setSamples(4);               // MSAA 4× — free edge AA on 5070
    fmt.setSwapInterval(1);          // VSync on — tear-free
    fmt.setSwapBehavior(QSurfaceFormat::DoubleBuffer);
    setFormat(fmt);

    setMinimumSize(200, 200);
    setMouseTracking(false);

    // HUD overlay — paints on top of GL, avoids GPU readback
    hud_ = new PoseHudOverlay(this);
    hud_->setGeometry(rect());

    // Refresh GL at up to ~30 fps — the 5070 handles this effortlessly
    paintTimer_.start();
    clockTimer_ = new QTimer(this);
    connect(clockTimer_, &QTimer::timeout, this, [this]() {
        if (pendingPaint_) {
            pendingPaint_ = false;
            paintTimer_.restart();
            QOpenGLWidget::update();
        }
    });
    clockTimer_->start(33);  // ~30 fps throttle (was 50ms / ~20 fps)
}

void Pose3DWidget::setTagLayout(const std::vector<TagLayoutInfo>& tags)
{
    tagLayout_ = tags;
    update();
}

void Pose3DWidget::applyTheme()
{
    // Backdrop gradient + HUD palette read tokens per paint, so a plain
    // update() repaints them; the GL clear colour is state and must be
    // re-applied inside the GL context.
    makeCurrent();
    const QColor cc = token::poseClearColor();
    glClearColor((float)cc.redF(), (float)cc.greenF(), (float)cc.blueF(), 1.0f);
    doneCurrent();
    if (hud_) hud_->update();
    update();
}

void Pose3DWidget::resetScene()
{
    latest_ = DetectionSnapshot{};
    hasData_ = false;
    trajectory_.clear();
    if (hud_) hud_->reset();
    update();
}

void Pose3DWidget::updatePose(const DetectionSnapshot& snap)
{
    latest_ = snap;
    hasData_ = true;

    // Forward to HUD overlay
    hud_->setSnapshot(snap);

    if (snap.fused_valid) {
        QVector3D cpos = cameraPosition();
        trajectory_.push_back(cpos);
        while ((int)trajectory_.size() > kMaxTrajectory)
            trajectory_.pop_front();

        camTarget_ = camTarget_ * 0.85f + cpos * 0.15f;
    }

    if (paintTimer_.hasExpired(kMinPaintIntervalMs)) {
        paintTimer_.restart();
        pendingPaint_ = false;
        update();
    } else {
        pendingPaint_ = true;
    }
}

QVector3D Pose3DWidget::cameraPosition() const
{
    if (!latest_.fused_valid) return {0, 0, 0.5f};

    double tx=latest_.fused_x_m, ty=latest_.fused_y_m, tz=latest_.fused_z_m;
    double r00=latest_.camR00, r01=latest_.camR01, r02=latest_.camR02;
    double r10=latest_.camR10, r11=latest_.camR11, r12=latest_.camR12;
    double r20=latest_.camR20, r21=latest_.camR21, r22=latest_.camR22;

    return {
        (float)(-(r00*tx + r10*ty + r20*tz)),
        (float)(-(r01*tx + r11*ty + r21*tz)),
        (float)(-(r02*tx + r12*ty + r22*tz))
    };
}

// ─── OpenGL Init ────────────────────────────────────────────────────────

void Pose3DWidget::initializeGL()
{
    initializeOpenGLFunctions();
    glEnable(GL_DEPTH_TEST);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glEnable(GL_LINE_SMOOTH);
    glLineWidth(1.0f);
    const QColor cc = token::poseClearColor();
    glClearColor((float)cc.redF(), (float)cc.greenF(), (float)cc.blueF(), 1.0f);
}

void Pose3DWidget::resizeGL(int w, int h)
{
    if (h < 1) h = 1;
    proj_.setToIdentity();
    proj_.perspective(45.0f, (float)w / (float)h, 0.01f, 10.0f);
}

void Pose3DWidget::resizeEvent(QResizeEvent* e)
{
    QOpenGLWidget::resizeEvent(e);
    if (hud_)
        hud_->setGeometry(rect());
}

// ─── OpenGL Paint — NO QPainter here (performance) ──────────────────────

void Pose3DWidget::paintGL()
{
    // ── Gradient background — two triangles, GPU sub-pixel smooth;
    //    corner colours come from tokens so theme switch just works ───
    glClear(GL_DEPTH_BUFFER_BIT);
    glMatrixMode(GL_PROJECTION);
    glPushMatrix();
    glLoadIdentity();
    glOrtho(0, 1, 0, 1, -1, 1);
    glMatrixMode(GL_MODELVIEW);
    glPushMatrix();
    glLoadIdentity();
    glDisable(GL_DEPTH_TEST);

    QColor cTL = token::poseBgTopLeft();
    QColor cTR = token::poseBgTopRight();
    QColor cBR = token::poseBgBottomRight();
    QColor cBL = token::poseBgBottomLeft();

    glBegin(GL_TRIANGLES);
    glColorQ(cTL);  glVertex2f(0, 1);
    glColorQ(cTR);  glVertex2f(1, 1);
    glColorQ(cBR);  glVertex2f(1, 0);

    glColorQ(cTL);  glVertex2f(0, 1);
    glColorQ(cBR);  glVertex2f(1, 0);
    glColorQ(cBL);  glVertex2f(0, 0);
    glEnd();
    glEnable(GL_DEPTH_TEST);
    glPopMatrix();
    glMatrixMode(GL_PROJECTION);
    glPopMatrix();
    glMatrixMode(GL_MODELVIEW);

    // Orbit camera
    float ry = qDegreesToRadians(camYaw_);
    float rp = qDegreesToRadians(camPitch_);
    QVector3D eye(camTarget_.x() + camDist_ * cos(rp) * sin(ry),
                  camTarget_.y() + camDist_ * sin(rp),
                  camTarget_.z() + camDist_ * cos(rp) * cos(ry));
    view_.setToIdentity();
    view_.lookAt(eye, camTarget_, {0, 1, 0});

    glMatrixMode(GL_PROJECTION);
    glLoadMatrixf(proj_.constData());
    glMatrixMode(GL_MODELVIEW);
    glLoadMatrixf(view_.constData());

    // Fixed-function drawing
    drawGrid();
    drawTagMarkers();
    drawTrajectory();
    drawCameraFrustum();
}

// ─── Grid ───────────────────────────────────────────────────────────────

void Pose3DWidget::drawGrid()
{
    const float extent = 0.5f;
    const float step   = 0.05f;

    // Wall fill
    glColorQ(token::poseWallFill());
    glBegin(GL_QUADS);
    glVertex3f(-extent, -extent, -0.0002f);
    glVertex3f( extent, -extent, -0.0002f);
    glVertex3f( extent,  extent, -0.0002f);
    glVertex3f(-extent,  extent, -0.0002f);
    glEnd();

    // Grid lines
    QColor gmaj = token::poseGridMajor(), gmin = token::poseGridMinor();
    glBegin(GL_LINES);
    for (float v = -extent; v <= extent + 0.001f; v += step) {
        bool major = (std::fmod(std::fabs(v), 0.1f) < 0.001f);
        glColorQ(major ? gmaj : gmin);
        glVertex3f(-extent, v, 0.0f); glVertex3f(extent, v, 0.0f);
        glVertex3f(v, -extent, 0.0f); glVertex3f(v, extent, 0.0f);
    }
    glEnd();

    // Axes
    glLineWidth(2.5f);
    glBegin(GL_LINES);
    glColorQ(token::poseAxisX());    glVertex3f(0, 0, 0); glVertex3f(0.25f, 0, 0);
    glColorQ(token::poseAxisXDim()); glVertex3f(0, 0, 0); glVertex3f(-0.10f, 0, 0);
    glColorQ(token::poseAxisY());    glVertex3f(0, 0, 0); glVertex3f(0, 0.25f, 0);
    glColorQ(token::poseAxisYDim()); glVertex3f(0, 0, 0); glVertex3f(0, -0.10f, 0);
    glColorQ(token::poseAxisZ());    glVertex3f(0, 0, 0); glVertex3f(0, 0, 0.25f);
    glEnd();
    glLineWidth(1.0f);

    // Arrowheads
    glColorQ(token::poseAxisX());
    glBegin(GL_TRIANGLES);
    glVertex3f(0.25f, 0, 0); glVertex3f(0.22f, 0.008f, 0); glVertex3f(0.22f, -0.008f, 0);
    glEnd();
    glColorQ(token::poseAxisY());
    glBegin(GL_TRIANGLES);
    glVertex3f(0, 0.25f, 0); glVertex3f(0.008f, 0.22f, 0); glVertex3f(-0.008f, 0.22f, 0);
    glEnd();
    glColorQ(token::poseAxisZ());
    glBegin(GL_TRIANGLES);
    glVertex3f(0, 0, 0.25f); glVertex3f(0, 0.008f, 0.22f); glVertex3f(0, -0.008f, 0.22f);
    glEnd();
}

// ─── Tags ───────────────────────────────────────────────────────────────

void Pose3DWidget::drawTagMarkers()
{
    for (const auto& tag : tagLayout_) {
        bool detected = false;
        for (const auto& ts : latest_.tags) {
            if (ts.id == tag.id) { detected = true; break; }
        }

        float hw = std::max((float)tag.size_m * 0.5f, 0.008f);
        float wx = (float)tag.x_m;
        float wy = (float)tag.y_m;

        if (detected) {
            float height = std::max(hw * 1.2f, 0.010f);
            QColor topCol = token::poseTagDetectedTop();
            QColor sideTop = token::poseTagDetected();
            QColor sideBot = token::poseTagDetectedSide();

            glColorQ(topCol);
            glBegin(GL_QUADS);
            glVertex3f(wx - hw, wy - hw, height); glVertex3f(wx + hw, wy - hw, height);
            glVertex3f(wx + hw, wy + hw, height); glVertex3f(wx - hw, wy + hw, height);
            glEnd();

            auto side = [&](float x1, float y1, float x2, float y2) {
                glBegin(GL_QUADS);
                glColorQ(sideTop, 0.55f);  glVertex3f(x1, y1, height);
                glVertex3f(x2, y2, height);
                glColorQ(sideBot, 0.25f);  glVertex3f(x2, y2, 0.0f);
                glVertex3f(x1, y1, 0.0f);
                glEnd();
            };
            side(wx - hw, wy - hw, wx + hw, wy - hw); side(wx + hw, wy - hw, wx + hw, wy + hw);
            side(wx + hw, wy + hw, wx - hw, wy + hw); side(wx - hw, wy + hw, wx - hw, wy - hw);

            glColorQ(sideTop, 0.20f);
            glBegin(GL_LINES); glVertex3f(wx, wy, height); glVertex3f(wx, wy, 0.0f); glEnd();

            glColorQ(sideTop, 0.25f);
            glBegin(GL_LINE_LOOP);
            glVertex3f(wx - hw, wy - hw, 0.001f); glVertex3f(wx + hw, wy - hw, 0.001f);
            glVertex3f(wx + hw, wy + hw, 0.001f); glVertex3f(wx - hw, wy + hw, 0.001f);
            glEnd();

        } else {
            glColorQ(token::poseTagIdleFill(), 0.45f);
            glBegin(GL_QUADS);
            glVertex3f(wx - hw, wy - hw, 0.0005f); glVertex3f(wx + hw, wy - hw, 0.0005f);
            glVertex3f(wx + hw, wy + hw, 0.0005f); glVertex3f(wx - hw, wy + hw, 0.0005f);
            glEnd();
            glColorQ(token::poseTagIdleBorder(), 0.7f);
            glBegin(GL_LINE_LOOP);
            glVertex3f(wx - hw, wy - hw, 0.001f); glVertex3f(wx + hw, wy - hw, 0.001f);
            glVertex3f(wx + hw, wy + hw, 0.001f); glVertex3f(wx - hw, wy + hw, 0.001f);
            glEnd();
        }
    }
}

// ─── Camera frustum ─────────────────────────────────────────────────────

void Pose3DWidget::drawCameraFrustum()
{
    if (!hasData_ || !latest_.fused_valid) return;

    QVector3D cpos = cameraPosition();
    float cx = cpos.x(), cy = cpos.y(), cz = cpos.z();

    float fwdX = (float)latest_.camR20, fwdY = (float)latest_.camR21, fwdZ = (float)latest_.camR22;
    float rightX= (float)latest_.camR00, rightY= (float)latest_.camR01, rightZ= (float)latest_.camR02;
    float camUpX= (float)(-latest_.camR10), camUpY= (float)(-latest_.camR11), camUpZ= (float)(-latest_.camR12);

    bool predicted = latest_.fused_predicted;
    QColor bodyCol = predicted ? token::poseCameraPredict() : token::poseCameraSolid();
    QColor lineCol = predicted ? token::poseCameraLinePred() : token::poseCameraLine();
    QColor originCol = predicted ? token::poseCameraToOriginPred() : token::poseCameraToOrigin();

    const int nSeg = 8;
    float bodyR = 0.012f;
    glColorQ(bodyCol);
    glBegin(GL_TRIANGLE_FAN);
    glVertex3f(cx, cy, cz);
    for (int i = 0; i <= nSeg; i++) {
        float a = (float)i / nSeg * 2.0f * (float)M_PI;
        glVertex3f(cx + bodyR * cos(a), cy, cz + bodyR * sin(a));
    }
    glEnd();
    glBegin(GL_TRIANGLE_FAN);
    glVertex3f(cx, cy, cz);
    for (int i = 0; i <= nSeg; i++) {
        float a = (float)i / nSeg * 2.0f * (float)M_PI;
        glVertex3f(cx + bodyR * cos(a), cy + bodyR * sin(a), cz);
    }
    glEnd();

    float fovH = 0.35f, fovV = 0.25f;
    float rayLen = latest_.fused_distance_m * 0.65f;
    if (rayLen < 0.08f) rayLen = 0.08f;
    if (rayLen > 1.5f)  rayLen = 1.5f;

    auto rayPt = [&](float dh, float dv) -> QVector3D {
        float rx = fwdX + dh * fovH * rightX + dv * fovV * camUpX;
        float ry = fwdY + dh * fovH * rightY + dv * fovV * camUpY;
        float rz = fwdZ + dh * fovH * rightZ + dv * fovV * camUpZ;
        float rn = sqrt(rx*rx + ry*ry + rz*rz);
        return QVector3D(cx + rx/rn * rayLen, cy + ry/rn * rayLen, cz + rz/rn * rayLen);
    };

    QVector3D tl = rayPt(-1,  1), tr = rayPt( 1,  1);
    QVector3D br = rayPt( 1, -1), bl = rayPt(-1, -1);

    glLineWidth(1.5f);
    glColorQ(lineCol);
    glBegin(GL_LINES);
    glVertex3f(cx, cy, cz); glVertex3f(tl.x(), tl.y(), tl.z());
    glVertex3f(cx, cy, cz); glVertex3f(tr.x(), tr.y(), tr.z());
    glVertex3f(cx, cy, cz); glVertex3f(br.x(), br.y(), br.z());
    glVertex3f(cx, cy, cz); glVertex3f(bl.x(), bl.y(), bl.z());
    glEnd();
    glColorQ(lineCol, 0.67f);
    glBegin(GL_LINE_LOOP);
    glVertex3f(tl.x(), tl.y(), tl.z()); glVertex3f(tr.x(), tr.y(), tr.z());
    glVertex3f(br.x(), br.y(), br.z()); glVertex3f(bl.x(), bl.y(), bl.z());
    glEnd();
    glLineWidth(1.0f);

    glColorQ(originCol);
    glBegin(GL_LINES); glVertex3f(cx, cy, cz); glVertex3f(0, 0, 0); glEnd();
}

// ─── Trajectory ─────────────────────────────────────────────────────────

void Pose3DWidget::drawTrajectory()
{
    if (trajectory_.size() < 2) return;
    int n = (int)trajectory_.size();
    QColor trCol = token::poseTrail();

    glLineWidth(2.0f);
    glBegin(GL_LINE_STRIP);
    for (int i = 0; i < n; i++) {
        float t = (float)i / (float)(n - 1);
        float alpha = 0.20f + t * 0.60f;
        glColorQ(trCol, alpha / trCol.alphaF());
        const QVector3D& pt = trajectory_[i];
        glVertex3f(pt.x(), pt.y(), pt.z());
    }
    glEnd();
    glLineWidth(1.0f);
}

// ─── Mouse ──────────────────────────────────────────────────────────────

void Pose3DWidget::mousePressEvent(QMouseEvent* event)
{
    if (event->button() == Qt::LeftButton) {
        orbiting_ = true;
        lastMouse_ = event->pos();
        setCursor(Qt::ClosedHandCursor);
    } else if (event->button() == Qt::RightButton) {
        panning_ = true;
        lastMouse_ = event->pos();
        setCursor(Qt::SizeAllCursor);
    }
}

void Pose3DWidget::mouseMoveEvent(QMouseEvent* event)
{
    QPoint d = event->pos() - lastMouse_;
    lastMouse_ = event->pos();

    if (orbiting_) {
        camYaw_   += d.x() * 0.4f;
        camPitch_  = std::clamp(camPitch_ - d.y() * 0.4f, -85.0f, 85.0f);
        update();
    } else if (panning_) {
        float scale = camDist_ * 0.004f;
        float ry = qDegreesToRadians(camYaw_);
        float rightX = cos(ry), rightZ = -sin(ry);
        float upY = 1.0f;
        camTarget_ += QVector3D(-d.x() * scale * rightX,
                                 d.y() * scale * upY,
                                -d.x() * scale * rightZ);
        update();
    }
}

void Pose3DWidget::mouseReleaseEvent(QMouseEvent* event)
{
    if (event->button() == Qt::LeftButton && orbiting_) {
        orbiting_ = false;
        setCursor(Qt::ArrowCursor);
    } else if (event->button() == Qt::RightButton && panning_) {
        panning_ = false;
        setCursor(Qt::ArrowCursor);
    }
}

void Pose3DWidget::wheelEvent(QWheelEvent* event)
{
    float d = event->angleDelta().y() / 120.0f;
    camDist_ = std::clamp(camDist_ * (d > 0 ? 0.85f : 1.0f / 0.85f), 0.08f, 4.0f);
    update();
}
