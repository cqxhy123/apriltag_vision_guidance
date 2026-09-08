#include "video_widget.h"
#include "theme.h"

#include <QPainter>
#include <QPainterPath>
#include <QResizeEvent>

VideoWidget::VideoWidget(QWidget* parent)
    : QWidget(parent)
{
    setAttribute(Qt::WA_OpaquePaintEvent);
    setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Preferred);
    // 最小尺寸放宽：相机页/画中画都可能在较矮区域显示，16:9 视频需能正常收缩
    setMinimumSize(320, 200);
}

int VideoWidget::heightForWidth(int w) const
{
    if (aspectRatio_ <= 0) return w;
    return qMax(180, (int)(w / aspectRatio_));
}

void VideoWidget::displayFrame(const QImage& frame)
{
    QMutexLocker lock(&mutex_);
    if (currentFrame_.size() != frame.size()) {
        double newAR = (double)frame.width() / (double)frame.height();
        if (qAbs(newAR - aspectRatio_) > 0.001) {
            aspectRatio_ = newAR;
            updateGeometry();
        }
    }
    currentFrame_ = frame;
    hasFrame_ = true;
    frameDirty_ = true;
    update();
}

void VideoWidget::clear()
{
    QMutexLocker lock(&mutex_);
    hasFrame_ = false;
    scaledCache_ = QImage();
    scaledKey_ = QSize();
    frameDirty_ = true;
    update();
}

void VideoWidget::paintEvent(QPaintEvent*)
{
    QPainter p(this);
    p.setRenderHint(QPainter::SmoothPixmapTransform);

    QMutexLocker lock(&mutex_);

    QRectF bounds = rect().adjusted(0.5, 0.5, -0.5, -0.5);
    QPainterPath rounded;
    rounded.addRoundedRect(bounds, 10, 10);
    p.setClipPath(rounded);

    if (!hasFrame_) {
        p.fillRect(rect(), token::videoNoSignal());
        p.setRenderHint(QPainter::Antialiasing);

        int cx = width() / 2, cy = height() / 2;

        // ── Camera icon — simple geometric silhouette ────────────────
        QColor iconCol = token::videoOfflineIcon();
        QPen iconPen(iconCol, 1.2);
        iconPen.setCapStyle(Qt::RoundCap);
        iconPen.setJoinStyle(Qt::RoundJoin);
        p.setPen(iconPen);
        p.setBrush(Qt::NoBrush);

        int iconW = 48, iconH = 34;
        int ix = cx - iconW / 2, iy = cy - iconH / 2 - 18;

        // Camera body
        p.drawRoundedRect(QRect(ix, iy, iconW, iconH), 7, 7);

        // Lens (inner circle)
        int lensR = 10;
        p.setPen(QPen(iconCol, 1.0));
        p.drawEllipse(QPoint(cx, iy + iconH / 2), lensR, lensR);

        // Flash/prism on top
        int prismW = 16, prismH = 8;
        p.drawLine(ix + iconW / 2 - prismW / 2, iy, ix + iconW / 2 + prismW / 2, iy);
        p.drawLine(ix + iconW / 2 - prismW / 2, iy, ix + iconW / 2, iy - prismH);
        p.drawLine(ix + iconW / 2 + prismW / 2, iy, ix + iconW / 2, iy - prismH);

        // ── Text ─────────────────────────────────────────────────────
        QFont titleFont("Microsoft YaHei", 11, QFont::Bold);
        p.setFont(titleFont);
        p.setPen(token::videoOfflineText());
        p.drawText(QRect(0, cy + 22, width(), 22), Qt::AlignHCenter, "无视频信号");

        QFont subFont("Microsoft YaHei", 8, QFont::Medium);
        p.setFont(subFont);
        p.setPen(token::textTertiary());
        p.drawText(QRect(0, cy + 44, width(), 18), Qt::AlignHCenter,
                   "文件 → 打开摄像头 / 打开视频");

        p.setPen(QPen(token::videoOfflineIcon(), 1.0));
        p.drawRoundedRect(bounds, 10, 10);
        return;
    }

    if (frameDirty_ || scaledCache_.isNull() || scaledKey_ != size()) {
        scaledCache_ = currentFrame_.scaled(size(), Qt::KeepAspectRatio,
                                           Qt::SmoothTransformation);
        scaledKey_ = size();
        frameDirty_ = false;
    }
    const QImage& scaled = scaledCache_;
    int x = (width() - scaled.width()) / 2;
    int y = (height() - scaled.height()) / 2;

    p.fillRect(rect(), token::videoLetterbox());
    p.drawImage(QPoint(x, y), scaled);
    p.setClipping(false);
    p.setPen(QPen(token::poseGridMajor(), 1.0));
    p.drawRoundedRect(bounds, 10, 10);
}

void VideoWidget::resizeEvent(QResizeEvent* event)
{
    QWidget::resizeEvent(event);
    update();
}
