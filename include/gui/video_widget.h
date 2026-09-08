#pragma once

#include <QWidget>
#include <QImage>
#include <QMutex>
#include <QSize>
#include <QColor>
#include <QString>

struct DetectionSnapshot;

class VideoWidget : public QWidget
{
    Q_OBJECT
public:
    explicit VideoWidget(QWidget* parent = nullptr);

    Q_INVOKABLE void displayFrame(const QImage& frame);
    void clear();

    QSize minimumSizeHint() const override { return QSize(320, 180); }
    QSize sizeHint() const override { return QSize(640, 360); }
    bool hasHeightForWidth() const override { return true; }
    int  heightForWidth(int w) const override;

protected:
    void paintEvent(QPaintEvent* event) override;
    void resizeEvent(QResizeEvent* event) override;

private:
    QImage currentFrame_;
    QMutex mutex_;
    bool hasFrame_ = false;
    double aspectRatio_ = 16.0 / 9.0;
    // 平滑缩放缓存：同一帧在窗口尺寸不变时只缩放一次，避免 paintEvent 被
    // 重复触发（遮挡/raise/resize）时每帧重算整幅 scaled。
    QImage scaledCache_;
    QSize scaledKey_;
    bool frameDirty_ = false;
};
