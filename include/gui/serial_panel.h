#pragma once

#include <QWidget>
#include <QString>

class QPushButton;
class QPlainTextEdit;
class QLabel;

// Persistent serial monitor (跟随检测 only) — mirrors the live MSG_GUIDANCE_TARGET TX
// (hex) + RX bytes emitted by the DetectionWorker (no own port). Used as the
// 调试「串口」tool page and the right half of 飞行「数据显示」.
// The state line below the header reflects the DETECTION link, fed by
// MainWindow via setFollowLink / setFollowIdle.
class SerialPanel : public QWidget
{
    Q_OBJECT
public:
    explicit SerialPanel(QWidget* parent = nullptr);
    ~SerialPanel() override;

    // Connected to DetectionWorker::serialTraffic by MainWindow.
public slots:
    void followTraffic(const QString& txHex, const QString& rxText);

    // Detection-link feedback. MainWindow forwards the worker's per-frame
    // serial state here.
    void setFollowLink(bool connected, bool retrying, int attempt,
                       const QString& reason, const QString& port);
    void setFollowIdle(bool enableSerial);   // no detection running
    void clearLogs();

private slots:
    void onClearClicked();

private:
    void appendTo(QPlainTextEdit* view, const QString& text, int maxLines);
    void renderState();

    QPushButton*  clearBtn_ = nullptr;
    QPlainTextEdit* txView_ = nullptr;
    QPlainTextEdit* rxView_ = nullptr;
    QLabel*       stateLabel_ = nullptr;

    QString       lastTx_;        // de-dupe consecutive identical TX frames

    // Cached detection-link state (follow mode).
    bool    followConnected_ = false;
    bool    followRetrying_ = false;
    int     followAttempt_ = 0;
    QString followReason_;
    QString followPort_;
    bool    followShowIdle_ = true;   // default until a real state arrives
    QString followIdleText_;
};
