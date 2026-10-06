#include "serial_panel.h"
#include "theme.h"

#include <QPushButton>
#include <QPlainTextEdit>
#include <QTextCursor>
#include <QHBoxLayout>
#include <QVBoxLayout>
#include <QGroupBox>
#include <QLabel>
#include <QStyle>

SerialPanel::SerialPanel(QWidget* parent)
    : QWidget(parent)
{
    setObjectName("serialPanel");
    setMinimumHeight(140);

    auto* root = new QVBoxLayout(this);
    root->setContentsMargins(10, 6, 10, 8);
    root->setSpacing(6);

    // ── Header row: 跟随检测 + 清空 ──────────────────────────────────
    auto* row = new QHBoxLayout;
    row->setSpacing(6);
    auto* title = new QLabel("跟随检测");
    title->setObjectName("serialTitle");
    row->addWidget(title);
    row->addStretch(1);
    clearBtn_ = new QPushButton("清空");
    connect(clearBtn_, &QPushButton::clicked, this, &SerialPanel::onClearClicked);
    row->addWidget(clearBtn_);
    root->addLayout(row);

    // ── Connection-state feedback line ────────────────────────────────
    stateLabel_ = new QLabel;
    stateLabel_->setObjectName("stateLabel");
    followIdleText_ = "跟随检测 · 未运行";
    root->addWidget(stateLabel_);

    // ── TX / RX views ────────────────────────────────────────────────
    auto makeView = [](const QString& titleText, QFont f) {
        auto* grp = new QGroupBox(titleText);
        auto* l = new QVBoxLayout(grp);
        l->setContentsMargins(6, 12, 6, 6);
        auto* view = new QPlainTextEdit;
        view->setReadOnly(true);
        view->setFont(f);
        view->setMaximumBlockCount(500);
        l->addWidget(view);
        return std::pair<QGroupBox*, QPlainTextEdit*>{grp, view};
    };

    QFont mono(token::fontMono());
    mono.setPixelSize(11);

    auto tx = makeView("TX (hex)", mono);
    auto rx = makeView("RX (hex / ASCII)", mono);
    txView_ = tx.second;
    rxView_ = rx.second;
    tx.first->setToolTip("发送给飞控的帧（制导默认 V3 29B；兼容 V2 21B / V1 13B；位姿量测 30B，hex）。"
                         "roll/pitch 是目标姿态角，V2/V3 yaw 是目标角速率；V1 yaw 固定为 0。");
    rx.first->setToolTip("从飞控接收的原始字节，以十六进制和可打印 ASCII 同时显示。协议里没有 PC 需要的上行消息，故只透传显示、不做解析"
                         "（若走 nRF24 单向链路，这里不会有任何内容）。");

    auto* logs = new QHBoxLayout;
    logs->setSpacing(8);
    logs->addWidget(tx.first, 2);
    logs->addWidget(rx.first, 3);
    root->addLayout(logs, 1);

    renderState();
}

SerialPanel::~SerialPanel() = default;

void SerialPanel::followTraffic(const QString& txHex, const QString& rxText)
{
    if (!isVisible()) return;                    // only the visible panel logs
    if (!txHex.isEmpty() && txHex != lastTx_) {
        appendTo(txView_, "[TX] " + txHex, 40);
        lastTx_ = txHex;
    }
    if (!rxText.isEmpty()) {
        const QByteArray bytes = rxText.toLatin1();
        QString ascii;
        ascii.reserve(bytes.size());
        for (const char ch : bytes) {
            const unsigned char byte = static_cast<unsigned char>(ch);
            ascii += byte >= 0x20 && byte <= 0x7e ? QChar(byte) : QChar('.');
        }
        appendTo(rxView_, QString("[RX] %1  |  %2")
            .arg(QString::fromLatin1(bytes.toHex(' ').toUpper()), ascii), 200);
    }
}

// ─── Detection-link feedback (跟随检测) ─────────────────────────────

void SerialPanel::setFollowLink(bool connected, bool retrying, int attempt,
                                const QString& reason, const QString& port)
{
    followConnected_ = connected;
    followRetrying_  = retrying;
    followAttempt_   = attempt;
    followReason_    = reason;
    followPort_      = port;
    followShowIdle_  = false;
    renderState();
}

void SerialPanel::setFollowIdle(bool enableSerial)
{
    followShowIdle_ = true;
    followIdleText_ = enableSerial ? "跟随检测 · 未运行" : "飞控下行未启用（参数页勾选「启用飞控下行」）";
    renderState();
}

void SerialPanel::clearLogs()
{
    txView_->clear();
    rxView_->clear();
    lastTx_.clear();
}

void SerialPanel::renderState()
{
    if (!stateLabel_) return;
    QString txt;
    QString tier;
    if (followShowIdle_) {
        txt = followIdleText_;
    } else if (followConnected_) {
        txt = QString("跟随检测 · %1 已连接").arg(followPort_);
        tier = "Ok";
    } else if (followRetrying_) {
        txt = followAttempt_ > 0
            ? QString("跟随检测 · %1，自动重试(%2)").arg(followReason_).arg(followAttempt_)
            : QString("跟随检测 · %1，自动重试中").arg(followReason_);
        tier = "Warn";
    } else if (!followReason_.isEmpty()) {
        txt = QString("跟随检测 · %1").arg(followReason_);
        tier = "Error";
    } else {
        txt = "跟随检测 · 未连接";
    }
    stateLabel_->setText(txt);
    const QString name = tier.isEmpty() ? QString("stateLabel") : QString("stateLabel") + tier;
    if (stateLabel_->objectName() != name) {
        stateLabel_->setObjectName(name);
        stateLabel_->style()->unpolish(stateLabel_);
        stateLabel_->style()->polish(stateLabel_);
    }
}

void SerialPanel::appendTo(QPlainTextEdit* view, const QString& text, int maxLines)
{
    view->appendPlainText(text);
    if (view->blockCount() > maxLines) {
        QTextCursor c = view->textCursor();
        c.movePosition(QTextCursor::Start);
        c.movePosition(QTextCursor::Down, QTextCursor::KeepAnchor,
                       view->blockCount() - maxLines);
        c.removeSelectedText();
        c.movePosition(QTextCursor::End);
        view->setTextCursor(c);
    }
}

void SerialPanel::onClearClicked()
{
    txView_->clear();
    rxView_->clear();
    lastTx_.clear();
}
