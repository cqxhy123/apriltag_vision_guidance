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
    auto rx = makeView("RX", mono);
    txView_ = tx.second;
    rxView_ = rx.second;
    tx.first->setToolTip("发送给飞控的目标姿态角帧 MSG_GUIDANCE_TARGET（roll/pitch/yaw 指令, hex）。");
    rx.first->setToolTip("从飞控接收的原始字节（IMU 上行 I:ax,ay,az,gx,gy,gz，预留未消费）。");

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
    if (!rxText.isEmpty())
        appendTo(rxView_, QString::fromLatin1(rxText.toLatin1()), 200);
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
    followIdleText_ = enableSerial ? "跟随检测 · 未运行" : "串口未启用（设置菜单勾选「串口发送」）";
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
