#include "video_selector_dialog.h"
#include "platform_utils.h"

#include <QVBoxLayout>
#include <QHBoxLayout>
#include <QFormLayout>
#include <QDialogButtonBox>
#include <QFileDialog>
#include <QStandardPaths>

#include <opencv2/videoio.hpp>
#include <filesystem>
namespace fs = std::filesystem;

VideoSelectorDialog::VideoSelectorDialog(QWidget* parent)
    : QDialog(parent)
{
    setWindowTitle("选择视频文件");
    setMinimumSize(520, 260);

    auto* mainLayout = new QVBoxLayout(this);
    mainLayout->setSpacing(12);
    mainLayout->setContentsMargins(16, 16, 16, 16);

    // ── Video path row ──────────────────────────────────────────────
    auto* pathRow = new QHBoxLayout;
    pathEdit_ = new QLineEdit;
    pathEdit_->setPlaceholderText("选择视频文件或输入路径...");
    pathEdit_->setMinimumHeight(28);
    connect(pathEdit_, &QLineEdit::textChanged, this, &VideoSelectorDialog::onPathChanged);
    pathRow->addWidget(pathEdit_, 1);

    browseBtn_ = new QPushButton("浏览...");
    browseBtn_->setObjectName("applyButton");
    browseBtn_->setMinimumWidth(72);
    connect(browseBtn_, &QPushButton::clicked, this, &VideoSelectorDialog::onBrowse);
    pathRow->addWidget(browseBtn_);

    mainLayout->addLayout(pathRow);

    // ── Video info ──────────────────────────────────────────────────
    infoLabel_ = new QLabel;
    infoLabel_->setObjectName("hintText");
    infoLabel_->setWordWrap(true);
    infoLabel_->setFixedHeight(48);
    mainLayout->addWidget(infoLabel_);

    // ── Calibration selector ────────────────────────────────────────
    auto* form = new QFormLayout;
    calibCombo_ = new QComboBox;
    form->addRow("标定文件:", calibCombo_);
    mainLayout->addLayout(form);

    mainLayout->addStretch();

    // ── Buttons ─────────────────────────────────────────────────────
    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, this);
    connect(buttons, &QDialogButtonBox::accepted, this, [this]() {
        selectedPath_ = pathEdit_->text();
        accept();
    });
    connect(buttons, &QDialogButtonBox::rejected, this, &QDialog::reject);
    mainLayout->addWidget(buttons);

    populateCalibrations();
}

void VideoSelectorDialog::onBrowse()
{
    QString path = QFileDialog::getOpenFileName(
        this,
        "选择视频文件",
        QStandardPaths::writableLocation(QStandardPaths::DesktopLocation),
        "视频文件 (*.mp4 *.avi *.mov *.mkv *.MP4 *.AVI *.MOV *.MKV);;所有文件 (*)");

    if (!path.isEmpty()) {
        pathEdit_->setText(path);
    }
}

void VideoSelectorDialog::onPathChanged()
{
    QString path = pathEdit_->text().trimmed();
    if (path.isEmpty()) {
        infoLabel_->setText("");
        return;
    }

    if (!fs::exists(path.toStdString())) {
        infoLabel_->setText("(路径不存在)");
        return;
    }

    cv::VideoCapture cap(path.toStdString());
    if (cap.isOpened()) {
        int w = (int)cap.get(cv::CAP_PROP_FRAME_WIDTH);
        int h = (int)cap.get(cv::CAP_PROP_FRAME_HEIGHT);
        double fps = cap.get(cv::CAP_PROP_FPS);
        int total = (int)cap.get(cv::CAP_PROP_FRAME_COUNT);
        double dur = total > 0 && fps > 0 ? total / fps : 0;
        cap.release();

        infoLabel_->setText(QString("%1x%2  |  %3 fps  |  %4 帧  |  %5 s")
            .arg(w).arg(h).arg(fps, 0, 'f', 1).arg(total).arg(dur, 0, 'f', 1));
    } else {
        infoLabel_->setText("(无法打开视频)");
    }
}

void VideoSelectorDialog::populateCalibrations()
{
    calibCombo_->clear();
    calibCombo_->addItem("(选择标定文件)", QString());

    std::string calDir = resolvePath("calibration");
    if (!fs::exists(calDir)) return;

    for (const auto& e : fs::directory_iterator(calDir)) {
        if (!e.is_regular_file() || e.path().extension() != ".yml")
            continue;
        QString path = QString::fromStdString(e.path().string());
        calibCombo_->addItem(QString::fromStdString(e.path().filename().string()), path);
    }
}

QString VideoSelectorDialog::selectedVideoPath() const
{
    return selectedPath_;
}

QString VideoSelectorDialog::selectedCalibrationFile() const
{
    return calibCombo_->currentData().toString();
}
