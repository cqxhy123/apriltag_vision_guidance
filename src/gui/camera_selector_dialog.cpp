#include "camera_selector_dialog.h"
#include "platform_utils.h"
#include "theme.h"

#include <QVBoxLayout>
#include <QHBoxLayout>
#include <QFormLayout>
#include <QDialogButtonBox>
#include <QPushButton>
#include <QFileInfo>
#include <QDir>

#include <opencv2/opencv.hpp>
#include <filesystem>
#include <fstream>
namespace fs = std::filesystem;

CameraSelectorDialog::CameraSelectorDialog(QWidget* parent)
    : QDialog(parent)
{
    setWindowTitle("选择摄像头");
    setMinimumSize(500, 400);

    auto* mainLayout = new QVBoxLayout(this);

    // Form
    auto* form = new QFormLayout;

    cameraCombo_ = new QComboBox(this);
    connect(cameraCombo_, QOverload<int>::of(&QComboBox::currentIndexChanged),
            this, &CameraSelectorDialog::onCameraChanged);
    form->addRow("摄像头:", cameraCombo_);

    calibCombo_ = new QComboBox(this);
    form->addRow("标定文件:", calibCombo_);

    calibInfoLabel_ = new QLabel(this);
    calibInfoLabel_->setObjectName("hintText");
    form->addRow("", calibInfoLabel_);

    mainLayout->addLayout(form);

    // Preview
    previewLabel_ = new QLabel(this);
    previewLabel_->setMinimumSize(320, 240);
    previewLabel_->setAlignment(Qt::AlignCenter);
    previewLabel_->setObjectName("previewPane");
    previewLabel_->setText("摄像头预览");
    mainLayout->addWidget(previewLabel_);

    // Buttons
    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, this);
    connect(buttons, &QDialogButtonBox::accepted, this, &CameraSelectorDialog::onAccept);
    connect(buttons, &QDialogButtonBox::rejected, this, &QDialog::reject);
    mainLayout->addWidget(buttons);

    // Preview timer
    previewTimer_ = new QTimer(this);
    previewTimer_->setInterval(100);
    connect(previewTimer_, &QTimer::timeout, this, &CameraSelectorDialog::updatePreview);

    populateCameras();
    populateCalibrations();

    if (cameraCombo_->count() > 0)
        cameraCombo_->setCurrentIndex(0);
}

CameraSelectorDialog::~CameraSelectorDialog()
{
    stopPreview();
}

void CameraSelectorDialog::populateCameras()
{
    cameraCombo_->clear();
    cameraIndices_.clear();

    for (int i = 0; i < 10; i++) {
        cv::VideoCapture cap(i);
        if (cap.isOpened()) {
            int w = (int)cap.get(cv::CAP_PROP_FRAME_WIDTH);
            int h = (int)cap.get(cv::CAP_PROP_FRAME_HEIGHT);
            cap.release();
            cameraIndices_.push_back(i);
            QString label = QString("摄像头 %1").arg(i);
            if (w > 0 && h > 0)
                label += QString(" (%1x%2)").arg(w).arg(h);
            cameraCombo_->addItem(label);
        }
    }

    if (cameraIndices_.empty()) {
        cameraCombo_->addItem("(未找到摄像头)");
    }
}

void CameraSelectorDialog::populateCalibrations()
{
    calibCombo_->clear();
    calibCombo_->addItem("(auto-select)", QString());

    // Read friendly-name map: filename → display name
    std::map<std::string, std::string> nameMap;
    std::string namesFile = resolvePath("config/calib_names.txt");
    std::ifstream nf(namesFile);
    if (nf.is_open()) {
        std::string line;
        while (std::getline(nf, line)) {
            // Strip comment
            auto pos = line.find('#');
            if (pos != std::string::npos) line = line.substr(0, pos);
            // Trim
            auto start = line.find_first_not_of(" \t\r");
            if (start == std::string::npos) continue;
            auto end = line.find_last_not_of(" \t\r");
            line = line.substr(start, end - start + 1);
            if (line.empty()) continue;

            auto eq = line.find('=');
            if (eq == std::string::npos) continue;
            std::string fname = line.substr(0, eq);
            std::string dname = line.substr(eq + 1);
            // Trim key & value
            auto trim = [](std::string& s) {
                auto a = s.find_first_not_of(" \t");
                if (a == std::string::npos) { s.clear(); return; }
                auto b = s.find_last_not_of(" \t");
                s = s.substr(a, b - a + 1);
            };
            trim(fname); trim(dname);
            if (!fname.empty() && !dname.empty())
                nameMap[fname] = dname;
        }
    }

    std::string calDir = resolvePath("calibration");
    if (!fs::exists(calDir)) return;

    for (const auto& e : fs::directory_iterator(calDir)) {
        if (!e.is_regular_file() || e.path().extension() != ".yml")
            continue;
        QString path = QString::fromStdString(e.path().string());
        std::string fname = e.path().filename().string();

        // Use friendly name if registered, otherwise raw filename
        QString display;
        auto it = nameMap.find(fname);
        if (it != nameMap.end()) {
            display = QString("%1 (%2)").arg(QString::fromStdString(it->second),
                                             QString::fromStdString(fname));
        } else {
            display = QString::fromStdString(fname);
        }
        calibCombo_->addItem(display, path);
    }
}

void CameraSelectorDialog::onCameraChanged(int index)
{
    stopPreview();

    if (index < 0 || index >= (int)cameraIndices_.size())
        return;

    activeCameraIndex_ = cameraIndices_[index];

    previewCap_ = new cv::VideoCapture(activeCameraIndex_);
    if (previewCap_->isOpened()) {
        previewTimer_->start();
        previewLabel_->setText("");
    } else {
        previewLabel_->setText("无法打开摄像头");
    }

    // Check for matching calibration
    QString calFile = QString::fromStdString(resolvePath("calibration")) + QString("/camera_%1.yml").arg(activeCameraIndex_);
    if (fs::exists(calFile.toStdString())) {
        calibInfoLabel_->setText(QString("找到默认标定: camera_%1.yml").arg(activeCameraIndex_));
    } else {
        calibInfoLabel_->setText("无默认标定文件 — 请从列表选择或先进行标定");
    }
}

void CameraSelectorDialog::updatePreview()
{
    if (!previewCap_ || !previewCap_->isOpened())
        return;

    cv::Mat frame;
    if (!previewCap_->read(frame) || frame.empty())
        return;

    cv::Mat small;
    cv::resize(frame, small, cv::Size(320, 240));

    QImage qimg(small.data, small.cols, small.rows, small.step, QImage::Format_BGR888);
    previewLabel_->setPixmap(QPixmap::fromImage(qimg.copy()));
}

void CameraSelectorDialog::onAccept()
{
    stopPreview();
    accept();
}

void CameraSelectorDialog::stopPreview()
{
    previewTimer_->stop();
    if (previewCap_) {
        previewCap_->release();
        delete previewCap_;
        previewCap_ = nullptr;
    }
}

int CameraSelectorDialog::selectedCameraIndex() const
{
    int idx = cameraCombo_->currentIndex();
    if (idx >= 0 && idx < (int)cameraIndices_.size())
        return cameraIndices_[idx];
    return 0;
}

QString CameraSelectorDialog::selectedCalibrationFile() const
{
    QString path = calibCombo_->currentData().toString();
    if (!path.isEmpty()) return path;

    // Auto-select: camera_{idx}.yml or first available
    int camIdx = selectedCameraIndex();
    QString autoPath = QString::fromStdString(resolvePath("calibration")) + QString("/camera_%1.yml").arg(camIdx);
    if (fs::exists(autoPath.toStdString()))
        return autoPath;

    // Return first available
    for (int i = 0; i < calibCombo_->count(); i++) {
        QString data = calibCombo_->itemData(i).toString();
        if (!data.isEmpty()) return data;
    }

    return QString();
}
