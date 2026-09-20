#include "calibration_wizard_widget.h"
#include "calibration.h"
#include "device_store.h"

#include <QVBoxLayout>
#include <QHBoxLayout>
#include <QFormLayout>
#include <QGroupBox>
#include <QMessageBox>
#include <QPixmap>
#include <QComboBox>
#include <QLineEdit>
#include <QAbstractSpinBox>
#include <QShortcut>

CalibrationWizardWidget::CalibrationWizardWidget(const QString& deviceKey, QWidget* parent)
    : QWidget(parent), initialDeviceKey_(deviceKey)
{
    auto* mainLayout = new QVBoxLayout(this);
    mainLayout->setSpacing(10);
    mainLayout->setContentsMargins(16, 16, 16, 16);

    // ── Header ──
    auto* header = new QLabel("摄像头标定");
    header->setObjectName("dialogHeader");
    mainLayout->addWidget(header);

    hintLabel_ = new QLabel("选择标定目标设备，将棋盘格对准摄像头。当网格变绿时点击捕获或按空格键。\n"
                            "从不同角度和距离拍摄图像，完整采集后即可开始标定。\n"
                            "（新建/登记设备请通过「摄像头」入口的「新建设备」完成）");
    hintLabel_->setObjectName("dialogHint");
    hintLabel_->setWordWrap(true);
    mainLayout->addWidget(hintLabel_);

    // ── Target device ──
    auto* devRow = new QHBoxLayout;
    auto* devLbl = new QLabel("标定结果存入设备:");
    devLbl->setObjectName("dialogHint");
    deviceCombo_ = new QComboBox;
    deviceCombo_->setMinimumWidth(260);
    connect(deviceCombo_, QOverload<int>::of(&QComboBox::currentIndexChanged),
            this, &CalibrationWizardWidget::onDeviceChanged);
    devRow->addWidget(devLbl);
    devRow->addWidget(deviceCombo_, 1);
    mainLayout->addLayout(devRow);

    // ── Content row: preview + settings ──
    auto* contentRow = new QHBoxLayout;

    // Preview
    previewLabel_ = new QLabel(this);
    previewLabel_->setMinimumSize(400, 300);
    previewLabel_->setAlignment(Qt::AlignCenter);
    previewLabel_->setObjectName("previewPane");
    previewLabel_->setText("启动摄像头中...");
    contentRow->addWidget(previewLabel_, 1);

    // Settings panel
    auto* settingsPanel = new QWidget;
    auto* settingsLayout = new QVBoxLayout(settingsPanel);
    settingsLayout->setSpacing(12);

    // Camera
    auto* camGrp = new QGroupBox("摄像头");
    auto* camForm = new QFormLayout(camGrp);
    cameraCombo_ = new QComboBox;
    connect(cameraCombo_, QOverload<int>::of(&QComboBox::currentIndexChanged),
            this, &CalibrationWizardWidget::onCameraChanged);
    camForm->addRow("选择:", cameraCombo_);
    settingsLayout->addWidget(camGrp);

    // Board params
    auto* boardGrp = new QGroupBox("棋盘格参数");
    auto* boardForm = new QFormLayout(boardGrp);
    colsSpin_ = new QSpinBox;  colsSpin_->setRange(3, 20); colsSpin_->setValue(9);
    rowsSpin_ = new QSpinBox;  rowsSpin_->setRange(3, 20); rowsSpin_->setValue(6);
    sizeSpin_ = new QDoubleSpinBox; sizeSpin_->setRange(0.005, 0.5);
    sizeSpin_->setDecimals(4); sizeSpin_->setSingleStep(0.001); sizeSpin_->setValue(0.029);
    countSpin_ = new QSpinBox; countSpin_->setRange(5, 100); countSpin_->setValue(15);
    boardForm->addRow("内角列数:", colsSpin_);
    boardForm->addRow("内角行数:", rowsSpin_);
    boardForm->addRow("方格尺寸(m):", sizeSpin_);
    boardForm->addRow("采集数量:", countSpin_);
    settingsLayout->addWidget(boardGrp);

    // Progress
    progressBar_ = new QProgressBar;
    progressBar_->setRange(0, countSpin_->value());
    progressBar_->setValue(0);
    progressBar_->setFormat("已采集 %v / %m");
    settingsLayout->addWidget(progressBar_);

    statusLabel_ = new QLabel("等待采集...");
    statusLabel_->setObjectName("dialogStatus");
    statusLabel_->setWordWrap(true);
    settingsLayout->addWidget(statusLabel_);

    // Buttons
    captureBtn_ = new QPushButton("捕获 (空格键)");
    captureBtn_->setObjectName("applyButton");
    captureBtn_->setEnabled(false);
    connect(captureBtn_, &QPushButton::clicked, this, &CalibrationWizardWidget::onCapture);

    computeBtn_ = new QPushButton("开始标定计算");
    computeBtn_->setEnabled(false);
    connect(computeBtn_, &QPushButton::clicked, this, &CalibrationWizardWidget::onCompute);

    retryBtn_ = new QPushButton("重新采集");
    retryBtn_->setVisible(false);
    connect(retryBtn_, &QPushButton::clicked, this, &CalibrationWizardWidget::onRetry);

    // 空格 = 捕获。页面级快捷键（仅本页 active 时启用）：此前空格只在「捕获
    // 按钮恰好持有焦点」时管用（QPushButton 自己吃空格），一旦在参数框里编辑过、
    // 焦点留在框内，空格就被文本框吃掉，看上去像"只作用于那个框"。
    captureShortcut_ = new QShortcut(QKeySequence(Qt::Key_Space), this);
    captureShortcut_->setContext(Qt::WindowShortcut);
    captureShortcut_->setEnabled(false);
    connect(captureShortcut_, &QShortcut::activated,
            this, &CalibrationWizardWidget::onCapture);

    // 参数框编辑结束即交出焦点：框内嵌的 QLineEdit 会把可打印键（含空格）当
    // 文本吃掉 —— QLineEdit 对可打印键以 ShortcutOverride 拦下快捷键，所以
    // 只加 QShortcut 不够，必须同时把焦点从框里收回，空格才轮得到快捷键。
    QAbstractSpinBox* spinBoxes[] = {colsSpin_, rowsSpin_, sizeSpin_, countSpin_};
    for (QAbstractSpinBox* sp : spinBoxes)
        connect(sp, &QAbstractSpinBox::editingFinished,
                this, &CalibrationWizardWidget::releaseEditorFocus);

    cameraRetryBtn_ = new QPushButton("重试摄像头");
    cameraRetryBtn_->setVisible(false);
    connect(cameraRetryBtn_, &QPushButton::clicked,
            this, &CalibrationWizardWidget::onCameraRetry);

    settingsLayout->addWidget(cameraRetryBtn_);
    settingsLayout->addWidget(captureBtn_);
    settingsLayout->addWidget(computeBtn_);
    settingsLayout->addWidget(retryBtn_);

    resultLabel_ = new QLabel;
    resultLabel_->setWordWrap(true);
    resultLabel_->setObjectName("resultLabel");
    resultLabel_->setVisible(false);
    settingsLayout->addWidget(resultLabel_);

    settingsLayout->addStretch();
    contentRow->addWidget(settingsPanel, 0);

    mainLayout->addLayout(contentRow, 1);
}

CalibrationWizardWidget::~CalibrationWizardWidget()
{
    stopPreview();
}

// ─── Lifecycle ───────────────────────────────────────────────────────────

void CalibrationWizardWidget::setActive(bool active)
{
    if (active == active_) return;
    active_ = active;
    if (captureShortcut_) captureShortcut_->setEnabled(active);
    if (active) {
        populateDevices();                 // 登记表可能已变化：每次激活都重刷
        // 选定目标：外部指定 > 当前选择 > 上次使用
        std::string want = !targetKey_.isEmpty() ? targetKey_.toStdString()
            : (!initialDeviceKey_.isEmpty() ? initialDeviceKey_.toStdString()
                                            : device_store::lastUsed());
        int pick = -1;
        for (int i = 0; i < deviceCombo_->count(); i++) {
            if (deviceCombo_->itemData(i).toString().toStdString() == want) { pick = i; break; }
        }
        if (pick < 0 && deviceCombo_->count() > 0) pick = 0;
        if (deviceCombo_->count() > 0 && deviceCombo_->currentIndex() != pick)
            deviceCombo_->setCurrentIndex(pick);    // 触发 onDeviceChanged
        else
            onDeviceChanged(deviceCombo_->currentIndex());

        if (!camerasPopulated_) {
            populateCameras();
            camerasPopulated_ = true;
        }
        applyDeviceCamera();               // 相机下拉对齐到设备登记的索引
        if (!previewRunning_) startPreview();
    } else {
        stopPreview();
    }
}

// ─── Device (target) management ────────────────────────────────────────

// 参数框交出焦点。editingFinished 的两种来路都走这里：回车提交（此时焦点还在框里，
// 需要主动收）与点到别处（焦点已走，hasFocus 为假，不动手）。收回焦点后窗口不再
// 有焦点控件，空格不再被 QLineEdit 当作文本拦下，页面级快捷键才生效。
void CalibrationWizardWidget::releaseEditorFocus()
{
    // 内嵌 QLineEdit 只能经 findChild 取（QAbstractSpinBox::lineEdit() 是 protected，
    // QSpinBox/QDoubleSpinBox 并未把它公开）。
    QWidget* spinBoxes[] = {colsSpin_, rowsSpin_, sizeSpin_, countSpin_};
    for (QWidget* w : spinBoxes) {
        QLineEdit* le = w->findChild<QLineEdit*>();
        if (le && le->hasFocus()) {
            le->clearFocus();
            return;
        }
    }
}

void CalibrationWizardWidget::populateDevices()
{
    deviceCombo_->blockSignals(true);
    deviceCombo_->clear();

    auto devs = device_store::load();
    if (devs.empty()) {
        deviceCombo_->addItem("(无登记设备 — 请先经「摄像头」入口新建设备)", QVariant());
    }
    for (const auto& d : devs) {
        QString disp = QString::fromStdString(d.key);
        if (!d.note.empty())
            disp = QString::fromStdString(d.note) + " (" + disp + ")";
        QString res = (d.width > 0 && d.height > 0)
            ? QString("%1×%2").arg(d.width).arg(d.height) : "原生";
        QString cam = d.camera >= 0 ? QString("索引%1").arg(d.camera) : "未绑定";
        deviceCombo_->addItem(disp + "  ·  " + cam + "  ·  " + res, QString::fromStdString(d.key));
    }
    deviceCombo_->blockSignals(false);
}

void CalibrationWizardWidget::onDeviceChanged(int index)
{
    if (index < 0 || index >= deviceCombo_->count()) {
        targetKey_.clear();
        return;
    }
    targetKey_ = deviceCombo_->itemData(index).toString();
    if (!active_) return;
    if (previewRunning_) stopPreview();
    applyDeviceCamera();
    startPreview();
}

void CalibrationWizardWidget::applyDeviceCamera()
{
    if (targetKey_.isEmpty()) return;
    const auto devs = device_store::load();
    const CalibDevice* d = find_device(devs, targetKey_.toStdString());
    if (!d || d->camera < 0) return;
    if (cameraCombo_)
        selectInitialCamera(d->camera);
}

void CalibrationWizardWidget::selectInitialCamera(int index)
{
    if (!cameraCombo_ || cameraCombo_->count() == 0) return;
    for (int i = 0; i < cameraCombo_->count(); i++) {
        if (cameraCombo_->itemData(i).toInt() == index) {
            cameraCombo_->setCurrentIndex(i);
            return;
        }
    }
}

// ─── Camera Management ────────────────────────────────────────────────

void CalibrationWizardWidget::populateCameras()
{
    cameraCombo_->clear();
    for (int i = 0; i <= 10; i++) {
        cv::VideoCapture cap(i);
        if (cap.isOpened()) {
            int w = (int)cap.get(cv::CAP_PROP_FRAME_WIDTH);
            int h = (int)cap.get(cv::CAP_PROP_FRAME_HEIGHT);
            cap.release();
            QString label = QString("摄像头 %1").arg(i);
            if (w > 0 && h > 0)
                label += QString(" (%1x%2)").arg(w).arg(h);
            cameraCombo_->addItem(label, i);
        }
    }
    if (cameraCombo_->count() == 0)
        cameraCombo_->addItem("(未找到摄像头)", -1);
}

void CalibrationWizardWidget::onCameraChanged(int /*index*/)
{
    if (!active_) return;
    int camIdx = cameraCombo_->currentData().toInt();
    if (camIdx < 0) return;
    activeCamera_ = camIdx;
    stopPreview();
    startPreview();
}

void CalibrationWizardWidget::startPreview()
{
    if (previewRunning_ || !active_) return;

    cap_ = new cv::VideoCapture(activeCamera_);
    if (!cap_->isOpened()) {
        delete cap_; cap_ = nullptr;
        // 区分「探测到但打不开（被占用）」与「根本没探测到」两种原因
        bool listed = false;
        for (int i = 0; i < cameraCombo_->count(); i++) {
            if (cameraCombo_->itemData(i).toInt() == activeCamera_) { listed = true; break; }
        }
        const bool anyCamera = cameraCombo_->count() > 0
            && cameraCombo_->itemData(0).toInt() >= 0;
        if (!anyCamera) {
            previewLabel_->setText("未检测到可用摄像头。\n请连接摄像头后点「重试摄像头」。");
        } else if (!listed) {
            previewLabel_->setText(QString("摄像头 %1 探测不到\n（未连接或正被其他程序占用）。\n点「重试摄像头」重新探测。").arg(activeCamera_));
        } else {
            previewLabel_->setText(QString("摄像头 %1 无法打开\n（可能正被其他程序占用）。\n关闭占用方后点「重试摄像头」。").arg(activeCamera_));
        }
        cameraRetryBtn_->setVisible(true);
        return;
    }

    // 采样分辨率 = 目标设备登记的分辨率（内参贴它）；未登记/原生用 640×480 兜底
    int wantW = 640, wantH = 480;
    if (!targetKey_.isEmpty()) {
        const auto devs = device_store::load();
        const CalibDevice* d = find_device(devs, targetKey_.toStdString());
        if (d && d->width > 0 && d->height > 0) { wantW = d->width; wantH = d->height; }
    }
    cap_->set(cv::CAP_PROP_FRAME_WIDTH, wantW);
    cap_->set(cv::CAP_PROP_FRAME_HEIGHT, wantH);
    // 记录相机实际给出的采样尺寸（可能与请求不同）
    sampleW_ = (int)cap_->get(cv::CAP_PROP_FRAME_WIDTH);
    sampleH_ = (int)cap_->get(cv::CAP_PROP_FRAME_HEIGHT);
    if (sampleW_ <= 0 || sampleH_ <= 0) { sampleW_ = wantW; sampleH_ = wantH; }

    cameraRetryBtn_->setVisible(false);
    previewLabel_->clear();   // 成功打开，等第一帧刷新画面
    previewLabel_->setText("启动摄像头中...");

    previewTimer_ = new QTimer(this);
    connect(previewTimer_, &QTimer::timeout, this, &CalibrationWizardWidget::updatePreview);
    previewTimer_->start(33); // ~30 fps
    previewRunning_ = true;
}

void CalibrationWizardWidget::setOccupiedByDetection(bool occupied)
{
    if (!occupied) return;
    if (previewRunning_) return;
    cameraRetryBtn_->setVisible(false);
    previewLabel_->setText("检测正在占用摄像头 — 标定预览已暂停。\n停止检测后本页会自动恢复画面。");
}

void CalibrationWizardWidget::onCameraRetry()
{
    if (!active_) return;
    // 摄像头可能已被释放或新插入：先重新探测列表，再尝试打开当前选择
    populateCameras();
    selectInitialCamera(activeCamera_);
    startPreview();
}

void CalibrationWizardWidget::stopPreview()
{
    if (previewTimer_) {
        previewTimer_->stop();
        delete previewTimer_;
        previewTimer_ = nullptr;
    }
    if (cap_) {
        cap_->release();
        delete cap_;
        cap_ = nullptr;
    }
    previewRunning_ = false;
}

// ─── Preview Loop ─────────────────────────────────────────────────────

void CalibrationWizardWidget::updatePreview()
{
    if (!cap_ || !cap_->isOpened()) return;

    cv::Mat frame;
    if (!cap_->read(frame) || frame.empty()) return;

    // Chessboard detection
    boardSize_ = cv::Size(colsSpin_->value(), rowsSpin_->value());
    std::vector<cv::Point2f> corners;
    bool found = cv::findChessboardCorners(frame, boardSize_, corners,
        cv::CALIB_CB_ADAPTIVE_THRESH | cv::CALIB_CB_NORMALIZE_IMAGE);

    if (found && !corners.empty()) {
        cv::Mat gray;
        cv::cvtColor(frame, gray, cv::COLOR_BGR2GRAY);
        cv::cornerSubPix(gray, corners, cv::Size(11, 11), cv::Size(-1, -1),
            cv::TermCriteria(cv::TermCriteria::EPS + cv::TermCriteria::COUNT, 30, 0.1));
        lastCorners_ = corners;
        boardFound_ = true;
    } else {
        boardFound_ = false;
    }

    drawOverlay(frame, corners, found);
    captureBtn_->setEnabled(found && !calibrated_ && !targetKey_.isEmpty());

    QImage qimg = matToQImage(frame);
    previewLabel_->setPixmap(QPixmap::fromImage(qimg).scaled(
        previewLabel_->size(), Qt::KeepAspectRatio, Qt::SmoothTransformation));
}

void CalibrationWizardWidget::drawOverlay(cv::Mat& frame,
    const std::vector<cv::Point2f>& corners, bool found)
{
    if (found && !corners.empty()) {
        cv::drawChessboardCorners(frame, boardSize_, corners, true);
        // Green "ready" indicator
        cv::circle(frame, cv::Point(20, 20), 8, cv::Scalar(0, 200, 0), -1);
        cv::putText(frame, "棋盘格已检测 - 点击捕获",
            cv::Point(36, 26), cv::FONT_HERSHEY_SIMPLEX, 0.55, cv::Scalar(0, 200, 0), 1);
    } else {
        cv::circle(frame, cv::Point(20, 20), 8, cv::Scalar(0, 0, 200), -1);
        cv::putText(frame, "未检测到棋盘格",
            cv::Point(36, 26), cv::FONT_HERSHEY_SIMPLEX, 0.55, cv::Scalar(0, 0, 200), 1);
    }
}

// ─── Capture ──────────────────────────────────────────────────────────

void CalibrationWizardWidget::onCapture()
{
    if (!boardFound_ || calibrated_) return;
    if (targetKey_.isEmpty()) {
        statusLabel_->setText("请先在顶部选择标定目标设备。");
        return;
    }

    boardSize_ = cv::Size(colsSpin_->value(), rowsSpin_->value());
    squareSize_ = (float)sizeSpin_->value();
    targetCount_ = countSpin_->value();
    progressBar_->setMaximum(targetCount_);

    // Build object points for this board
    std::vector<cv::Point3f> obj;
    for (int y = 0; y < boardSize_.height; y++)
        for (int x = 0; x < boardSize_.width; x++)
            obj.emplace_back(x * squareSize_, y * squareSize_, 0.f);

    imagePoints_.push_back(lastCorners_);
    objectPoints_.push_back(obj);

    int n = (int)imagePoints_.size();
    progressBar_->setValue(n);
    statusLabel_->setText(QString("已采集 %1 / %2 张。请从不同角度继续拍摄。")
        .arg(n).arg(targetCount_));

    // Play a brief visual flash on the preview — objectName swap keeps the
    // colours inside the QSS token system (see applyStatusTier pattern)
    previewLabel_->setObjectName("previewPaneFlash");
    previewLabel_->style()->unpolish(previewLabel_);
    previewLabel_->style()->polish(previewLabel_);
    QTimer::singleShot(200, this, [this]() {
        previewLabel_->setObjectName("previewPane");
        previewLabel_->style()->unpolish(previewLabel_);
        previewLabel_->style()->polish(previewLabel_);
    });

    if (n >= targetCount_) {
        captureBtn_->setEnabled(false);
        computeBtn_->setEnabled(true);
        computeBtn_->setObjectName("applyButton");
        computeBtn_->style()->unpolish(computeBtn_);  // re-trigger QSS
        computeBtn_->style()->polish(computeBtn_);
        statusLabel_->setText(QString("已采集 %1 张图像，可以开始标定计算。").arg(n));
    }
}

// ─── Compute Calibration ──────────────────────────────────────────────

void CalibrationWizardWidget::onCompute()
{
    if (imagePoints_.size() < 5) {
        QMessageBox::warning(this, "图像不足",
            QString("至少需要5张图像，当前仅有%1张。请继续采集。").arg(imagePoints_.size()));
        return;
    }
    if (targetKey_.isEmpty()) {
        QMessageBox::warning(this, "未选择设备", "请先在顶部选择标定结果要存入的设备。");
        return;
    }

    cv::Size imageSize(sampleW_ > 0 ? sampleW_ : 640,
                       sampleH_ > 0 ? sampleH_ : 480);

    K_ = cv::Mat::eye(3, 3, CV_64F);
    D_ = cv::Mat::zeros(1, 5, CV_64F);
    std::vector<cv::Mat> rvecs, tvecs;

    rms_ = cv::calibrateCamera(objectPoints_, imagePoints_, imageSize,
        K_, D_, rvecs, tvecs,
        cv::CALIB_RATIONAL_MODEL,
        cv::TermCriteria(cv::TermCriteria::COUNT + cv::TermCriteria::EPS, 100, 1e-6));

    calibrated_ = true;
    captureBtn_->setEnabled(false);
    computeBtn_->setEnabled(false);

    const char* tier = (rms_ > 0.5) ? "resultLabelWarn" : "resultLabelOk";
    resultLabel_->setObjectName(tier);
    resultLabel_->style()->unpolish(resultLabel_);
    resultLabel_->style()->polish(resultLabel_);
    if (rms_ > 0.5) {
        resultLabel_->setText(QString("标定完成，但误差较大(RMS: %1 px)。\n"
            "请尝试从更多角度拍摄。").arg(rms_, 0, 'f', 3));
    } else {
        resultLabel_->setText(QString("标定成功！RMS: %1 px\n"
            "焦距: fx=%2, fy=%3\n"
            "光心: cx=%4, cy=%5\n"
            "分辨率: %6×%7")
            .arg(rms_, 0, 'f', 4)
            .arg(K_.at<double>(0,0), 0, 'f', 1)
            .arg(K_.at<double>(1,1), 0, 'f', 1)
            .arg(K_.at<double>(0,2), 0, 'f', 1)
            .arg(K_.at<double>(1,2), 0, 'f', 1)
            .arg(imageSize.width).arg(imageSize.height));
    }
    resultLabel_->setVisible(true);

    // 存到设备标定文件并回写登记表（相机索引 + 实际采样分辨率）
    std::string key = targetKey_.toStdString();
    QString calPath = QString::fromStdString(
        device_calibration_path(device_store::calDir(), key));
    if (!save_calibration(calPath.toStdString(), K_, D_, rms_,
            boardSize_.width, boardSize_.height, squareSize_,
            (int)imagePoints_.size(), imageSize.width, imageSize.height)) {
        QMessageBox::critical(this, "保存失败",
            QString("无法写入标定文件:\n%1").arg(calPath));
        return;
    }

    auto devs = device_store::load();
    bool updated = false;
    for (auto& d : devs) {
        if (d.key == key) {
            d.camera = activeCamera_;
            d.width = imageSize.width;
            d.height = imageSize.height;
            updated = true;
            break;
        }
    }
    if (!updated) {   // 极端：登记表被外部删掉后仍标定 → 补回
        CalibDevice nd;
        nd.key = key;
        nd.camera = activeCamera_;
        nd.width = imageSize.width;
        nd.height = imageSize.height;
        devs.push_back(nd);
    }
    device_store::save(devs);
    device_store::rememberLastUsed(key);

    savedPath_ = calPath;
    statusLabel_->setText(QString("已保存到: %1").arg(calPath));

    // Show retry button; the host (dialog wrapper) reacts to calibrationSaved.
    retryBtn_->setVisible(true);
    emit calibrationSaved(savedPath_);
}

void CalibrationWizardWidget::resetCollection()
{
    onRetry();
}

void CalibrationWizardWidget::onRetry()
{
    // Reset capture state
    imagePoints_.clear();
    objectPoints_.clear();
    calibrated_ = false;
    lastCorners_.clear();
    rms_ = 0.0;
    savedPath_.clear();

    progressBar_->setValue(0);
    progressBar_->setMaximum(countSpin_->value());
    statusLabel_->setText("等待采集...");
    resultLabel_->setVisible(false);
    retryBtn_->setVisible(false);
    captureBtn_->setEnabled(false);  // will re-enable on next detection
    computeBtn_->setEnabled(false);

    emit collectingReset();
}

// ─── QImage Conversion ────────────────────────────────────────────────

QImage CalibrationWizardWidget::matToQImage(const cv::Mat& mat)
{
    if (mat.type() == CV_8UC3) {
        cv::Mat rgb;
        cv::cvtColor(mat, rgb, cv::COLOR_BGR2RGB);
        return QImage(rgb.data, rgb.cols, rgb.rows, rgb.step,
                      QImage::Format_RGB888).copy();
    }
    return QImage();
}
