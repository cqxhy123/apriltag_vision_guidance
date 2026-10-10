#include "calibration_wizard_widget.h"
#include <QScopedValueRollback>
#include <QScopeGuard>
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
#include <QAbstractButton>
#include <QApplication>
#include <QShortcut>
#include <QSignalBlocker>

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

    hintLabel_ = new QLabel("选择标定目标设备，将棋盘格对准摄像头。网格变绿后点捕获，或点预览画面后按空格。\n"
                            "从不同角度和距离拍摄图像；开始采集后如需改参数，请点重新采集。\n"
                            "（本向导只做标定；登记新设备/改绑定请回上一步「新建设备」/「导入已有标定文件」）");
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
    previewLabel_->setFocusPolicy(Qt::StrongFocus); // 点击预览可把空格操作切回捕获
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

    // 空格用于捕获，但输入框、下拉框和按钮保留自己的原生空格行为。
    // 禁止自动重复，避免长按一次录入多张相同棋盘格图像。
    captureShortcut_ = new QShortcut(QKeySequence(Qt::Key_Space), this);
    captureShortcut_->setContext(Qt::WindowShortcut);
    captureShortcut_->setAutoRepeat(false);
    captureShortcut_->setEnabled(false);
    connect(captureShortcut_, &QShortcut::activated,
            this, &CalibrationWizardWidget::onCapture);
    connect(qApp, &QApplication::focusChanged, this,
            [this](QWidget*, QWidget*) { updateCaptureShortcutState(); });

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
    updateCaptureShortcutState();
    if (active) {
        populateDevices();                 // 登记表可能已变化：每次激活都重刷
        if (!camerasPopulated_) {
            populateCameras();
            camerasPopulated_ = true;
        }
        // 选定目标：外部指定 > 当前选择 > 上次使用
        std::string want = !targetKey_.isEmpty() ? targetKey_.toStdString()
            : (!initialDeviceKey_.isEmpty() ? initialDeviceKey_.toStdString()
                                            : device_store::lastUsed());
        int pick = -1;
        for (int i = 0; i < deviceCombo_->count(); i++) {
            if (deviceCombo_->itemData(i).toString().toStdString() == want) { pick = i; break; }
        }
        if (pick < 0 && deviceCombo_->count() > 0) pick = 0;
        if (deviceCombo_->count() > 0) {
            const QSignalBlocker blocker(deviceCombo_);
            deviceCombo_->setCurrentIndex(pick);
        }
        onDeviceChanged(pick);              // 相机下拉对齐到登记索引，只打开一次
        previewLabel_->setFocus();           // 向导初始状态下空格可直接捕获
    } else {
        stopPreview();
    }
}

// ─── Device (target) management ────────────────────────────────────────

void CalibrationWizardWidget::updateCaptureShortcutState()
{
    if (!captureShortcut_) return;
    bool onControl = false;
    for (QWidget* w = QApplication::focusWidget(); w; w = w->parentWidget()) {
        if (qobject_cast<QAbstractButton*>(w) || qobject_cast<QComboBox*>(w)
            || qobject_cast<QAbstractSpinBox*>(w) || qobject_cast<QLineEdit*>(w)) {
            onControl = true;
            break;
        }
        if (w == window()) break;
    }
    captureShortcut_->setEnabled(active_ && !onControl);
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
    activeCamera_ = cameraCombo_->currentData().toInt();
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
            const QSignalBlocker blocker(cameraCombo_);
            cameraCombo_->setCurrentIndex(i);
            return;
        }
    }
}

// ─── Camera Management ────────────────────────────────────────────────

void CalibrationWizardWidget::populateCameras()
{
    cameraCombo_->clear();
    // 已登记设备保存了相机索引。这里列出可选索引即可；逐个 VideoCapture
    // 打开 0..10 会在 GUI 线程阻塞数秒，尤其是无线图传采集卡。
    for (int i = 0; i <= 10; i++) {
        cameraCombo_->addItem(QString("摄像头索引 %1").arg(i), i);
    }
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
        previewLabel_->setText(QString("摄像头索引 %1 无法打开\n（未连接或正被其他程序占用）。\n检查索引或设备连接后点「重试摄像头」。").arg(activeCamera_));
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
    if ((int)cap_->get(cv::CAP_PROP_FRAME_WIDTH) != wantW
        || (int)cap_->get(cv::CAP_PROP_FRAME_HEIGHT) != wantH) {
        cap_->set(cv::CAP_PROP_FRAME_WIDTH, wantW);
        cap_->set(cv::CAP_PROP_FRAME_HEIGHT, wantH);
    }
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

void CalibrationWizardWidget::onCameraRetry()
{
    if (!active_) return;
    // 只重试选中的设备，不扫描全部索引。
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
    boardFound_ = false;
    lastCorners_.clear();
    if (captureBtn_) captureBtn_->setEnabled(false);
}

// ─── Preview Loop ─────────────────────────────────────────────────────

void CalibrationWizardWidget::updatePreview()
{
    if (!cap_ || !cap_->isOpened()) return;

    cv::Mat frame;
    if (!cap_->read(frame) || frame.empty()) {
        boardFound_ = false;
        lastCorners_.clear();
        captureBtn_->setEnabled(false);
        previewLabel_->setText("等待摄像头画面...");
        return;
    }
    ++previewFrameId_;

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
        lastCorners_.clear();
    }

    drawOverlay(frame, corners, found);
    captureBtn_->setEnabled(found && !calibrated_ && !targetKey_.isEmpty()
                            && imagePoints_.size() < static_cast<size_t>(countSpin_->value())
                            && previewFrameId_ != lastCapturedFrameId_);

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
    if (!active_ || !previewRunning_ || !boardFound_ || calibrated_
        || imagePoints_.size() >= static_cast<size_t>(countSpin_->value())
        || previewFrameId_ == lastCapturedFrameId_
        || lastCorners_.size() != static_cast<size_t>(colsSpin_->value() * rowsSpin_->value())) return;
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
    lastCapturedFrameId_ = previewFrameId_;
    captureBtn_->setEnabled(false); // 等下一帧到来，再允许捕获

    int n = (int)imagePoints_.size();
    if (n == 1) {
        // 一组标定图必须使用同一设备、相机与棋盘格参数；改参数先重新采集。
        deviceCombo_->setEnabled(false);
        cameraCombo_->setEnabled(false);
        colsSpin_->setEnabled(false);
        rowsSpin_->setEnabled(false);
        sizeSpin_->setEnabled(false);
        countSpin_->setEnabled(false);
        retryBtn_->setVisible(true);
    }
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
    if (computing_ || !savedPath_.isEmpty()) return;
    if (imagePoints_.size() < 5) {
        QMessageBox::warning(this, "图像不足",
            QString("至少需要5张图像，当前仅有%1张。请继续采集。").arg(imagePoints_.size()));
        return;
    }
    if (targetKey_.isEmpty()) {
        QMessageBox::warning(this, "未选择设备", "请先在顶部选择标定结果要存入的设备。");
        return;
    }

    QScopedValueRollback<bool> computing(computing_, true);
    computeBtn_->setEnabled(false);
    captureBtn_->setEnabled(false);
    const auto recoverOnFailure = qScopeGuard([this]() {
        if (savedPath_.isEmpty()) {
            calibrated_ = false;
            computeBtn_->setEnabled(imagePoints_.size() >= 5);
            resultLabel_->setVisible(false);
            statusLabel_->setText("本次标定未保存，可重新计算或重新采集。");
        }
    });
    cv::Size imageSize(sampleW_ > 0 ? sampleW_ : 640,
                       sampleH_ > 0 ? sampleH_ : 480);

    K_ = cv::Mat::eye(3, 3, CV_64F);
    D_ = cv::Mat::zeros(1, 5, CV_64F);
    std::vector<cv::Mat> rvecs, tvecs;

    try {
        rms_ = cv::calibrateCamera(objectPoints_, imagePoints_, imageSize,
            K_, D_, rvecs, tvecs,
            cv::CALIB_RATIONAL_MODEL,
            cv::TermCriteria(cv::TermCriteria::COUNT + cv::TermCriteria::EPS, 100, 1e-6));
    } catch (const cv::Exception&) {
        QMessageBox::warning(this, "标定计算失败",
            "当前样本无法完成标定。可以重新计算，或点击重新采集后从不同角度拍摄。");
        return;
    }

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
    if (!device_store::save(devs)) {
        QMessageBox::critical(this, "保存失败",
            "标定文件已写入，但无法更新设备登记表。请检查程序目录的写入权限后重试保存。");
        return;
    }
    device_store::rememberLastUsed(key);

    savedPath_ = calPath;
    statusLabel_->setText(QString("已保存到: %1").arg(calPath));
    // 标定完成后预览不再需要相机。提前释放，避免用户点击「使用此标定」时
    // 才同步关闭旧句柄，随后检测线程又马上打开同一台设备。
    stopPreview();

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
    if (computing_) return;
    // Reset capture state
    imagePoints_.clear();
    objectPoints_.clear();
    boardFound_ = false;
    lastCapturedFrameId_ = previewFrameId_;
    calibrated_ = false;
    lastCorners_.clear();
    rms_ = 0.0;
    savedPath_.clear();
    deviceCombo_->setEnabled(true);
    cameraCombo_->setEnabled(true);
    colsSpin_->setEnabled(true);
    rowsSpin_->setEnabled(true);
    sizeSpin_->setEnabled(true);
    countSpin_->setEnabled(true);

    progressBar_->setValue(0);
    progressBar_->setMaximum(countSpin_->value());
    statusLabel_->setText("等待采集...");
    resultLabel_->setVisible(false);
    retryBtn_->setVisible(false);
    captureBtn_->setEnabled(false);  // will re-enable on next detection
    computeBtn_->setEnabled(false);

    emit collectingReset();
    if (active_ && !previewRunning_) startPreview();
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
