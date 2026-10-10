#include "detection_worker.h"
#include "tooltip_text.h"
#include <QScopeGuard>

#include <QImage>
#include <QCoreApplication>
#include <QDateTime>
#include <QSettings>
#include <QLockFile>
#include <QStandardPaths>
#include <QDir>
#include <algorithm>

#include <iostream>
#include <cstdio>
#include <cmath>
#include <filesystem>
#include <fstream>

#include "calibration.h"
#include "coordinate.h"
#include "guidance_session.h"

namespace fs = std::filesystem;

using namespace cv;

// ─── Helper: 显示帧（与检测帧解耦：限流 + 预缩放）─────────────────────

// 显示侧最高约 40fps，且 frameInFlight_ 保证 GUI 忙时只保留一帧。
// 30fps 图传的帧间隔约 33ms：旧值 40ms 会固定跳过每隔一帧，检测 30fps
// 而预览仅约 15fps。25ms 留出采集时钟抖动余量，同时限制高帧率设备的显示负载。
static constexpr int kDisplayMinIntervalMs = 25;

// 预缩放上限。GUI 侧 QImage::scaled 的代价随**源**尺寸走：1080p 缩到 320 宽每帧要
// 十几毫秒，先在 worker 侧缩到 ≤640 宽（INTER_AREA，缩小时质量最好），GUI 端就只剩
// 一两毫秒。只影响显示副本 —— 检测/融合/制导/CSV 仍吃全分辨率帧。
static constexpr int kDisplayMaxWidth = 640;

static void appendCameraStartupLog(const std::string& path, int camera,
                                   const CaptureThread& capture, bool firstFrame,
                                   double stopMs = -1.0, double beforeOpenMs = -1.0)
{
    if (path.empty()) return;
    std::error_code ec;
    fs::create_directories(fs::path(path).parent_path(), ec);
    if (ec) return;
    std::ofstream log(path, std::ios::app);
    if (!log) return;
    log << QDateTime::currentDateTime().toString(Qt::ISODateWithMs).toStdString()
        << " camera=" << camera << " backend=" << capture.backend();
    if (firstFrame) {
        log << " first_frame_ms=" << capture.first_frame_ms();
    } else {
        log << " opened=" << capture.is_opened()
            << " stop_ms=" << stopMs
            << " before_open_ms=" << beforeOpenMs
            << " open_ms=" << capture.open_ms()
            << " resolution_ms=" << capture.resolution_ms()
            << " controls_ms=" << capture.controls_ms()
            << " actual=" << capture.get_width() << 'x' << capture.get_height();
    }
    log << '\n';
}

static cv::Mat downscaleForDisplay(const cv::Mat& src)
{
    if (src.cols <= kDisplayMaxWidth) return src;   // 已是小图：cv::Mat 计数直接引用
    cv::Mat small;
    const double s = (double)kDisplayMaxWidth / (double)src.cols;
    cv::resize(src, small, cv::Size(), s, s, cv::INTER_AREA);
    return small;
}

static std::string fpsText(double v)
{
    char buf[32];
    std::snprintf(buf, sizeof(buf), "%.1f", v);
    return buf;
}

// ─── Helper: serial failure reason (SerialLink codes → 中文) ─────────
static std::string serialReasonZh(const std::string& code)
{
    if (code == "no_com")        return "未找到可用串口";
    if (code == "all_ports_unavailable") return "所有端口均无法打开（请明确选口）";
    if (code == "not_found")     return "端口不存在";
    if (code == "access_denied") return "端口被拒绝访问";
    if (code == "in_use")        return "端口被占用";
    if (code == "config_failed") return "串口参数配置失败";
    if (code == "open_failed")   return "串口打开失败";
    if (code == "device_lost")   return "设备已断开（USB 拔出？）";
    if (code == "write_failed")  return "串口写入失败";
    return "";
}

// ─── Helper: ROI computation ────────────────────────────────

static cv::Rect compute_roi(const FusedPose& fused,
                             const std::map<int, TagConfig>& cfgs,
                             const cv::Mat& K,
                             int img_w, int img_h, double margin)
{
    if (!fused.valid) return cv::Rect(0, 0, img_w, img_h);

    std::vector<cv::Point2f> projected;
    for (const auto& kv : cfgs) {
        const TagConfig& cfg = kv.second;
        cv::Mat p_pltf = (cv::Mat_<double>(4, 1) << cfg.x, cfg.y, cfg.z, 1.0);
        cv::Mat p_cam = fused.T_pltf_in_cam * p_pltf;
        double z = p_cam.at<double>(2);
        if (z <= 0.01) continue;
        double u = (K.at<double>(0,0) * p_cam.at<double>(0) +
                    K.at<double>(0,2) * z) / z;
        double v = (K.at<double>(1,1) * p_cam.at<double>(1) +
                    K.at<double>(1,2) * z) / z;
        if (u >= -50 && u < img_w + 50 && v >= -50 && v < img_h + 50)
            projected.push_back(cv::Point2f((float)u, (float)v));
    }

    if (projected.size() < 2) return cv::Rect(0, 0, img_w, img_h);

    cv::Rect bbox = cv::boundingRect(projected);
    int pad_x = std::max(50, (int)(bbox.width  * margin));
    int pad_y = std::max(50, (int)(bbox.height * margin));
    bbox.x      -= pad_x;
    bbox.y      -= pad_y;
    bbox.width  += 2 * pad_x;
    bbox.height += 2 * pad_y;

    bbox.x = std::max(0, bbox.x);
    bbox.y = std::max(0, bbox.y);
    bbox.width  = std::min(img_w - bbox.x, bbox.width);
    bbox.height = std::min(img_h - bbox.y, bbox.height);

    if (bbox.width < 120 || bbox.height < 120)
        return cv::Rect(0, 0, img_w, img_h);
    if (bbox.area() > img_w * img_h * 0.85)
        return cv::Rect(0, 0, img_w, img_h);

    return bbox;
}

// ─── Constructor / Destructor ──────────────────────────────────────

DetectionWorker::DetectionWorker(QObject* parent)
    : QObject(parent)
{
}

DetectionWorker::~DetectionWorker()
{
    cleanup();
}

// ─── Start / Stop ──────────────────────────────────────────────────

void DetectionWorker::start(const DetectionConfig& config)
{
    const auto startupBegin = std::chrono::steady_clock::now();
    // 重复开始不重开摄像头、串口或日志；启动失败始终给出停止确认。
    if (running_) return;
    stoppedNotified_ = false;
    cleanup();
    const auto startupGuard = qScopeGuard([this]() {
        if (!running_) stop();
    });
    const double stopMs = std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - startupBegin).count();

    // Load calibration
    if (config.calibrationFile.empty()) {
        emit errorOccurred("未选择标定文件。\n\n"
                           "请先进行摄像头标定。\n"
                           "点击「摄像头」按钮后，系统会自动引导标定流程。");
        return;
    }
    // 标定文件记录的分辨率（内参就是在这个分辨率下标定的）—— K 缩放的**基准**。
    // 登记表 devices.txt 里的 width/height 只是可手编、导入时还可改的副本，仅在
    // 旧格式 yml 没记录分辨率时兜底。基准取错 = scale_camera_matrix 按错误比例
    // 缩放 K，位姿静默全错。
    int calW = 0, calH = 0;
    if (!load_calibration(config.calibrationFile, K_, D_, &calW, &calH)) {
        emit errorOccurred(QString("Cannot load calibration: %1")
            .arg(QString::fromStdString(config.calibrationFile)));
        return;
    }

    if (K_.type() != CV_64F) K_.convertTo(K_, CV_64F);

    tagConfigs_ = config.tagConfigs;
    filterConfig_ = config.filterConfig;
    isVideoMode_ = (config.mode == DetectionConfig::Video);
    cameraStartupLogPath_ = (fs::path(config.csvOutputPath).parent_path()
        / "camera_startup.log").string();
    cameraFirstFrameLogged_ = false;

    // Init AprilTag detector
    tf_ = tag36h11_create();
    if (!tf_) { emit errorOccurred("Failed to create tag family"); return; }
    td_ = apriltag_detector_create();
    if (!td_) { emit errorOccurred("Failed to create detector"); return; }
    apriltag_detector_add_family(td_, tf_);
    td_->quad_decimate = (float)config.quadDecimate;
    td_->nthreads = config.nThreads;
    td_->refine_edges = config.refineEdges;

    // Find max tag size
    maxTagSize_ = 0.01;  // overwritten by actual max from tag config
    for (const auto& kv : tagConfigs_)
        if (kv.second.tag_size > maxTagSize_) maxTagSize_ = kv.second.tag_size;

    // Init multi-tag fusion + temporal filter
    fusionPipeline_ = std::make_unique<FusionPipeline>(filterConfig_);
    pidGuidance_.configure(filterConfig_.pid);
    pidGuidance_.reset();             // configure 保留上次输出（热更用），启动需从零开始
    lastTarget_ = AttitudeTarget{};   // 重置保持目标
    guidanceSeq_ = 0;                 // 新会话起点
    { // 每次检测启动均分配会话，允许本次运行切换到 v3
        const QString stateDir = QStandardPaths::writableLocation(QStandardPaths::AppLocalDataLocation);
        QDir().mkpath(stateDir);
        QLockFile sessionLock(stateDir + "/vision-session.lock");
        if (!sessionLock.tryLock(1000)) { emit errorOccurred("Cannot allocate guidance session"); cleanup(); return; }
        QSettings sessions(stateDir + "/vision-session.ini", QSettings::IniFormat);
        const quint64 prev = sessions.value("last", 0).toULongLong();
        const quint64 wall = static_cast<quint64>(QDateTime::currentMSecsSinceEpoch());
        guidanceSession_ = next_guidance_session(prev, wall);
        if (guidanceSession_ == 0) { emit errorOccurred("Guidance session exhausted"); cleanup(); return; }
        sessions.setValue("last", QVariant::fromValue(static_cast<qulonglong>(guidanceSession_)));
        sessions.sync();
        if (sessions.status() != QSettings::NoError) { emit errorOccurred("Cannot persist guidance session"); cleanup(); return; }
    }
    lastPose_ = PoseFeedback{};       // 重置定点量测帧
    lastSrcMs_ = -1;
    lastDisplayMs_ = -(int64_t)kDisplayMinIntervalMs;   // 首帧立即显示，不等限流窗口
    guidanceEngaged_ = false;         // 首次锁定前不发目标帧
    poseEngaged_ = false;             // 首次锁定前不发量测帧

    // Open capture
    if (isVideoMode_) {
        videoCapture_ = std::make_unique<cv::VideoCapture>(config.videoPath);
        if (!videoCapture_->isOpened()) {
            emit errorOccurred("Cannot open video file");
            cleanup();
            return;
        }
        videoFps_ = std::max(1.0, videoCapture_->get(cv::CAP_PROP_FPS));
    } else {
        const double beforeOpenMs = std::chrono::duration<double, std::milli>(
            std::chrono::steady_clock::now() - startupBegin).count();
        captureThreadA_ = std::make_unique<CaptureThread>(
            config.cameraIndexA, config.camWidth, config.camHeight);
        appendCameraStartupLog(cameraStartupLogPath_, config.cameraIndexA,
                               *captureThreadA_, false, stopMs, beforeOpenMs);
        if (!captureThreadA_->is_opened()) {
            emit errorOccurred("Cannot open camera A");
            cleanup();
            return;
        }
    }

    // 采集源显示信息（含实际分辨率与后端名，供系统栏 CAM / 判断瓶颈）
    camInfoBase_ = isVideoMode_ ? std::string("VIDEO") : ("CAM " + std::to_string(config.cameraIndexA));
    int actualW = 0, actualH = 0;
    {
        actualW = isVideoMode_
            ? (int)videoCapture_->get(cv::CAP_PROP_FRAME_WIDTH)
            : captureThreadA_->get_width();
        actualH = isVideoMode_
            ? (int)videoCapture_->get(cv::CAP_PROP_FRAME_HEIGHT)
            : captureThreadA_->get_height();
        if (actualW > 0 && actualH > 0)
            camInfoBase_ += " · " + std::to_string(actualW) + "×" + std::to_string(actualH);
        // 协商到的后端名：图传/采集卡这类 UVC 设备对后端（MSMF/DSHOW）很敏感，
        // 出问题时先看它走的是哪条路。
        if (!isVideoMode_ && captureThreadA_ && !captureThreadA_->backend().empty())
            camInfoBase_ += " · " + captureThreadA_->backend();
    }

    // 标定内参绑定标定分辨率：若实际采集/视频分辨率与之不同，把 K 整幅缩放
    // 到实际分辨率再检测（图像整幅缩放与针孔内参缩放等价，D 无需改）。
    // 基准 = yml 记录的分辨率（见上面 calW/calH），登记表仅兜底。
    const int baseW = calW > 0 ? calW : config.camWidth;
    const int baseH = calH > 0 ? calH : config.camHeight;
    if (baseW > 0 && baseH > 0 && actualW > 0 && actualH > 0
        && (baseW != actualW || baseH != actualH)) {
        K_ = scale_camera_matrix(K_,
            (double)actualW / baseW,
            (double)actualH / baseH);
        camInfoBase_ += " · K已缩放";
    }
    camInfo_ = camInfoBase_;

    // Init transmitter — only when user explicitly enables serial
    serialPort_ = config.serialPort;
    serialBaud_ = config.serialBaud;
    enableSerial_ = config.enableSerial;
    serialRetryAttempt_ = 0;
    serialWasConnected_ = false;
    if (enableSerial_) {
        transmitter_ = new FixedRateTransmitter(20);
        transmitter_->setUseV2(config.filterConfig.guidance_v2_enabled);
        transmitter_->setUseV3(config.filterConfig.guidance_v3_enabled);
        bool serialOk = false;
        if (serialPort_ == "auto" || serialPort_.empty()) {
            serialOk = transmitter_->open_auto(serialBaud_);
        } else {
            serialOk = transmitter_->open(serialPort_.c_str(), serialBaud_);
        }
        transmitter_->start();
        if (!serialOk)
            startSerialRetryTimer();   // rich failure state replaces one-shot modal
    }

    // Init CSV logger
    csvErrorReported_ = false;
    if (config.enableCsv) {
        const fs::path csvDir(config.csvOutputPath);
        std::error_code ec;
        fs::create_directories(csvDir, ec);
        if (ec) {
            csvErrorReported_ = true;
            emit errorOccurred(QString("CSV 目录无法创建：%1\n检测将继续，但本次不记录 CSV。")
                .arg(QString::fromStdString(csvDir.string())));
        } else {
            // 清理失败不能中断检测，也不能覆盖之前的日志。
            const auto now = fs::file_time_type::clock::now();
            for (fs::directory_iterator it(csvDir, ec), end; !ec && it != end; it.increment(ec)) {
                if (!it->is_regular_file(ec) || ec || it->path().extension() != ".csv") {
                    ec.clear();
                    continue;
                }
                const auto ftime = fs::last_write_time(it->path(), ec);
                if (ec) { ec.clear(); continue; }
                if (std::chrono::duration_cast<std::chrono::hours>(now - ftime).count() > 720)
                    fs::remove(it->path(), ec);
                ec.clear();
            }
            const QString base = QDateTime::currentDateTime().toString("yyyyMMdd_HHmmss_zzz")
                + "_" + QString::number(QCoreApplication::applicationPid());
            QString stamp = base;
            bool unique = false;
            for (int suffix = 0; suffix < 1000 && !ec; ++suffix) {
                stamp = suffix == 0 ? base : base + "_" + QString::number(suffix);
                const bool framesExist = fs::exists(csvDir / ("frames_" + stamp.toStdString() + ".csv"), ec);
                if (ec) break;
                const bool tagsExist = fs::exists(csvDir / ("tags_" + stamp.toStdString() + ".csv"), ec);
                if (ec) break;
                if (!framesExist && !tagsExist) { unique = true; break; }
            }
            bool framesOk = false, tagsOk = false;
            if (unique) {
                const std::string framesPath = (csvDir / ("frames_" + stamp.toStdString() + ".csv")).string();
                const std::string tagsPath   = (csvDir / ("tags_" + stamp.toStdString() + ".csv")).string();
                framesOk = framesLogger_.open(framesPath, frame_csv_header());
                tagsOk = tagsLogger_.open(tagsPath, tag_csv_header());
            }
            if (!framesOk || !tagsOk) {
                csvErrorReported_ = true;
                emit errorOccurred(QString("CSV 文件无法写入：%1\n检测将继续，日志可能不完整。")
                    .arg(QString::fromStdString(csvDir.string())));
            }
        }
    }

    // Init state
    fusedPrev_ = FusedPose{};
    fusedPrev_.valid = false;
    roiFfCounter_ = 0;
    frameId_ = 0;
    subIdA_ = 0;
    t0_ = std::chrono::steady_clock::now();
    lastFpsTime_ = t0_;
    frameCount_ = 0;
    currentFps_ = 0.0;
    procAccMs_ = 0.0; procFrames_ = 0; procMsAvg_ = 0.0;   // 单帧处理耗时统计
    procDetail_.clear();
    for (double& value : stageAcc_) value = 0.0;
    frameInFlight_.store(false);   // 上一轮可能停在「已发未确认」
    uiUpdateInFlight_.store(false);

    currentStatus_ = DetectionStatus{}; // 新一轮检测不沿用旧耗时与状态提示。
    currentStatus_.state = DetectionStatus::Lost; // 已启动、尚未获得可靠位姿。
    currentStatus_.serialEnabled = enableSerial_;
    if (enableSerial_ && transmitter_) {
        if (transmitter_->isConnected()) {
            currentStatus_.serialState = DetectionStatus::LinkConnected;
            currentStatus_.serialPort = transmitter_->connectedPort();
            currentStatus_.serialReason.clear();
            currentStatus_.serialRetryAttempt = 0;
            currentStatus_.serialRetrying = false;
        } else {
            currentStatus_.serialState = DetectionStatus::LinkFailed;
            currentStatus_.serialPort = serialPort_;
            currentStatus_.serialReason = serialReasonZh(transmitter_->lastError());
            currentStatus_.serialRetryAttempt = 0;
            currentStatus_.serialRetrying = true;
        }
    } else {
        currentStatus_.serialState = DetectionStatus::LinkIdle;
        currentStatus_.serialPort.clear();
        currentStatus_.serialReason.clear();
        currentStatus_.serialRetryAttempt = 0;
        currentStatus_.serialRetrying = false;
    }

    // Start processing timer.
    // 设备模式：定时器只是「该来帧了」的唤醒源，真正节奏由采集端决定
    // （processNextFrame 会阻塞等帧）。每轮推进的帧数是**向上取整**：
    //
    //     实际周期 = ceil((interval + 单帧处理耗时 P) / 相机周期 T) × T
    //
    // 所以判据不是「interval < T」，而是 **interval + P < T**：一旦超过 T，就变成
    // 每 2 帧才处理 1 帧（帧率直接减半），超过 2T 就减到三分之一。
    // 实测（30fps 相机 + 处理 17ms + interval 20ms = 37ms > 33ms）→ 掉到 15fps。
    // 故 interval 取 5ms 把预算还给处理：5 + P < 33 ⇒ P < 28ms 即跑满 30fps。
    // 另须用 PreciseTimer —— CoarseTimer 走 WM_TIMER，被 Windows 15.6ms 时钟
    // 粒度量化，33ms 会被推到约 47ms（21fps）。
    // 单帧处理耗时 P 由系统栏 LAT 的「处理 n ms」实时显示（processor 每秒结算）。
    // 视频模式不受此约束（文件读不阻塞等帧），interval 直接决定回放速度。
    int interval = isVideoMode_ ? std::max(1, (int)(1000.0 / videoFps_)) : 5;
    processTimer_ = new QTimer(this);
    processTimer_->setTimerType(Qt::PreciseTimer);
    connect(processTimer_, &QTimer::timeout, this, &DetectionWorker::processNextFrame);
    processTimer_->start(interval);

    running_ = true;
    emit statusChanged(currentStatus_); // 无首帧/未启用串口也能同步运行状态。
    if (enableSerial_ && transmitter_) {
        serialPollTimer_ = new QTimer(this);
        serialPollTimer_->setInterval(100);
        connect(serialPollTimer_, &QTimer::timeout, this, &DetectionWorker::pollSerial);
        serialPollTimer_->start();
        pollSerial();
    }
}

void DetectionWorker::stop()
{
    running_ = false;
    if (processTimer_) {
        processTimer_->stop();
        // Explicitly disconnect all connections from this timer before deletion.
        // This ensures no stale timeout signals can fire between deleteLater
        // and actual deletion (though stop() should prevent this, it's a safety net).
        processTimer_->disconnect();
        processTimer_->deleteLater();
        processTimer_ = nullptr;
    }
    cleanup();

    currentStatus_.state = DetectionStatus::Idle;
    currentStatus_.fps = 0.0;
    currentStatus_.serialState = DetectionStatus::LinkIdle;
    currentStatus_.serialReason.clear();
    currentStatus_.serialRetryAttempt = 0;
    currentStatus_.serialRetrying = false;
    currentStatus_.txHz = 0;
    currentStatus_.serialEnabled = false;   // 已停止：状态栏回到"按开关显示"那套
    if (!stoppedNotified_) {
        stoppedNotified_ = true;
        emit statusChanged(currentStatus_);
    }
}

// ─── Frame Processing ──────────────────────────────────────────────

void DetectionWorker::resetTemporalState()
{
    if (fusionPipeline_) fusionPipeline_->reset();   // 清滤波（位置/速度/丢失/准入/外推）
    pidGuidance_.reset();                            // 清 PID 积分与输出
    guidanceEngaged_ = false;                        // 回到"首次锁定前不发帧"
    poseEngaged_     = false;
    lastTarget_      = AttitudeTarget{};
    lastPose_        = PoseFeedback{};
    // **不重置 guidanceSeq_**：报文会话属于"连接"、不属于"视频"。回绕后若序号归零，
    // 而飞控会话仍有效 → 新低序号被判倒序(ooo) → 且倒序帧会刷新飞控会话时间 → 永久
    // 卡死无法恢复。序号在同一连接期间必须保持连续。
    lastSrcMs_       = -1;
}

void DetectionWorker::processNextFrame()
{
    if (!running_) return;

    // 1. Acquire frame（同时取该帧的**源时间** srcMs：相机=采集时刻，视频=POS_MSEC）
    int64_t srcMs = -1;
    bool looped = false;
    if (isVideoMode_ && videoCapture_) {
        if (!videoCapture_->read(frameA_) || frameA_.empty()) {
            // 回放到末尾 → 回到开头。重置帧号、时间基准，并**同步复位滤波/PID/时序状态**
            // （否则跨回绕的源时间倒退会让速度/积分出垃圾）。
            videoCapture_->set(cv::CAP_PROP_POS_FRAMES, 0);
            resetTemporalState();
            frameId_ = 0;
            t0_ = std::chrono::steady_clock::now();
            return;
        }
        srcMs = (int64_t)videoCapture_->get(cv::CAP_PROP_POS_MSEC);   // 视频源时间(ms)
        if (lastSrcMs_ >= 0 && srcMs < lastSrcMs_) looped = true;      // 源时间回绕(无缝循环)
    } else if (captureThreadA_) {
        // 超时须长于相机周期（约 32ms），否则轮询早到时该轮空转跳过；
        // 又须有限：stop() 是 BlockingQueued 到本线程的，会等这一读返回。
        if (!captureThreadA_->read(frameA_, subIdA_, srcMs, 40)) {
            // No frame available this tick — try again next timer tick
            return;
        }
        if (!cameraFirstFrameLogged_) {
            appendCameraStartupLog(cameraStartupLogPath_,
                                   captureThreadA_->camera_index(), *captureThreadA_, true);
            cameraFirstFrameLogged_ = true;
        }
    } else {
        return;
    }
    if (looped) {
        resetTemporalState();
        frameId_ = 0;
    }

    // 单帧处理耗时的计时起点：放在「读到帧之后」，所以不含阻塞等帧的时间
    // （等帧是相机节奏，不是我们的开销）。终点在本函数末尾。
    const auto tProc0 = std::chrono::steady_clock::now();
    // 分项计时：每 lap 一次，把「上一段」的耗时计入累加器（每秒结算成 procDetail_）
    auto tStage = tProc0;
    auto lap = [&](int idx) {
        const auto now2 = std::chrono::steady_clock::now();
        stageAcc_[idx] += std::chrono::duration<double, std::milli>(now2 - tStage).count();
        tStage = now2;
    };

    // FPS tracking
    frameCount_++;
    auto now = std::chrono::steady_clock::now();
    double elapsed = std::chrono::duration<double>(now - lastFpsTime_).count();
    if (elapsed >= 1.0) {
        currentFps_ = frameCount_ / elapsed;
        frameCount_ = 0;
        lastFpsTime_ = now;
        // 单帧处理耗时（每秒平均）。它 + 定时器间隔必须 < 相机周期，否则每轮推进
        // 2 帧、帧率减半 —— 见 start() 里定时器那段的推导。同时把**分项**结算成
        // 一行字符串（系统栏 LAT 的 tooltip），用来定位这几十毫秒花在哪一段。
        if (procFrames_ > 0) {
            procMsAvg_ = procAccMs_ / procFrames_;
            const double inv = 1.0 / procFrames_;
            procDetail_ = ui_tooltips::processingDetails({
                stageAcc_[PS_GRAY] * inv, stageAcc_[PS_DETECT] * inv,
                stageAcc_[PS_ESTIMATE] * inv, stageAcc_[PS_FUSE] * inv,
                stageAcc_[PS_CTRL] * inv, stageAcc_[PS_CSV] * inv,
                stageAcc_[PS_EMIT] * inv}, procMsAvg_).toStdString();
            for (double& v : stageAcc_) v = 0.0;
            procAccMs_ = 0.0;
            procFrames_ = 0;
        }
        // 采集侧实测出帧率（相机/图传自己给到的速率）。检测帧率 ≤ min(采集, 处理
        // 能力)：两者接近说明瓶颈在检测/显示，采集明显更低说明相机那边就只给到
        // 这么多（带宽、后端协商、供电）。
        if (!isVideoMode_ && captureThreadA_)
            camInfo_ = camInfoBase_ + " · 采集 "
                     + fpsText(captureThreadA_->measured_fps()) + "fps";
    }

    // 2. Detection
    frameId_++;

    Mat gray;
    cvtColor(frameA_, gray, COLOR_BGR2GRAY);

    // ROI-based detection
    cv::Rect roi(0, 0, gray.cols, gray.rows);
    cv::Mat gray_detect = gray;
    if (fusedPrev_.valid && !fusedPrev_.predicted && roiFfCounter_ > 0) {
        roi = compute_roi(fusedPrev_, tagConfigs_, K_,
                          gray.cols, gray.rows, filterConfig_.roi_margin);
        gray_detect = gray(roi);
        roiFfCounter_--;
    } else {
        roiFfCounter_ = filterConfig_.roi_full_frame_interval;
    }
    lap(PS_GRAY);   // 灰度转换 + ROI 计算

    image_u8_t im = { gray_detect.cols, gray_detect.rows,
                      (int)gray_detect.step, gray_detect.data };
    zarray_t* dets = apriltag_detector_detect(td_, &im);
    int nd = zarray_size(dets);

    // Offset detections back to full-frame
    if (roi.x != 0 || roi.y != 0) {
        for (int i = 0; i < nd; i++) {
            apriltag_detection_t* det;
            zarray_get(dets, i, &det);
            for (int j = 0; j < 4; j++) {
                det->p[j][0] += roi.x;
                det->p[j][1] += roi.y;
            }
            det->c[0] += roi.x;
            det->c[1] += roi.y;
        }
    }

    // 3. Pose estimation for each tag
    lap(PS_DETECT);   // apriltag 检测（+ROI 偏移回全图）
    std::vector<TagReject> rejects;   // 未知ID / RPE 超限，仅用于日志
    std::vector<TagPose> poses = estimate_and_annotate_tags(
        dets, gray, frameA_, tagConfigs_, K_, D_, filterConfig_.max_rpe, &rejects);
    lap(PS_ESTIMATE); // 逐标签 IPPE/RPE + 标绘

    // 帧间隔逐帧更新，且**必须早于融合** —— 融合内按累计真实时间差分求速度。
    // 逐帧（不只在有效帧）更新：相机周期与检测成败无关，且若只在有效帧更新，
    // 重捕首帧的间隔会跨整个丢失期。
    // nowMs = 主机接收时刻（相对启动），供 0x03 时间戳与 CSV 用。
    int64_t nowMs = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now() - t0_).count();
    // 帧间隔取自**源时间**（相机采集时刻 / 视频 POS_MSEC），比"检测结束时刻"更接近曝光；
    // 视频还因此与播放速度无关。源时间未推进 → 用默认值。
    double frameDt = (lastSrcMs_ >= 0 && srcMs > lastSrcMs_)
                   ? (double)(srcMs - lastSrcMs_) / 1000.0 : 0.033;
    lastSrcMs_ = srcMs;
    if (frameDt <= 0.0) frameDt = 0.033;
    // 融合差分用**真实**间隔（速度 = Δp/Δt 必须真实；跨丢帧的 dt_accum 也靠它累加）。
    // PID 积分步长**单独钳制**，防止一次长间隔把积分器踹飞。
    const double pidDt = std::min(frameDt, 0.25);

    // 4. 融合（多标签走**联合角点 PnP**，第二批）+ 时序滤波。
    //    **质量拒绝**（joint 判量测不可信）**不得回退**——否则异常量测会重新进管线；
    //    只有"解不出"（单标签 / 关闭 / 求解失败）才回退逐标签面积加权。
    FusedPose raw;
    if (filterConfig_.joint_pnp_enabled && poses.size() >= 2) {
        Vec4d prev_q(1, 0, 0, 0);
        bool have_prev = false;
        if (fusedPrev_.valid && fusedPrev_.T_pltf_in_cam.rows == 4) {
            Mat Rp, tp_prev;
            decompose_4x4(fusedPrev_.T_pltf_in_cam, Rp, tp_prev);
            prev_q = mat_to_quat(Rp);
            have_prev = true;
        }
        raw = fuse_poses_joint(poses, tagConfigs_, K_, D_, prev_q, have_prev, filterConfig_);
        if (!raw.valid && !raw.quality_reject)
            raw = fuse_poses(poses);   // 仅"解不出"回退；质量拒绝留作丢失处理
    } else {
        raw = fuse_poses(poses);       // 单标签 / 联合解关闭
    }
    FusedPose fused = fusionPipeline_->applyFilter(raw, frameDt);
    fusedPrev_ = fused;

    // 融合位姿一次性分解（相机系 + FRD 平移），供 显示/CSV/制导/快照 共享
    DecomposedPose dp;
    // 位姿可用 = 形状对 + 全有限。拆两步以区分"矩阵形状不对"(POSE_UNUSABLE) 与
    // "数值非有限(NaN/Inf)"(NONFINITE) —— 后者绝不能喂 PID（会把积分器永久污染）。
    const bool poseShapeOk = fused.valid
        && fused.T_pltf_in_cam.rows == 4 && fused.T_pltf_in_cam.cols == 4
        && fused.T_pltf_in_cam.type() == CV_64F;
    bool poseFinite = poseShapeOk;
    if (poseShapeOk) {
        const double* p = fused.T_pltf_in_cam.ptr<double>();
        for (int i = 0; i < 16 && poseFinite; i++)
            if (!std::isfinite(p[i])) poseFinite = false;
    }
    const bool poseUsable = poseShapeOk && poseFinite;

    // 制导专用闸门，比 poseUsable 严：位置环只吃「多标签互检通过」的位姿。
    // 只测到 1–2 个标签时融合没有交叉校验（MAD 要 ≥3 才启动），单标签误检会
    // 直接变成指令 —— 故低于 pid.min_tags 就按视觉丢失处理（走回中斜坡）。
    // **不改 poseUsable 本身**：那会让单标签时 3D 视图与 CSV 一起黑掉，而调试
    // 恰恰要看得到这个误检。
    // 外推帧（predicted）豁免：它的 tag_count 恒为 0（没有检测可数），而外推正是
    // 为骑过短暂遮挡设计的 —— 按标签数把它掐掉等于废掉外推功能。
    // 重捕准入（第一批 C）：长丢失后连续通过创新门的帧数不足（reacquiring）时，
    // 即便位姿可用也不让制导跟随 —— 避免刚重捕就吃一帧不可靠位姿，按丢失回中。
    const bool guidanceTagOk = !fused.reacquiring
        && (fused.predicted || fused.tag_count >= filterConfig_.pid.min_tags);

    cv::Vec3d velBody(0, 0, 0);
    PidGuidance::Output pidOut;
    lap(PS_FUSE);   // 融合 + 位姿分解 + 帧间隔

    // ── 逐帧日志（第一批 A）：本帧一行，永远写（CSV 关时 logger 未开，write 自动无操作）──
    FrameLog fl;
    fl.timestamp_ms    = nowMs;
    fl.guidance_session = filterConfig_.guidance_v3_enabled ? guidanceSession_ : 0;
    fl.frame_id        = frameId_;
    fl.dt_ms           = frameDt * 1000.0;
    fl.pose_ok         = poseUsable;
    fl.predicted       = fused.predicted;
    fl.guidance_tag_ok = guidanceTagOk;
    fl.reacquiring     = fused.reacquiring;
    fl.tags_detected   = (int)(poses.size() + rejects.size());
    fl.tags_inliers    = fused.tag_count;
    fl.total_area      = fused.total_area;
    fl.warmup          = fused.warmup;
    fl.lost_count      = fused.lost_count;
    fl.pid_enabled     = filterConfig_.pid.enabled;
    fl.has_raw         = fused.has_raw;
    fl.raw_t           = fused.raw_t;
    fl.raw_q           = fused.raw_q;

    if (poseUsable) {

        {
            Mat Rf, tf;
            decompose_4x4(fused.T_pltf_in_cam, Rf, tf);
            Vec3d eu = rotationMatrixToEulerAngles(Rf);
            dp.R = Rf;
            dp.t_cam = Vec3d(tf.at<double>(0), tf.at<double>(1), tf.at<double>(2));
            dp.q = mat_to_quat(Rf);
            dp.euler_deg = Vec3d(eu[0]*180.0/CV_PI, eu[1]*180.0/CV_PI, eu[2]*180.0/CV_PI);
            dp.pos_body = camera_to_body_frd(dp.t_cam);
            dp.yaw_board_deg = board_relative_yaw_deg(Rf);
            dp.ok = true;
        }

        fl.has_fused          = true;
        fl.fused_t            = dp.t_cam;
        fl.fused_q            = dp.q;
        fl.fused_euler_deg    = dp.euler_deg;
        fl.fused_yaw_board_deg= dp.yaw_board_deg;
        fl.fused_distance_m   = fused.distance;

        // 绘制平台中心点（用于 GUI 显示）—— 标注需相机系投影，保持用 fused 原矩阵
        draw_platform_center(frameA_, fused, K_, D_, maxTagSize_ * 0.6);

        // 板系速度 → 相机系（用当前姿态 R 把板系向量转过来）→ 机体 FRD。
        // 融合给的是板系 m/s（纯平动，无转动耦合），不再需要除以帧间隔。
        // 幅值钳位作为兜底：离群尖峰 × kd 是直接进指令的。
        cv::Mat vc = dp.R * (cv::Mat_<double>(3, 1) << fused.vel_board_mps[0],
                                                      fused.vel_board_mps[1],
                                                      fused.vel_board_mps[2]);
        cv::Vec3d velCam(vc.at<double>(0), vc.at<double>(1), vc.at<double>(2));
        velBody = camera_to_body_frd(velCam);
        fl.vel_cam  = velCam;    // 相机系 m/s
        fl.vel_body = velBody;   // 钳位前，日志留原始值
        const double vlim = filterConfig_.pid.vel_limit_mps;
        const double vmag = cv::norm(velBody);
        if (vlim > 0.0 && vmag > vlim) { velBody *= (vlim / vmag); fl.vel_clamped = true; }

        // 视觉制导 PID → roll/pitch 目标角 + yaw 目标角速度（默认 V3，29B）
        // 与串口是否连着无关：台架调试不开串口也要能在飞行页看到输出。
        if (filterConfig_.pid.enabled && guidanceTagOk) {
            PidGuidance::Input in;
            in.px = dp.pos_body(0);
            in.py = dp.pos_body(1);
            in.vx = velBody(0);
            in.vy = velBody(1);
            // 航向用 board_relative_yaw_deg 的真值，不是 euler_deg[2] —— 后者是
            // 相机系 ZYX 分解里绕光学轴的角，物理上是**横滚**（相机Z=机体X=前向）。
            in.platform_yaw_deg = dp.yaw_board_deg;
            in.dt_s = pidDt;
            in.valid = true;
            in.predicted = fused.predicted;

            pidOut = pidGuidance_.update(in);
            guidanceEngaged_ = true;
            if (transmitter_ && enableSerial_) {
                lastTarget_.roll_deg      = (float)pidOut.roll_deg;
                lastTarget_.pitch_deg     = (float)pidOut.pitch_deg;
                lastTarget_.yaw_rate_dps  = (float)pidOut.yaw_rate_dps;
                lastTarget_.usable        = pidOut.valid;
                lastTarget_.predicted     = pidOut.predicted;
                lastTarget_.fading        = pidOut.fading;
                lastTarget_.seq           = ++guidanceSeq_;      // v2：新指令新号
                lastTarget_.timestamp_ms  = (uint32_t)nowMs;     // v2：生成时刻
                lastTarget_.session_id = guidanceSession_;
                transmitter_->sendTarget(lastTarget_);
                fl.send_guidance = true;
                fl.send_guidance_cmd = cv::Vec3d(pidOut.roll_deg, pidOut.pitch_deg, pidOut.yaw_rate_dps);
                fl.send_flags = (lastTarget_.usable ? 1 : 0)
                              | (lastTarget_.predicted ? 2 : 0)
                              | (lastTarget_.fading ? 4 : 0);
                fl.send_seq = (int)lastTarget_.seq;   // 本帧提交的指令序号（供与 tx_seq 关联）
            }
        }
        lap(PS_CTRL);   // 位姿分解 + 平台中心标绘 + 速度换算 + 制导 PID/下发

        // 定点量测帧（MSG_POSE_FEEDBACK，30B）：此模式下 PC 是传感器不是控制器 ——
        // 飞控自己的估计器把本帧当低频绝对量测，补 IMU/GPS 的长期漂移。
        // **但飞控 v5 没有消费方**（无位置估计器、无绝对航向参考），对接 v5 时应保持关闭；
        // 这一段是为将来的定点模式保留的。
        // 与 pid.enabled 相互独立，两个开关各自管自己的帧。
        // 外推帧照样下发但 valid=0：外推位置是猜的，当量测喂估计器就是喂假数据，
        // 由飞控按 valid 丢弃（predicted 位留给日志/调试看）。
        if (filterConfig_.pose_feedback_enabled) {
            lastPose_.timestamp_ms = (uint32_t)nowMs;
            lastPose_.px = (float)dp.pos_body(0);
            lastPose_.py = (float)dp.pos_body(1);
            lastPose_.pz = (float)dp.pos_body(2);
            lastPose_.yaw_meas_deg = (float)dp.yaw_board_deg;
            // 置信度：与状态栏同一口径（标签总面积 / 参考面积）。外推帧的
            // fused.total_area 恒为 0，故置信度自然是 0 —— 语义正确。
            lastPose_.confidence = (uint8_t)std::min(100.0,
                100.0 * fused.total_area / filterConfig_.ref_area);
            lastPose_.tag_count = (uint8_t)fused.tag_count;
            double rpeMax = 0.0;
            for (const auto& tp : poses)
                if (tp.rpe > rpeMax) rpeMax = tp.rpe;
            lastPose_.max_rpe_x10 = (uint8_t)std::min(255.0, rpeMax * 10.0);
            lastPose_.usable     = !fused.predicted;
            lastPose_.predicted =  fused.predicted;
            poseEngaged_ = true;
            if (transmitter_ && enableSerial_) {
                transmitter_->sendPose(lastPose_);
                fl.send_pose = true;
                fl.send_pose_flags = (lastPose_.usable ? 1 : 0) | (lastPose_.predicted ? 2 : 0);
            }
        }

        // CSV 日志已移到本函数末尾统一写（帧行 + 标签行），见下方「逐帧日志写盘」。
    }

    // 视觉丢失 / 位姿不可用：让 PID 按配置速率把目标角回中并继续下发，而不是
    // 冻结上次指令（飞机会一直朝旧方向修正、越修越偏）。回中帧以 valid=1 +
    // fading=1 下发 —— 见 PidGuidance::update 里对 valid 语义的说明。
    // 注意这是「滑行」而非「刹停」：姿态归零 = 横向力归零，飞机保持最后的
    // 相对速度漂移，需靠遥控接手。
    // guidanceEngaged_ 门控：首次锁定前不发帧。
    // 注意条件里**必须**含 !guidanceTagOk：单标签帧若两边都不走，本帧就不发（发送线程
    // **不重发**）—— 飞控会一直按上一次(非回中)指令飞到超时，而不是这里要的
    // "按丢失处理走回中斜坡"。
    if ((!poseUsable || !guidanceTagOk)
        && filterConfig_.pid.enabled && guidanceEngaged_) {
        PidGuidance::Input in;
        in.dt_s = pidDt;
        in.valid = false;
        pidOut = pidGuidance_.update(in);
        fl.fading = true;
        if (transmitter_ && enableSerial_) {
            lastTarget_.roll_deg      = (float)pidOut.roll_deg;
            lastTarget_.pitch_deg     = (float)pidOut.pitch_deg;
            lastTarget_.yaw_rate_dps  = (float)pidOut.yaw_rate_dps;
            lastTarget_.usable        = pidOut.valid;
            lastTarget_.predicted     = false;
            lastTarget_.fading        = pidOut.fading;
            lastTarget_.seq           = ++guidanceSeq_;      // v2：回中也是一条新指令
            lastTarget_.timestamp_ms  = (uint32_t)nowMs;
            lastTarget_.session_id = guidanceSession_;
                transmitter_->sendTarget(lastTarget_);
            fl.send_guidance = true;
            fl.send_guidance_cmd = cv::Vec3d(pidOut.roll_deg, pidOut.pitch_deg, pidOut.yaw_rate_dps);
            fl.send_flags = (lastTarget_.usable ? 1 : 0)
                          | (lastTarget_.predicted ? 2 : 0)
                          | (lastTarget_.fading ? 4 : 0);
            fl.send_seq = (int)lastTarget_.seq;
        }
    }

    // 定点量测帧的丢失分支：把最后一帧可信量测以 valid=0 重发。数值与 timestamp
    // 都**不刷新** —— 时间戳停在最后一次真实量测的时刻，飞控据此能区分
    // 「链路活着但视觉瞎了」（收到 timestamp 不变的帧）与「链路断了」（彻底收不到），
    // 这是静默断流给不了的信息。刷新 timestamp 就等于伪造新鲜度，绝不能做。
    if (!poseUsable && filterConfig_.pose_feedback_enabled && poseEngaged_) {
        lastPose_.usable     = false;
        lastPose_.predicted = false;
        lastPose_.confidence = 0;   // 此刻没看到任何标签
        if (transmitter_ && enableSerial_) {
            transmitter_->sendPose(lastPose_);
            fl.send_pose = true;
            fl.send_pose_flags = 0;   // usable=0, predicted=0（本分支即"不可用"）
        }
    }

    // ── 逐帧日志写盘（第一批 A）：帧行永远写；标签行覆盖 接受(0)/未知(1)/RPE(2)/MAD(3) ──
    // **具体原因优先**：门拒/质量拒即便外推耗尽（poseUsable=false）也要如实记录，不落成
    // 通用的 POSE_UNUSABLE。
    if (fused.quality_reject) {
        fl.reject_code = REJ_QUALITY;   // 联合解质量拒绝
    } else if (fused.gated) {
        fl.reject_code = REJ_GATE;      // 被跨帧位置创新门拒
    } else if (poseShapeOk && !poseFinite) {
        fl.reject_code = REJ_NONFINITE; // 位姿含 NaN/Inf
    } else if (!poseUsable) {
        fl.reject_code = (poses.empty() && rejects.empty()) ? REJ_NO_DETECTIONS : REJ_POSE_UNUSABLE;
    } else if (!fused.predicted && fused.tag_count < filterConfig_.pid.min_tags) {
        fl.reject_code = REJ_BELOW_MIN_TAGS;
    } else {
        fl.reject_code = REJ_NONE;      // 量测可用（若在重捕准入，见 reacquiring 列）
    }
    fl.pid_target = cv::Vec3d(pidOut.roll_deg, pidOut.pitch_deg, pidOut.yaw_rate_dps);
    // 指令帧串口写结果（按 seq 关联、异步延后）：只消费一次，避免旧结果逐帧重记。
    if (transmitter_) {
        uint16_t wseq = 0; int wok = -1;
        if (transmitter_->takeLastWriteResult(wseq, wok)) { fl.tx_seq = (int)wseq; fl.tx_ok = wok; }
    }
    framesLogger_.write(format_frame_row(fl));

    for (const auto& tp : poses) {
        TagLog tl;
        tl.timestamp_ms = nowMs;
        tl.frame_id     = frameId_;
        tl.tag_id       = tp.id;
        tl.area_px      = tp.area_px;
        tl.rpe          = tp.rpe;
        tl.status       = TAG_ACCEPT;
        for (int i = 0; i < 8; i++) tl.corners[i] = tp.corners[i];
        tl.has_pose     = true;
        tl.tvec         = tp.tvec;
        tl.q            = mat_to_quat(tp.R_tag_in_cam);
        for (int id : fused.rejected_ids)
            if (id == tp.id) { tl.status = TAG_MAD; break; }
        tagsLogger_.write(format_tag_row(tl));
    }
    for (const auto& r : rejects) {
        TagLog tl;
        tl.timestamp_ms = nowMs;
        tl.frame_id     = frameId_;
        tl.tag_id       = r.id;
        tl.area_px      = r.area_px;
        tl.rpe          = r.rpe;
        tl.status       = (r.reason == 1) ? TAG_UNKNOWN : TAG_RPE;
        for (int i = 0; i < 8; i++) tl.corners[i] = r.corners[i];
        tl.has_pose     = r.has_pose;
        tl.tvec         = r.tvec;
        tl.q            = r.q;
        tagsLogger_.write(format_tag_row(tl));
    }
    if (!csvErrorReported_ && (framesLogger_.failed() || tagsLogger_.failed())) {
        csvErrorReported_ = true;
        emit errorOccurred("CSV 写入失败，请检查磁盘空间及程序目录写入权限。检测将继续，但日志可能不完整。");
    }
    lap(PS_CSV);   // 帧行 + 标签行（异步入队，非磁盘 I/O）

    // Prepare the UI snapshot; detection, fusion and downlink never wait for the GUI.
    DetectionSnapshot snapForEmit = buildSnapshot(poses, fused, &dp, &pidOut, velBody);

    // 5. Free detection results
    apriltag_detections_destroy(dets);

    // 6. Emit frame to GUI（限流 + 预缩放的显示副本，见文件开头 Helper 说明）
    //    跨线程信号默认排队且无上限：绘制慢时（大分辨率 / 大 3D 窗口 / 机器忙）
    //    队列会持续积压 —— 内存涨、画面延迟越跑越大，而系统栏 FPS 照常（它量的是
    //    检测线程，不是显示侧）。故设两重闸门：a) 一次性在途标志（背压），上一帧
    //    还没被显示侧消费就丢掉本帧；b) 时间闸门，距上次显示不足 kDisplayMinIntervalMs
    //    也不发。丢的只是显示帧，不影响检测/融合/制导/CSV。
    //    在途标志由 MainWindow::onFrameReady 回调 frameAcknowledged() 解除 —— 该槽跑在
    //    GUI 事件循环上，paintEvent 阻塞时循环不转，标志保持开着，正好反映显示侧负载。
    bool expected = false;
    if (frameInFlight_.compare_exchange_strong(expected, true)) {
        if (nowMs - lastDisplayMs_ >= kDisplayMinIntervalMs) {
            lastDisplayMs_ = nowMs;
            emit frameReady(matToQImage(downscaleForDisplay(frameA_)));
        } else {
            frameInFlight_.store(false);   // 未到显示节拍：立即解除在途，下轮再看
        }
    }

    // 7. Update status
    DetectionStatus s;
    if (!fused.valid) {
        s.state = DetectionStatus::Lost;
    } else if (fused.predicted) {
        s.state = DetectionStatus::Predicting;
    } else {
        s.state = DetectionStatus::OK;
    }
    s.fps = currentFps_;
    s.procMs = procMsAvg_;
    s.procDetail = procDetail_;
    s.camInfo = camInfo_;
    s.serialEnabled = enableSerial_;   // 本次运行的快照（GUI 勾选只影响下次）
    s.distance = fused.valid ? fused.distance : 0.0;
    s.tagCount = fused.tag_count;
    s.tagTotal = (int)tagConfigs_.size();
    s.tagMaxRpe = 0.0;
    for (const auto& tp : poses)
        if (tp.rpe > s.tagMaxRpe) s.tagMaxRpe = tp.rpe;
    // 置信度: 基于标签总像素面积 / 参考面积, 0-100
    s.confidence = (int)std::min(100.0, 100.0 * fused.total_area / filterConfig_.ref_area);
    applyLinkState(s);   // fills serial* fields incl. drop/retry detection
    currentStatus_ = s;  // 只有本线程用（对外走 statusChanged 信号），无需加锁
    // 视频帧之外的数据和状态也必须背压。否则 GUI 绘制稍慢时，每帧排入的
    // 快照/状态事件会在按钮点击前越积越多，FPS 仍显示正常但操作越来越迟钝。
    bool uiExpected = false;
    if (uiUpdateInFlight_.compare_exchange_strong(uiExpected, true))
        emit uiFrameReady(snapForEmit, s);

    lap(PS_EMIT);   // 快照 + GUI/串口信号（显示帧要预缩放 + QImage 拷贝）

    // 单帧处理耗时收尾（起点 tProc0 在读到帧之后，故不含等帧）：
    // 这个值 + 定时器间隔必须 < 相机周期，否则每轮推进 2 帧、帧率减半。
    procAccMs_ += std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - tProc0).count();
    procFrames_++;
}

// ─── Snapshot ──────────────────────────────────────────────────────

DetectionSnapshot DetectionWorker::buildSnapshot(
    const std::vector<TagPose>& poses, const FusedPose& fused,
    const DecomposedPose* dp, const PidGuidance::Output* pid,
    const cv::Vec3d& velBody) const
{
    DetectionSnapshot snap;
    snap.tag_count = fused.tag_count;
    snap.fps = currentFps_;
    snap.fused_valid = fused.valid;
    snap.fused_predicted = fused.predicted;
    snap.fused_distance_m = fused.distance;
    snap.fused_vx_mps = velBody(0);
    snap.fused_vy_mps = velBody(1);
    if (pid) {
        snap.pid_roll_deg  = pid->roll_deg;
        snap.pid_pitch_deg = pid->pitch_deg;
        snap.pid_yaw_rate_dps = pid->yaw_rate_dps;
        // Output::enabled == 本帧真的调用了 update()（关闭时为默认构造，false）
        snap.pid_valid     = pid->enabled;
    }

    if (fused.valid && fused.T_pltf_in_cam.rows == 4 && fused.T_pltf_in_cam.cols == 4 && fused.T_pltf_in_cam.type() == CV_64F) {
        cv::Mat R;
        cv::Vec3d t, eu;
        if (dp && dp->ok) {
            R  = dp->R;
            t  = dp->t_cam;
            eu = dp->euler_deg;   // 已是度
        } else {   // 兜底：未传入共享分解时自行分解（数值一致）
            cv::Mat tr;
            decompose_4x4(fused.T_pltf_in_cam, R, tr);
            t = cv::Vec3d(tr.at<double>(0), tr.at<double>(1), tr.at<double>(2));
            cv::Vec3d eur = rotationMatrixToEulerAngles(R);
            eu = cv::Vec3d(eur[0]*180.0/CV_PI, eur[1]*180.0/CV_PI, eur[2]*180.0/CV_PI);
        }
        snap.fused_x_m = t[0];
        snap.fused_y_m = t[1];
        snap.fused_z_m = t[2];
        snap.fused_roll_deg  = eu[0];
        snap.fused_pitch_deg = eu[1];
        snap.fused_yaw_deg   = eu[2];
        // 真航向（机体相对板），与上面三个相机系欧拉角不是一路货：见
        // coordinate.h::board_relative_yaw_deg 的说明。
        snap.fused_yaw_board_deg = dp && dp->ok
            ? dp->yaw_board_deg
            : board_relative_yaw_deg(R);
        // Raw R
        snap.camR00=R.at<double>(0,0); snap.camR01=R.at<double>(0,1); snap.camR02=R.at<double>(0,2);
        snap.camR10=R.at<double>(1,0); snap.camR11=R.at<double>(1,1); snap.camR12=R.at<double>(1,2);
        snap.camR20=R.at<double>(2,0); snap.camR21=R.at<double>(2,1); snap.camR22=R.at<double>(2,2);
    }

    // 只带 id：3D 场景只问「这个 id 的板本帧被看到了吗」，其余逐标签量无人消费。
    for (const auto& tp : poses)
        snap.tags.push_back(TagSnapshot{tp.id});

    return snap;
}

// ─── Filter Config Update ──────────────────────────────────────────

void DetectionWorker::updateFilterConfig(const FilterConfig& fc)
{
    const bool wasGuidanceEnabled = filterConfig_.pid.enabled;
    const bool current_v2 = filterConfig_.guidance_v2_enabled;
    const bool current_v3 = filterConfig_.guidance_v3_enabled;
    filterConfig_ = fc;
    if (running_) { // 报文版本只在下一次检测启动切换，避免运行中降级或日志域变化
        filterConfig_.guidance_v2_enabled = current_v2;
        filterConfig_.guidance_v3_enabled = current_v3;
    }
    if (fusionPipeline_) {
        fusionPipeline_->updateConfig(fc);
    }
    pidGuidance_.configure(fc.pid);   // PID 参数热更新（保留上次输出，不产生指令跳变）
    // 关掉制导即视为退出介入：重新打开时回到"首次锁定前不发帧"，而不是拿
    // 关闭前的陈旧指令角当回中起点。
    if (!fc.pid.enabled) {
        if (wasGuidanceEnabled && transmitter_) {
            transmitter_->discardTarget();
            // 更高序号的不可用通知请求飞控交回控制；若丢包，旧目标仍由 TTL 兜底。
            AttitudeTarget stopTarget;
            stopTarget.session_id = guidanceSession_;
            stopTarget.seq = ++guidanceSeq_;
            stopTarget.timestamp_ms = static_cast<uint32_t>(
                std::chrono::duration_cast<std::chrono::milliseconds>(
                    std::chrono::steady_clock::now() - t0_).count());
            stopTarget.usable = false;
            transmitter_->sendTarget(stopTarget);
        }
        pidGuidance_.reset();
        guidanceEngaged_ = false;
        lastTarget_ = AttitudeTarget{};
    }
    // 定点量测同理：关掉即视为退出介入，重新打开时不拿关闭前的陈旧量测当起点。
    if (!fc.pose_feedback_enabled) {
        poseEngaged_ = false;
        lastPose_ = PoseFeedback{};
    }
}

// ─── Cleanup ───────────────────────────────────────────────────────

void DetectionWorker::cleanup()
{
    if (serialPollTimer_) {
        serialPollTimer_->stop();
        delete serialPollTimer_;
        serialPollTimer_ = nullptr;
    }
    if (serialRetryTimer_) {
        serialRetryTimer_->stop();
        serialRetryTimer_->disconnect();
        delete serialRetryTimer_;
        serialRetryTimer_ = nullptr;
    }
    serialRetryAttempt_ = 0;
    serialWasConnected_ = false;
    if (transmitter_) {
        transmitter_->stop();
        delete transmitter_;
        transmitter_ = nullptr;
    }
    if (td_) { apriltag_detector_destroy(td_); td_ = nullptr; }
    if (tf_) { tag36h11_destroy(tf_); tf_ = nullptr; }
    fusionPipeline_.reset();
    captureThreadA_.reset();
    videoCapture_.reset(); // 停止立即释放视频文件，后续可替换/删除或重新打开。
    framesLogger_.close();
    tagsLogger_.close();
}

// ─── Serial auto-retry ─────────────────────────────────────────────

void DetectionWorker::pollSerial()
{
    if (!running_ || !enableSerial_ || !transmitter_) return;
    const DetectionStatus before = currentStatus_;
    currentStatus_.serialEnabled = true;
    applyLinkState(currentStatus_);
    if (before.serialEnabled != currentStatus_.serialEnabled ||
        before.serialState != currentStatus_.serialState ||
        before.serialPort != currentStatus_.serialPort ||
        before.serialReason != currentStatus_.serialReason ||
        before.serialRetrying != currentStatus_.serialRetrying ||
        before.serialRetryAttempt != currentStatus_.serialRetryAttempt ||
        before.txHz != currentStatus_.txHz) {
        emit statusChanged(currentStatus_);
    }
    std::string tx, rx;
    if (transmitter_->takeTraffic(tx, rx))
        // Latin-1 按字节保留 0x00–0xFF；GUI 按原始字节显示。
        emit serialTraffic(QString::fromStdString(tx),
                           QString::fromLatin1(rx.data(), static_cast<qsizetype>(rx.size())));
}

void DetectionWorker::startSerialRetryTimer()
{
    if (!serialRetryTimer_) {
        serialRetryTimer_ = new QTimer(this);
        serialRetryTimer_->setTimerType(Qt::CoarseTimer);
        serialRetryTimer_->setInterval(2000);
        connect(serialRetryTimer_, &QTimer::timeout,
                this, &DetectionWorker::onSerialRetryTimeout);
    }
    serialRetryAttempt_ = 0;
    if (!serialRetryTimer_->isActive()) serialRetryTimer_->start();
}

void DetectionWorker::applyLinkState(DetectionStatus& s)
{
    const bool link = transmitter_ && transmitter_->isConnected();
    if (!enableSerial_ || !transmitter_) {
        serialWasConnected_ = false;
        s.serialState = DetectionStatus::LinkIdle;
        s.serialReason.clear();
        s.serialRetryAttempt = 0;
        s.serialRetrying = false;
        s.serialPort.clear();
        s.txHz = 0;
        return;
    }
    if (link) {
        if (!serialWasConnected_) {          // edge: freshly (re)connected
            serialRetryAttempt_ = 0;
            if (serialRetryTimer_ && serialRetryTimer_->isActive())
                serialRetryTimer_->stop();
        }
        serialWasConnected_ = true;
        s.serialState = DetectionStatus::LinkConnected;
        s.serialReason.clear();
        s.serialRetryAttempt = 0;
        s.serialRetrying = false;
        s.serialPort = transmitter_->connectedPort();
        if (s.serialPort.empty()) s.serialPort = serialPort_;
        // 实测下行帧率（transmitter 每秒结算；两帧都开时 ≈ 2× 视觉帧率）。
        // 不再用「1000/20 = 50Hz」那个名义节拍 —— 它量的是轮询次数，不是发帧数。
        s.txHz = (int)(transmitter_->measuredFrameHz() + 0.5);
        return;
    }
    // Not connected now.
    if (serialWasConnected_) {               // edge: live drop → start retrying
        serialWasConnected_ = false;
        serialRetryAttempt_ = 0;
        startSerialRetryTimer();
        currentStatus_.serialState = DetectionStatus::LinkFailed;
        currentStatus_.serialRetrying = true;
        currentStatus_.serialReason = serialReasonZh(transmitter_->lastError());
        if (currentStatus_.serialReason.empty())
            currentStatus_.serialReason = "连接已断开，自动重连中";
    }
    s.txHz = 0;
    // Mirror the timer-driven state machine into the per-frame status.
    s.serialState       = currentStatus_.serialState;
    s.serialReason      = currentStatus_.serialReason;
    s.serialRetryAttempt = currentStatus_.serialRetryAttempt;
    s.serialRetrying    = serialRetryTimer_ && serialRetryTimer_->isActive();
    if (s.serialPort.empty()) s.serialPort = serialPort_;
}

void DetectionWorker::onSerialRetryTimeout()
{
    if (!running_ || !transmitter_ || !enableSerial_) return;
    // A concurrent internal write-loss reconnect may have already restored
    // the link since the timer was armed — don't force a redundant reopen.
    if (transmitter_->isConnected()) {
        pollSerial();
        return;
    }
    serialRetryAttempt_++;

    // Publish "attempting" once before the (blocking) reopen below.
    currentStatus_.serialState = DetectionStatus::LinkConnecting;
    currentStatus_.serialRetrying = true;
    currentStatus_.serialRetryAttempt = serialRetryAttempt_;
    currentStatus_.serialReason = "正在尝试重新连接…";
    currentStatus_.txHz = 0;
    emit statusChanged(currentStatus_);

    const bool ok = (serialPort_ == "auto" || serialPort_.empty())
                        ? transmitter_->open_auto(serialBaud_)
                        : transmitter_->open(serialPort_.c_str(), serialBaud_);
    if (ok) {
        serialRetryAttempt_ = 0;
        serialWasConnected_ = true;
        if (serialRetryTimer_) serialRetryTimer_->stop();
        currentStatus_.serialState = DetectionStatus::LinkConnected;
        currentStatus_.serialRetrying = false;
        currentStatus_.serialReason.clear();
        currentStatus_.serialPort = transmitter_->connectedPort();
        if (currentStatus_.serialPort.empty())
            currentStatus_.serialPort = serialPort_;
        // 刚重连上还不知道实测帧率（transmitter 每秒才结算一次）：留给
        // applyLinkState 在随后每帧填入实测值，避免显示一个假的标称值。
        currentStatus_.txHz = 0;
    } else {
        currentStatus_.serialState = DetectionStatus::LinkFailed;
        currentStatus_.serialRetrying = true;
        currentStatus_.serialRetryAttempt = serialRetryAttempt_;
        currentStatus_.serialReason = serialReasonZh(transmitter_->lastError());
        if (currentStatus_.serialReason.empty())
            currentStatus_.serialReason = "串口打开失败";
        currentStatus_.txHz = 0;
    }
    emit statusChanged(currentStatus_);
}

// ─── QImage Conversion ─────────────────────────────────────────────

QImage DetectionWorker::matToQImage(const cv::Mat& mat)
{
    if (mat.type() == CV_8UC3) {
        return QImage(mat.data, mat.cols, mat.rows, mat.step,
                      QImage::Format_BGR888).copy();
    } else if (mat.type() == CV_8UC1) {
        return QImage(mat.data, mat.cols, mat.rows, mat.step,
                      QImage::Format_Grayscale8).copy();
    }
    return QImage();
}
