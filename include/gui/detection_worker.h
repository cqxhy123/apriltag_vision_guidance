#pragma once

#include <QObject>
#include <QImage>
#include <QTimer>
#include <QString>
#include <QVector>

#include <atomic>
#include <memory>
#include <map>
#include <string>
#include <chrono>

#include <opencv2/opencv.hpp>

#include "types.h"
#include "detection_snapshot.h"
#include "capture_thread.h"
#include "tag_detector.h"
#include "fusion_pipeline.h"
#include "visualization.h"
#include "csv_logger.h"
#include "transmit_thread.h"
#include "config.h"
#include "vision_protocol.h"
#include "coordinate.h"
#include "pid_guidance.h"

// ─── Configuration for starting detection ─────────────────────────

struct DetectionConfig
{
    enum Mode { Camera, Video };
    Mode mode = Camera;

    int  cameraIndexA = 0;       // AprilTag detection camera
    std::string videoPath;
    std::string calibrationFile;

    // 设备登记表里的工作分辨率（0 = 不强制）。相机模式把它设给采集端。
    // 注意：K 缩放的**基准**是标定文件自己记录的分辨率（image_width/height），
    // 本字段只在旧格式标定文件没有记录时兜底 —— 见 worker start() 里的 baseW/baseH。
    int camWidth = 0;
    int camHeight = 0;

    std::map<int, TagConfig> tagConfigs;
    FilterConfig filterConfig;
    std::string csvOutputPath;

    std::string serialPort = "auto";
    int serialBaud = 115200;
    bool enableSerial = false;     // safety: default no TX
    bool enableCsv    = true;      // record CSV log

    // Detection params
    double quadDecimate = 1.0;
    int    nThreads     = 2;
    int    refineEdges  = 1;
};

// ─── Lightweight status for UI updates ─────────────────────────────

struct DetectionStatus
{
    enum State { Idle, OK, Predicting, Lost };

    // Serial link lifecycle (richer than the legacy bool below).
    enum LinkState { LinkIdle, LinkConnecting, LinkConnected, LinkFailed };

    State state = Idle;
    double fps = 0.0;
    double procMs = 0.0;   // 单帧**处理**耗时(ms，不含等帧)，每秒平均。
                           // 与定时器间隔一起决定实际帧率：见 processNextFrame 的推导
    double distance = 0.0;
    int tagCount = 0;
    int tagTotal = 0;
    double tagMaxRpe = 0.0;
    int    confidence = 0;  // 0–100
    std::string serialPort;
    int txHz = 0;   // 实测下行帧率(帧/s)：transmitter 每秒结算真写上线上的协议帧数

    // Serial link feedback (worker auto-retry state machine).
    LinkState serialState = LinkIdle;
    std::string serialReason;   // 中文失败原因 (empty when healthy/idle)
    int  serialRetryAttempt = 0;
    bool serialRetrying = false;
    // **本次运行**是否启用串口（= worker 启动时的快照；False 时 LinkIdle）。
    // 「启用飞控下行」（参数页）只在 idle 时可改、且运行中锁定，故这个快照与 GUI 侧
    // 不会在运行中不一致 —— 保留它只为让状态栏按"实际生效的"显示。
    bool serialEnabled = false;

    // 采集源显示：camera "CAM 0 · 1280×720" / video "VIDEO · …"
    std::string camInfo;
    // 单帧处理耗时的分项明细（每秒刷新，几段各占多少 ms）——诊断帧率瓶颈用
    std::string procDetail;
};

// 融合位姿的一次性分解结果：同一帧内 显示/CSV/制导/快照 共享，避免各消费点
// 重复 decompose + 欧拉换算。语义保持现状：R/t_cam/q/euler_deg 为相机系，
// pos_body 为其 FRD 轴置换；姿态角为相机系欧拉(度)，勿在此重新解释为机体欧拉。
// 例外是 yaw_board_deg —— 它是真正的「机体相对板航向」，单独由 R 直接算出
// （见 coordinate.h::board_relative_yaw_deg），不走相机系欧拉那套。
struct DecomposedPose {
    bool     ok = false;
    cv::Mat  R;          // 相机系旋转 3×3
    cv::Vec3d t_cam;     // 相机系平移
    cv::Vec4d q;         // 相机系四元数
    cv::Vec3d euler_deg; // 相机系 RPY (度，现状语义)
    cv::Vec3d pos_body;  // FRD 平移 (X前 Y右 Z下)
    double   yaw_board_deg = 0.0;  // 机体相对板的航向 (°)，机头正对板心=0
};

// ─── The Worker ────────────────────────────────────────────────────

class DetectionWorker : public QObject
{
    Q_OBJECT
public:
    explicit DetectionWorker(QObject* parent = nullptr);
    ~DetectionWorker() override;

    // 显示侧消费完一帧后回调，解除 frameReady 的在途标志（背压，见发射处注释）。
    // 直接写 atomic，可从 GUI 线程安全调用。
    void frameAcknowledged() { frameInFlight_.store(false); }
    // GUI 消费完数据与状态后解除在途标志，避免慢绘制时排队堆积旧状态。
    void uiUpdateAcknowledged() { uiUpdateInFlight_.store(false); }

public slots:
    void start(const DetectionConfig& config);
    void stop();
    void updateFilterConfig(const FilterConfig& fc);

signals:
    void frameReady(const QImage& frame);
    void uiFrameReady(const DetectionSnapshot& snapshot, const DetectionStatus& status);
    void statusChanged(const DetectionStatus& status);
    void errorOccurred(const QString& message);
    // Serial monitor traffic (follow-detection mode): hex of the last TX
    // MSG_GUIDANCE_TARGET frame + raw RX bytes accumulated since the previous emit.
    void serialTraffic(const QString& txHex, const QString& rxText);

private:
    void processNextFrame();
    void cleanup();
    void resetTemporalState();   // 视频回绕/循环时复位滤波/PID/时序状态
    void startSerialRetryTimer();
    void applyLinkState(DetectionStatus& s);
    DetectionSnapshot buildSnapshot(const std::vector<TagPose>& poses, const FusedPose& fused,
                                    const DecomposedPose* pose = nullptr,
                                    const PidGuidance::Output* pid = nullptr,
                                    const cv::Vec3d& velBody = cv::Vec3d(0, 0, 0)) const;
    QImage matToQImage(const cv::Mat& mat);

private slots:
    void onSerialRetryTimeout();
    void pollSerial();

private:
    // ── Detection state ──
    apriltag_detector_t* td_ = nullptr;
    apriltag_family_t*   tf_ = nullptr;
    cv::Mat K_, D_;
    std::map<int, TagConfig> tagConfigs_;
    FilterConfig filterConfig_;
    std::unique_ptr<FusionPipeline> fusionPipeline_;
    FusedPose fusedPrev_;
    int roiFfCounter_ = 0;
    double maxTagSize_ = 0.01;  // overwritten in start() from tag config

    // ── Capture ──
    std::unique_ptr<CaptureThread> captureThreadA_;
    std::unique_ptr<cv::VideoCapture> videoCapture_;
    bool isVideoMode_ = false;
    double videoFps_ = 30.0;
    cv::Mat frameA_;
    int subIdA_ = 0;
    int frameId_ = 0;
    // 采集源信息（每次 start 填充）：camInfoBase_ 是静态部分（源/实际分辨率/后端名），
    // camInfo_ 在其后追加每秒刷新的采集帧率 —— 检测帧率 ≤ min(采集帧率, 处理能力)，
    // 两者一对照就知道瓶颈在采集链路还是在检测/显示。
    std::string camInfoBase_;
    std::string camInfo_;
    std::string cameraStartupLogPath_;
    bool cameraFirstFrameLogged_ = false;

    // ── Timing ──
    std::chrono::steady_clock::time_point t0_;
    QTimer* processTimer_ = nullptr;

    // ── Logging & Transmission ──
    CsvLogger framesLogger_;   // frames_*.csv：每处理帧一行（含丢失/外推/回中）
    CsvLogger tagsLogger_;     // tags_*.csv：每检测到标签一行（含被拒）
    bool csvErrorReported_ = false;
    FixedRateTransmitter* transmitter_ = nullptr;
    std::string serialPort_ = "auto";
    int serialBaud_ = 115200;
    bool enableSerial_ = false;
    QTimer* serialRetryTimer_ = nullptr;   // auto-retry on failed open / dropped link
    QTimer* serialPollTimer_ = nullptr;    // 状态/RX 刷新不依赖摄像头出帧
    int serialRetryAttempt_ = 0;
    bool serialWasConnected_ = false;

    // ── 视觉制导（roll/pitch 目标角 + yaw 目标角速度下行）──
    PidGuidance pidGuidance_;
    AttitudeTarget lastTarget_;            // 最近一次下发的三轴制导目标
    uint64_t guidanceSession_ = 0;
    uint16_t guidanceSeq_ = 0;             // v2 指令序号：每条新指令 +1
    int64_t lastSrcMs_ = -1;               // 上一帧的**源时间**(ms)：相机=采集时刻、
                                           // 视频=POS_MSEC。用于按真实帧间隔算 dt
                                           // （比"检测结束时刻"更接近曝光）。-1=尚无。
    int64_t lastDisplayMs_ = 0;            // 上一显示帧时刻 (ms)：显示侧独立限流用
    // 制导是否已经介入过：首次锁定前不发任何目标帧（保持原行为）。否则一旦打开
    // PID 而还没看到标签，回中分支会每帧下发 "valid=1, 角度=0"，等于告诉飞控
    // 「权威指令：回水平」，而实际什么都不知道。
    bool guidanceEngaged_ = false;

    // ── 定点量测下行（MSG_POSE_FEEDBACK）──
    // 与制导完全独立：这里 PC 是传感器，位置环由飞控自己闭。
    // lastPose_ 保留最近一帧的**原始**数值与时间戳：视觉丢失时以 valid=0 重发
    // 它，飞控由此得知「航向/位置最后一次可信是 T 时刻的什么值」，比静默断流
    // 更有信息量。时间戳不刷新 —— 那正是量测年龄的来源。
    PoseFeedback lastPose_;
    bool poseEngaged_ = false;   // 首次锁定前不发量测帧（同 guidanceEngaged_ 的道理）

    // ── Thread safety ──
    std::atomic<bool> running_{false};
    bool stoppedNotified_ = true; // 每会话只发布一次停止确认。
    // 上一帧是否仍未被显示侧消费（跨线程背压）
    std::atomic<bool> frameInFlight_{false};
    std::atomic<bool> uiUpdateInFlight_{false};
    // 只在 worker 线程内读写（对外一律走 statusChanged 信号），故无需加锁
    DetectionStatus currentStatus_;

    // ── FPS stats ──
    std::chrono::steady_clock::time_point lastFpsTime_;
    int frameCount_ = 0;
    double currentFps_ = 0.0;
    // 单帧处理耗时统计（每秒结算一次）
    double procAccMs_ = 0.0;
    int    procFrames_ = 0;
    double procMsAvg_ = 0.0;
    // 处理耗时的**分项**累加（ms）：定位"处理 n ms"到底花在哪一段。
    // 每秒结算成 procDetail_（字符串）→ 系统栏 LAT 的 tooltip。
    enum ProcStage { PS_GRAY, PS_DETECT, PS_ESTIMATE, PS_FUSE,
                     PS_CTRL, PS_CSV, PS_EMIT, PS_N };
    double stageAcc_[PS_N] = {};
    std::string procDetail_;
};

Q_DECLARE_METATYPE(DetectionConfig)
