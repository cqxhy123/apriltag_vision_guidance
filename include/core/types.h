#pragma once

#include <opencv2/core.hpp>
#include <vector>
#include <string>
#include <cstdint>

struct TagConfig {
    int    id;
    double tag_size;
    double x, y, z;
    double roll;
    double pitch;
    double yaw;

    cv::Mat T_platform_in_tag;
};

struct TagPose {
    int    id;
    double area_px;
    double rpe = 0.0;
    cv::Mat T_tag_in_cam;
    cv::Mat T_pltf_in_cam;
    cv::Vec3d rvec;
    cv::Vec3d tvec;
    cv::Mat R_tag_in_cam;
    // 亚像素精化后的 4 角点，全图像素坐标，顺序 (x0,y0,x1,y1,x2,y2,x3,y3)。
    // 仅用于日志（离线可用角点重跑 PnP），不参与融合/制导。
    float  corners[8] = {0};
};

// 被拒标签（未知 ID / RPE 超限），仅供日志记录 —— 不进入融合。
struct TagReject {
    int    id;
    double area_px = 0.0;
    double rpe = 0.0;
    int    reason = 0;              // 1=未知ID, 2=RPE超限
    float  corners[8] = {0};
    bool   has_pose = false;        // 未知ID没有标签尺寸 → 未解位姿
    cv::Vec3d tvec = {0, 0, 0};     // 相机系
    cv::Vec4d q = {1, 0, 0, 0};
};

struct FusedPose {
    cv::Mat T_pltf_in_cam;
    double distance;
    double total_area;
    int    tag_count;
    bool   valid;
    bool   predicted = false;
    // 平台相对相机的平动速度，**板坐标系**（=平台系，x右 y上 z指向相机），单位 **m/s**。
    // 由「相机在板系的位置」p = −Rᵀt 的**负导数**（=dp/dt 反号）在相邻**有效**量测间
    // 按**累计真实时间**差分而来 —— 在固定板系里差分，相机自身转动不会混成虚假平动。
    // 制导使用前必须用当前姿态 R 转到相机系、再 camera_to_body_frd() 置换到机体 FRD。
    // 丢标外推期间保持最后一次有效值。
    cv::Vec3d vel_board_mps = {0.0, 0.0, 0.0};

    // 滤波前（IPPE+融合，未经 EWMA）的相机系位姿。外推帧没有真实量测 ⇒ has_raw=false。
    cv::Vec3d raw_t = {0, 0, 0};
    cv::Vec4d raw_q = {1, 0, 0, 0};
    bool   has_raw = false;
    // 本轮被 MAD 空间离群拒剔除的标签 id（仅 ≥3 标签时非空）。供日志标 status。
    std::vector<int> rejected_ids;
    // 时序滤波状态（供日志）：warmup=重捕渐升剩余帧数，lost_count=当前连续丢失帧数。
    int    warmup = 0;
    int    lost_count = 0;
    // 重捕准入（第一批 C）：长丢失后连续通过创新门的帧数不足 reacquire_n 时为真。
    bool   reacquiring = false;
    // 本帧量测被创新门拒绝（返回的是外推帧或无效帧，不是该量测本身）。
    bool   gated = false;
    // 联合解**质量拒绝**（如两候选解都与上帧姿态夹角超限）：量测存在但被判定不可信。
    // 与"解不出"（valid=false 且 quality_reject=false）区分：前者交由丢失处理、
    // **不得回退**旧融合路径，否则异常量测会重新进管线。
    bool   quality_reject = false;
};


struct PidTuning {
    double kp = 0.0;
    double ki = 0.0;
    double kd = 0.0;
    // roll/pitch 输出单位为 °；yaw 输出单位为 °/s。
    double out_limit = 45.0;
};

// 制导 PID 配置：位置误差映射为 roll/pitch 目标姿态角，航向误差映射为
// yaw 目标角速率（飞控再积分成连续目标航向）。
// 竖直板几何：机体 FRD x前(y板航程) y右 z下；pitch←(px−D) 保持距离，
// roll←py 横向对中；yaw 通道默认 Kp=0（现场按平台偏航基准标定后启用）。
//
// 位置 → 姿态 → 横向加速度 → 位置 是双积分器；纯 P 闭双积分器无阻尼、必振荡。
// 故每通道 D 项吃**实测相对平动速度**（板系差分得到、转到机体 FRD），提供阻尼。无人为死区：
// 中心附近的抖动由 D 项抑制，加死区只会制造极限环并牺牲定位精度。
struct PidConfig {
    bool   enabled = false;        // 总开关：false 时不发目标姿态帧
    double standoff_m = 1.5;       // D：期望悬停距离 (m)
    double fade_deg_per_s = 30.0;  // 视觉丢失时目标角每秒回中速率 (°/s)
    double vel_limit_mps = 3.0;    // 送入 D 项的速度幅值上限 (m/s)，防离群尖峰
    // 制导闸门：参与融合的内点标签数下限。只测到 1–2 个标签时没有交叉校验，
    // 反光/强光/部分遮挡造成的单标签误检会直接变成指令 ⇒ 低于此值按视觉丢失处理
    // （走回中斜坡），但显示/CSV 仍照常记录。取 3 与融合里 MAD 离群拒的启动门槛
    // 一致（<3 个标签时 MAD 不启动）；取 1 等价于关闭本闸门。
    int    min_tags = 3;
    PidTuning roll;                // 输入 py → 目标横滚（D 项吃 vy）
    PidTuning pitch;               // 输入 (px−D) → 目标俯仰（D 项吃 vx）
    PidTuning yaw;                 // 输入 平台相对偏航(°) → 目标偏航角速率(°/s)
};

struct FilterConfig {
    double alpha_min  = 0.10;
    double alpha_max  = 0.55;
    double ref_area   = 5000.0;
    int    reset_n    = 10;
    int    warmup_n   = 8;
    double max_rpe    = 3.0;
    double roi_margin = 0.3;
    int    roi_full_frame_interval = 30;

    // 速度平滑系数。速度是**原始板系位置**的差分（σ ≈ √2·σ_pos），噪声大，
    // 而位置 alpha 那套滤波对速度不适用（差分已平滑位置会造成双重滞后）。
    // 调大：跟得快、噪声大（喂给制导 D 项会被噪声驱动）；调小：平滑但滞后。
    // 该值同时决定丢失外推的位移增量，调小会让外推更保守。
    double vel_alpha  = 0.35;

    // ── 跨帧位置创新门 + 重捕准入（第一批 C）───────────────────────────────
    // 创新门：把融合位姿与「按上一速度外推的预测位置」比较，偏差超过
    //   gate_slack_m + gate_k·|vel|·Δt
    // 就判为异常位姿、**在时序滤波与速度更新之前**拒绝（既不更新位置/速度/
    // p_board_prev，也不喂 PID），按丢失处理（短线走外推）。阈值对速度与丢失
    // 时长自适应 —— 真实快速运动不会因此被锁死。gate_enabled=0 关闭本门。
    bool   gate_enabled = true;
    double gate_slack_m = 0.5;   // 门的基础余量 (m)
    double gate_k       = 3.0;   // 速度自适应系数（×|vel|×Δt）
    // 长丢失（lost_count ≥ reset_n）后的**重捕准入**：需连续 reacquire_n 帧通过
    // 创新门才恢复制导；未满期间 reacquiring=1、制导按丢失处理（回中）。
    int    reacquire_n  = 3;

    // ── 联合角点 PnP（第二批）─────────────────────────────────────────────
    // 多标签时把所有标签的角点**联合**解平台位姿（solvePnPGeneric + 平面 IPPE），
    // 处理 IPPE 双解歧义并做残差剔离群；单标签/关闭/失败时回退逐标签面积加权。
    bool   joint_pnp_enabled  = true;
    double joint_solve_eps_px = 0.5;   // 两候选解重投影误差差 ≤ 此值 → 按“与上帧 R 最近”破平
    double r_jump_max_deg     = 35.0;  // 选定解 R 与上帧 R 夹角超此值 → 视为可疑（平面翻转）

    // 定点量测下行开关（MSG_POSE_FEEDBACK，30B）：开启后把位姿当**量测**发给
    // 飞控，由其自身估计器融合，用于定点自稳定模式补 IMU/GPS 漂移。
    // 与 pid.enabled 完全独立 —— 那是把位姿当**指令**（PC 闭位置环）发给飞控，
    // 两者语义与帧都不同，可同时开（PC 端无模式概念，两帧都发，FC 按模式订阅）。
    bool pose_feedback_enabled = false;

    // 指令帧版本（0x02 v1 / 0x04 v2 / 0x05 v3）。默认发 v3；飞控未升级
    // 时会静默丢弃 v2 → 制导失效，此时关掉本项回退旧帧。与 pid.enabled 独立。
    bool guidance_v2_enabled = true;
    bool guidance_v3_enabled = true; // 新版会话指令 0x05 优先于 v2

    PidConfig pid;   // 视觉制导 PID（目标姿态角），热更新
};

// ── CSV 日志（第一批 A：逐帧完整记录）─────────────────────────────────────
// frames_*.csv 每处理帧一行；tags_*.csv 每检测到的标签一行（含被拒）。
// 用 frame_id 关联。列义/坐标系/单位见 csv_logger.h 的 format_*_row。

// 帧级拒绝码：**只表达"量测为何不可用"**（制导输出状态另有各 bool 列：predicted/fading/
// reacquiring；发送结果另有 tx_ok —— 不再把三件事塞进一个码）。
enum FrameRejectCode {
    REJ_NONE          = 0,   // 正常：位姿可用且通过制导闸门
    REJ_NO_DETECTIONS = 1,   // 本帧没检测到任何标签
    REJ_BELOW_MIN_TAGS= 2,   // 检测到标签但内点数 < pid.min_tags
    REJ_NONFINITE     = 3,   // 位姿/速度含 NaN/Inf
    REJ_POSE_UNUSABLE = 4,   // 融合位姿不可用（如矩阵形状异常）
    REJ_GATE          = 5,   // 量测被跨帧位置创新门拒（本帧为外推/无效）
    REJ_QUALITY       = 6,   // 联合解质量拒绝（旋转门），本帧为外推/无效
};

struct FrameLog {
    int64_t   timestamp_ms = 0;   // 主机 steady_clock 相对 t0 的毫秒
    int       frame_id = 0;
    double    dt_ms = 0.0;        // 距上一帧的**源时间**间隔（相机采集时刻/视频 POS_MSEC）
    bool      pose_ok = false;          // fused.valid && 矩阵可用
    bool      predicted = false;        // 外推帧
    bool      fading = false;           // 丢失回中帧（指令按速率归零）
    bool      guidance_tag_ok = false;  // 通过 pid.min_tags 制导闸门（且不在重捕准入）
    bool      reacquiring = false;      // 重捕准入中（制导按丢失回中）
    int       reject_code = REJ_NONE;   // 仅"量测为何不可用"（输出状态见上列）
    int       tags_detected = 0;        // 本帧检测到的标签总数（含被拒）
    int       tags_inliers = 0;         // 通过融合内点（= fused.tag_count）
    double    total_area = 0.0;
    int       warmup = 0;               // 重捕渐升剩余帧数
    int       lost_count = 0;           // 当前连续丢失帧数

    bool      has_raw = false;          // 滤波前融合位姿是否有效
    cv::Vec3d raw_t = {0, 0, 0};        // 相机系 m
    cv::Vec4d raw_q = {1, 0, 0, 0};     // 相机系

    bool      has_fused = false;        // 滤波后位姿是否有效
    cv::Vec3d fused_t = {0, 0, 0};      // 相机系 m
    cv::Vec4d fused_q = {1, 0, 0, 0};   // 相机系
    cv::Vec3d fused_euler_deg = {0, 0, 0};
    double    fused_yaw_board_deg = 0.0;
    double    fused_distance_m = 0.0;

    cv::Vec3d vel_cam = {0, 0, 0};      // 相机系 m/s（板系速度经 R 转到相机系）
    cv::Vec3d vel_body = {0, 0, 0};     // 机体系 m/s（由 vel_cam 置换而来，钳位前）
    bool      vel_clamped = false;

    bool      pid_enabled = false;
    cv::Vec3d pid_target = {0, 0, 0}; // roll/pitch(°), yaw_rate(°/s)

    bool      send_guidance = false;    // 本帧是否提交指令给发送线程；实际写入看 tx_ok
    cv::Vec3d send_guidance_cmd = {0, 0, 0}; // roll/pitch(°), yaw_rate(°/s)
    int       send_flags = 0;           // bit0 可用 / bit1 外推 / bit2 回中
    int       send_seq = -1;            // 本帧提交的指令序号（PC 侧计数器；无提交=-1）
    bool      send_pose = false;        // 本帧是否提交 0x03 给发送线程
    int       send_pose_flags = 0;
    // 消费到的新指令帧写入结果，按 seq 关联、异步延后。发送线程快于检测线程时
    // 仅保留最新结果；同一结果不会在多行重复。`tx_ok`：-1 无新结果 / 0 失败 / 1 成功。
    int       tx_seq = -1;
    int       tx_ok = -1;
    uint64_t  guidance_session = 0; // 日志内 seq 的会话域；0表示兼容格式
};

// 标签级状态：见 FrameLog 表头。
enum TagLogStatus {
    TAG_ACCEPT  = 0,   // 参与融合
    TAG_UNKNOWN = 1,   // ID 不在 tag_config 布局里
    TAG_RPE     = 2,   // 重投影误差超限
    TAG_MAD     = 3,   // 融合 MAD 空间离群拒剔除
};

struct TagLog {
    int64_t   timestamp_ms = 0;
    int       frame_id = 0;
    int       tag_id = 0;
    double    area_px = 0.0;
    double    rpe = 0.0;
    int       status = TAG_ACCEPT;
    float     corners[8] = {0};   // 全图像素
    bool      has_pose = false;   // 未知 ID 无标签尺寸 ⇒ 未解位姿
    cv::Vec3d tvec = {0, 0, 0};   // 相机系 m
    cv::Vec4d q = {1, 0, 0, 0};   // 相机系
};
