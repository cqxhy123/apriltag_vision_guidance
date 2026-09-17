#pragma once

#include <opencv2/core.hpp>
#include <vector>
#include <string>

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
};

struct FusedPose {
    cv::Mat T_pltf_in_cam;
    double distance;
    double total_area;
    int    tag_count;
    bool   valid;
    bool   predicted = false;
    // 平台相对相机的速度，**相机系** (X右/Y下/Z前)，单位 **m/帧**（不是 m/s）。
    // 除以帧间隔才是 m/s。丢标外推期间保持最后一次有效值。
    cv::Vec3d vel_cam_per_frame = {0.0, 0.0, 0.0};
};


struct PidTuning {
    double kp = 0.0;
    double ki = 0.0;
    double kd = 0.0;
    double out_limit_deg = 45.0;   // 该通道输出目标角限幅 (°)
};

// 制导 PID 配置：把「平台相对位置偏差」映射为「目标姿态角」下行给飞控。
// 竖直板几何：机体 FRD x前(y板航程) y右 z下；pitch←(px−D) 保持距离，
// roll←py 横向对中；yaw 通道默认 Kp=0（现场按平台偏航基准标定后启用）。
//
// 位置 → 姿态 → 横向加速度 → 位置 是双积分器；纯 P 闭双积分器无阻尼、必振荡。
// 故每通道 D 项吃**实测相对速度**（px/py 的导数），提供阻尼。无人为死区：
// 中心附近的抖动由 D 项抑制，加死区只会制造极限环并牺牲定位精度。
struct PidConfig {
    bool   enabled = false;        // 总开关：false 时不发目标姿态帧
    double standoff_m = 1.5;       // D：期望悬停距离 (m)
    double fade_deg_per_s = 30.0;  // 视觉丢失时目标角每秒回中速率 (°/s)
    double vel_limit_mps = 3.0;    // 送入 D 项的速度幅值上限 (m/s)，防离群尖峰
    PidTuning roll;                // 输入 py → 目标横滚（D 项吃 vy）
    PidTuning pitch;               // 输入 (px−D) → 目标俯仰（D 项吃 vx）
    PidTuning yaw;                 // 输入 平台相对偏航 → 目标偏航（对齐机头）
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

    // 速度平滑系数。速度是**原始位置**的差分（σ ≈ √2·σ_pos），噪声大，
    // 而位置 alpha 那套滤波对速度不适用（差分已平滑位置会造成双重滞后）。
    // 调大：跟得快、噪声大（喂给制导 D 项会被噪声驱动）；调小：平滑但滞后。
    // 该值同时决定丢失外推的位移增量，调小会让外推更保守。
    double vel_alpha  = 0.35;

    // 定点量测下行开关（MSG_POSE_FEEDBACK，30B）：开启后把位姿当**量测**发给
    // 飞控，由其自身估计器融合，用于定点自稳定模式补 IMU/GPS 漂移。
    // 与 pid.enabled 完全独立 —— 那是把位姿当**指令**（PC 闭位置环）发给飞控，
    // 两者语义与帧都不同，可同时开（PC 端无模式概念，两帧都发，FC 按模式订阅）。
    bool pose_feedback_enabled = false;

    PidConfig pid;   // 视觉制导 PID（目标姿态角），热更新
};

struct PoseData {
    int64_t   timestamp_ms;
    int       frame_id;
    int       tag_id;
    cv::Vec3d t;
    cv::Vec4d q;
    cv::Vec3d euler_deg;
    double    area_px;
    cv::Vec3d fused_t;
    cv::Vec4d fused_q;
    cv::Vec3d fused_euler_deg;
    int       total_tags;
    double    total_area;
    double    fused_distance;
    cv::Vec3d fused_vel_mps;    // 融合相对速度，机体 FRD (m/s)
    cv::Vec3d pid_target_deg;   // 制导输出目标姿态角 (roll/pitch/yaw, °)
};
