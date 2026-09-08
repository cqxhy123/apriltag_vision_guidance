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
struct PidConfig {
    bool   enabled = false;        // 总开关：false 时不发目标姿态帧
    double standoff_m = 1.5;       // D：期望悬停距离 (m)
    double deadband_m = 0.02;      // roll/pitch 位置误差死区 (m)，中心附近停调防抖
    PidTuning roll;                // 输入 py → 目标横滚
    PidTuning pitch;               // 输入 (px−D) → 目标俯仰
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
};
