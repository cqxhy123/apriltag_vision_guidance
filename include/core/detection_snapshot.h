#pragma once

#include <vector>
#include <cstdint>

struct TagSnapshot {
    int    id = 0;
    double area_px = 0.0;
    double distance_m = 0.0;
    double rpe = 0.0;
    double x_m = 0.0, y_m = 0.0, z_m = 0.0;
    double roll_deg = 0.0, pitch_deg = 0.0, yaw_deg = 0.0;
};

struct DetectionSnapshot {
    int    tag_count = 0;
    double fps = 0.0;

    double fused_distance_m = 0.0;
    double fused_x_m = 0.0, fused_y_m = 0.0, fused_z_m = 0.0;
    double fused_roll_deg = 0.0, fused_pitch_deg = 0.0, fused_yaw_deg = 0.0;
    // **真航向**：机体相对标签板的偏航(°)，机头正对板心=0。与上面 fused_yaw_deg
    // 不是同一个量 —— 后者是相机系 ZYX 欧拉的第三个角，物理上是横滚（相机 Z 即
    // 光学轴即机体前向）。见 coordinate.h::board_relative_yaw_deg。
    double fused_yaw_board_deg = 0.0;
    // 融合相对速度（机体 FRD, m/s）。只有 vx/vy 有消费方
    // （config/flight_channels.txt 的 vx/vy 通道）；vz 目前无人读，故不留字段。
    double fused_vx_mps = 0.0, fused_vy_mps = 0.0;
    bool   fused_valid = false;
    bool   fused_predicted = false;

    // 制导输出的目标姿态角。pid_valid = 本帧 PID 真的跑过（总开关打开且已介入）；
    // 视觉丢失回中期间也为真 —— 那时数值正在按速率归零，看到它才知道指令在动。
    double pid_roll_deg = 0.0, pid_pitch_deg = 0.0, pid_yaw_deg = 0.0;
    bool   pid_valid = false;

    std::vector<TagSnapshot> tags;

    // Raw R matrix from T_pltf_in_cam (platform→camera), 3×3 row-major.
    // Used for camera position (-Rᵀ·t) and frustum orientation (Rᵀ·cam_axis).
    double camR00=1, camR01=0, camR02=0;
    double camR10=0, camR11=1, camR12=0;
    double camR20=0, camR21=0, camR22=1;
};
