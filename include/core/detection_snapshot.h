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
    int64_t timestamp_ms = 0;
    int    tag_count = 0;
    double fps = 0.0;

    double fused_distance_m = 0.0;
    double fused_total_area_px = 0.0;
    double fused_x_m = 0.0, fused_y_m = 0.0, fused_z_m = 0.0;
    double fused_roll_deg = 0.0, fused_pitch_deg = 0.0, fused_yaw_deg = 0.0;
    bool   fused_valid = false;
    bool   fused_predicted = false;

    std::vector<TagSnapshot> tags;

    // Raw R matrix from T_pltf_in_cam (platform→camera), 3×3 row-major.
    // Used for camera position (-Rᵀ·t) and frustum orientation (Rᵀ·cam_axis).
    double camR00=1, camR01=0, camR02=0;
    double camR10=0, camR11=1, camR12=0;
    double camR20=0, camR21=0, camR22=1;
};
