#pragma once

#include "types.h"
#include "quaternion.h"

FusedPose fuse_poses(const std::vector<TagPose>& poses);

struct EwmaFilter {
    cv::Vec3d t_prev     = {0,0,0};   // smoothed position (previous frame)
    cv::Vec4d q_prev     = {1,0,0,0}; // smoothed orientation (previous frame)
    cv::Vec3d t_raw_prev = {0,0,0};   // raw position (previous frame, for velocity)
    cv::Vec3d vel_sm     = {0,0,0};   // smoothed velocity (m/s, frame-rate normalized)
    bool  initialized    = false;
    int   lost_count     = 0;
    int   warmup         = 0;
    int   predict_count  = 0;
    cv::Vec3d t_delta    = {0,0,0};   // last position delta (for transmitter extrapolation)
    FilterConfig fc;

    EwmaFilter(const FilterConfig& cfg) : fc(cfg) {}

    FusedPose apply(const FusedPose& cur);
};
