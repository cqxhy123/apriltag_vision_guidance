#pragma once

#include "types.h"
#include "quaternion.h"

#include <map>

/// 逐标签面积加权融合 + 平移范数 MAD（**回退路径**）：单标签、`joint_pnp_enabled=0`
/// 或联合解失败时使用。多标签主路径见 `fuse_poses_joint`。
FusedPose fuse_poses(const std::vector<TagPose>& poses);

/// 联合角点 PnP（第二批）：把所有已通过 RPE 的已知标签的角点汇总到平台系，
/// 一次 `solvePnPGeneric(..., SOLVEPNP_IPPE)` 解出平台位姿；用重投影误差 + 与
/// `prev_q` 的时序一致性在两候选解间选择，再按各标签 RMS 残差做 MAD 剔离群并重解。
/// 复用了检测端已精化的角点（`TagPose::corners`）与 `TagConfig::T_platform_in_tag`。
///
/// @param prev_q    上一帧（融合后）平台姿态，用于候选解破平与 R 跳变门
/// @param have_prev `prev_q` 是否有效
/// @param fc        取 `joint_solve_eps_px` / `r_jump_max_deg`
/// @return 成功时 `valid=true`、`T_pltf_in_cam` 为联合解、`rejected_ids` 为被剔标签；
///         候选为空 / 内点 <2 / R 跳变门判无效时 `valid=false`（调用方回退 `fuse_poses`）。
FusedPose fuse_poses_joint(const std::vector<TagPose>& poses,
                           const std::map<int, TagConfig>& tagConfigs,
                           const cv::Mat& K,
                           const cv::Mat& D,
                           const cv::Vec4d& prev_q,
                           bool have_prev,
                           const FilterConfig& fc);

struct EwmaFilter {
    cv::Vec3d t_prev     = {0,0,0};   // smoothed position (previous frame), 相机系
    cv::Vec4d q_prev     = {1,0,0,0}; // smoothed orientation (previous frame), 相机系
    cv::Vec3d p_board_prev = {0,0,0}; // 上一有效量测的「相机在板系位置」p = −Rᵀt（板系, m）
    cv::Vec3d vel_board_sm = {0,0,0}; // 平滑速度, 板系, **m/s**
    cv::Vec3d vel_cam_sm   = {0,0,0}; // 同一速度转相机系 (m/s)，供创新门外推用
    bool  initialized    = false;
    int   lost_count     = 0;
    int   warmup         = 0;
    int   predict_count  = 0;
    int   reacquire_count= 0;         // 长丢失后连续通过创新门的帧数（准入用）
    double dt_accum      = 0.0;       // 自上一有效量测起的**累计真实时间** (s)
    double predict_elapsed_s = 0.0; // 自最后有效帧起的真实外推时间
    FilterConfig fc;

    EwmaFilter(const FilterConfig& cfg) : fc(cfg) {}

    /// @param cur  本帧融合位姿（fuse_poses 输出）
    /// @param dt_s 距上一处理帧的真实时间间隔 (s)；用于按累计真实时间差分求速度、
    ///             创新门及按累计时间外推。
    FusedPose apply(const FusedPose& cur, double dt_s);
};
