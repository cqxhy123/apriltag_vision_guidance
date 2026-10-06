#pragma once

#include "types.h"
#include "fusion.h"

#include <memory>

/// Wraps multi-tag fusion + EWMA temporal filtering into a single step.
/// Extracted from DetectionWorker to enable independent testing.
///
/// Usage:
///   FusionPipeline pipe(filterConfig);
///   FusedPose result = pipe.process(poses, dt_s);
///   pipe.updateConfig(newConfig);
class FusionPipeline {
public:
    explicit FusionPipeline(const FilterConfig& fc);

    /// Fuse multiple tag poses (area-weighted + MAD outlier rejection),
    /// then apply EWMA temporal filter (adaptive alpha, velocity estimation,
    /// drop-out prediction).
    /// @param dt_s 距上一处理帧的真实时间间隔 (s)，供速度差分与外推使用。
    /// @return Filtered FusedPose; may be marked `predicted` if tracking was
    ///         briefly lost and the filter is extrapolating.
    FusedPose process(const std::vector<TagPose>& poses, double dt_s);

    /// 只跑时序滤波（EWMA）—— 输入已融合好的 FusedPose，输出滤波后位姿。
    /// 供需要自行选择融合方式（如联合角点 PnP，第二批）的调用方使用。
    FusedPose applyFilter(const FusedPose& raw, double dt_s);

    /// Update filter parameters at runtime (e.g. from GUI panel).
    void updateConfig(const FilterConfig& fc);

    /// 清空全部时序状态（位置/速度/丢失计数/准入/外推）—— 用于视频循环回放时，
    /// 源时间回绕必须同步复位滤波，否则跨回绕差分出垃圾速度。
    void reset();

private:
    FilterConfig fc_;
    std::unique_ptr<EwmaFilter> filter_;
};
