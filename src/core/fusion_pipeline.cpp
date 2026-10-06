#include "fusion_pipeline.h"

FusionPipeline::FusionPipeline(const FilterConfig& fc)
    : fc_(fc), filter_(std::make_unique<EwmaFilter>(fc))
{
}

void FusionPipeline::reset()
{
    // 重建滤波器 = 清空全部时序状态（位置/速度/丢失计数/准入/外推）。
    // 用于视频循环回放：源时间回绕时必须把滤波状态一起复位，否则跨回绕差分出垃圾速度。
    filter_ = std::make_unique<EwmaFilter>(fc_);
}

FusedPose FusionPipeline::process(const std::vector<TagPose>& poses, double dt_s)
{
    return applyFilter(fuse_poses(poses), dt_s);
}

FusedPose FusionPipeline::applyFilter(const FusedPose& raw, double dt_s)
{
    if (filter_)
        return filter_->apply(raw, dt_s);
    return raw;
}

void FusionPipeline::updateConfig(const FilterConfig& fc)
{
    fc_ = fc;
    if (filter_)
        filter_->fc = fc;
}
