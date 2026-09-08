#include "fusion_pipeline.h"

FusionPipeline::FusionPipeline(const FilterConfig& fc)
    : filter_(std::make_unique<EwmaFilter>(fc))
{
}

FusedPose FusionPipeline::process(const std::vector<TagPose>& poses)
{
    FusedPose fused = fuse_poses(poses);
    if (filter_)
        fused = filter_->apply(fused);
    return fused;
}

void FusionPipeline::updateConfig(const FilterConfig& fc)
{
    if (filter_)
        filter_->fc = fc;
}
