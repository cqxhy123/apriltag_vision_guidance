#pragma once

#include "types.h"
#include "fusion.h"

#include <memory>

/// Wraps multi-tag fusion + EWMA temporal filtering into a single step.
/// Extracted from DetectionWorker to enable independent testing.
///
/// Usage:
///   FusionPipeline pipe(filterConfig);
///   FusedPose result = pipe.process(poses);
///   pipe.updateConfig(newConfig);
class FusionPipeline {
public:
    explicit FusionPipeline(const FilterConfig& fc);

    /// Fuse multiple tag poses (area-weighted + MAD outlier rejection),
    /// then apply EWMA temporal filter (adaptive alpha, velocity estimation,
    /// drop-out prediction).
    /// @return Filtered FusedPose; may be marked `predicted` if tracking was
    ///         briefly lost and the filter is extrapolating.
    FusedPose process(const std::vector<TagPose>& poses);

    /// Update filter parameters at runtime (e.g. from GUI panel).
    void updateConfig(const FilterConfig& fc);

private:
    std::unique_ptr<EwmaFilter> filter_;
};
