#pragma once

#include <cmath>
#include <cstdint>
#include <limits>

// OpenCV 的文件时间可能未知、非有限或停滞；转换前必须验证，不能将其冒充可靠时钟。
inline int64_t checked_source_time_ms(double value) {
    if (!std::isfinite(value) || value < 0
        || value >= static_cast<double>(std::numeric_limits<int64_t>::max())) return -1;
    return static_cast<int64_t>(value);
}

struct SourceFrameTiming {
    bool sample_known = false;
    bool interval_known = false;
    double dt_s = 0.033; // 仅供控制循环退化使用，不授权速度差分
};

inline SourceFrameTiming source_frame_timing(int64_t source_ms, int64_t previous_ms,
                                            bool previous_known = true) {
    SourceFrameTiming result;
    result.sample_known = source_ms >= 0 && (previous_ms < 0 || source_ms > previous_ms);
    result.interval_known = result.sample_known && previous_ms >= 0 && previous_known;
    if (result.interval_known) result.dt_s = static_cast<double>(source_ms - previous_ms) / 1000.0;
    return result;
}
