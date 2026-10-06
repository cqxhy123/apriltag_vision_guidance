#pragma once
#include <cstdint>
#include <limits>
#include <algorithm>

// 0为失败；持久化上值优先，墙钟回拨也不能重复使用旧会话。
inline uint64_t next_guidance_session(uint64_t persisted, uint64_t wall_ms) {
    if (persisted == std::numeric_limits<uint64_t>::max()) return 0;
    return std::max(wall_ms, persisted + 1);
}
