#pragma once
#include <cstdint>
#include <algorithm>
#include "vision_protocol.h"

// 输入必须来自同一载荷快照。队列等待和 I/O 锁等待都消耗生成后的 TTL。
inline uint16_t remaining_command_ttl(int64_t generated_ms, int64_t now_ms) {
    if (generated_ms < 0 || now_ms < generated_ms) return 0;
    const int64_t age = now_ms - generated_ms;
    return age >= GUIDANCE_TTL_MS ? 0 : static_cast<uint16_t>(GUIDANCE_TTL_MS - age);
}
