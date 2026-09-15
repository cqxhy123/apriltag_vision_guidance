#pragma once

#include <cstdint>
#include <cstring>
#include <cmath>

// ============================================================================
// MSG_VISION — PC → STM32 下行二进制帧 (41 字节定长)
// ============================================================================
//
// 同步字 0xAA55, 小端序 (ARM/PC 原生), CRC16/CCITT 校验.
//
// 偏移  长度  字段            类型      说明
// 0     2     sync            0xAA55   帧头
// 2     1     msg_id          0x01     消息类型
// 3     1     length          37       载荷长度
// 4     4     timestamp_ms    uint32   PC 端时间戳 (ms)
// 8     4     px              float32  平台在机体X轴位置(m) +前=正
// 12    4     py              float32  平台在机体Y轴位置(m) +右=正
// 16    4     pz              float32  平台在机体Z轴位置(m) +下=正
// 20    4     roll_deg        float32  视觉解算 roll (°)
// 24    4     pitch_deg       float32  视觉解算 pitch (°)
// 28    4     yaw_deg         float32  视觉解算 yaw (°)
// 32    1     confidence      uint8    0-100, >=80 锁定
// 33    1     tag_count       uint8    检测到的标签数
// 34    1     max_rpe         uint8    ×10, 重投影误差上限 (px×10)
// 35    1     flags           uint8    bit0=valid bit1=predicted
// 36    3     reserved        0x00     (对齐, 预留)
// 39    2     crc16           uint16   CRC-16/CCITT (对偏移2..38计算)

static constexpr uint16_t VISION_SYNC   = 0x55AA;  // 小端写入后第一个字节 0xAA
static constexpr uint8_t  VISION_MSG_ID = 0x01;
static constexpr uint8_t  VISION_PAYLOAD_LEN = 37;
static constexpr uint8_t  VISION_FRAME_LEN   = 41;

// NOTE(2026-09)：当前下行主帧为 MSG_GUIDANCE_TARGET（msg_id=0x02，13B，
// 见下方 pack_target_frame）。以下 MSG_VISION（41B 位置+姿态帧）保留为 legacy，
// 仅供协议测试与历史参考，transmitter 已改用 AttitudeTarget 通道。

struct VisionPose {
    uint32_t timestamp_ms = 0;
    float    px = 0, py = 0, pz = 0;
    float    roll_deg = 0, pitch_deg = 0, yaw_deg = 0;
    uint8_t  confidence = 0;
    uint8_t  tag_count  = 0;
    uint8_t  max_rpe_x10 = 0;
    bool     valid       = false;
    bool     predicted   = false;
};

// CRC-16/CCITT (polynomial 0x1021, initial 0xFFFF)
inline uint16_t crc16_ccitt(const uint8_t* data, int len) {
    uint16_t crc = 0xFFFF;
    for (int i = 0; i < len; i++) {
        crc ^= (uint16_t)data[i] << 8;
        for (int b = 0; b < 8; b++) {
            if (crc & 0x8000)
                crc = (crc << 1) ^ 0x1021;
            else
                crc <<= 1;
        }
    }
    return crc;
}

// 字节交换: 主机序 → 小端 (ARM/PC 上无操作, 仅文档明确)
template<typename T>
static void write_le(uint8_t* dst, T val) {
    memcpy(dst, &val, sizeof(T));
}

/// 将 VisionPose 打包为 MSG_VISION 帧, 写入 buf (至少 VISION_FRAME_LEN 字节)
inline void pack_vision_frame(uint8_t* buf, const VisionPose& vp) {
    uint8_t flags = 0;
    if (vp.valid)     flags |= 0x01;
    if (vp.predicted) flags |= 0x02;

    write_le<uint16_t>(buf + 0, VISION_SYNC);
    buf[2] = VISION_MSG_ID;
    buf[3] = VISION_PAYLOAD_LEN;
    write_le<uint32_t>(buf + 4,  vp.timestamp_ms);
    write_le<float>   (buf + 8,  vp.px);
    write_le<float>   (buf + 12, vp.py);
    write_le<float>   (buf + 16, vp.pz);
    write_le<float>   (buf + 20, vp.roll_deg);
    write_le<float>   (buf + 24, vp.pitch_deg);
    write_le<float>   (buf + 28, vp.yaw_deg);
    buf[32] = vp.confidence;
    buf[33] = vp.tag_count;
    buf[34] = vp.max_rpe_x10;
    buf[35] = flags;
    buf[36] = buf[37] = buf[38] = 0;  // reserved

    uint16_t crc = crc16_ccitt(buf + 2, 37);  // over msg_id..reserved
    write_le<uint16_t>(buf + 39, crc);
}

// ============================================================================
// MSG_GUIDANCE_TARGET — PC → STM32 目标姿态角帧 (13 字节)
// ============================================================================
// 视觉制导 PID 输出（姿态指令），替代位置帧：飞控只消费 期望 roll/pitch/yaw。
// 竖直标签板约定：期望机头对板面法线、相机瞄向板中心并保持 standoff 距离。
//
// 偏移  长度  字段            类型       说明
// 0     2     sync            0xAA55    帧头
// 2     1     msg_id          0x02      消息类型
// 3     1     length          7         载荷长度
// 4     2     roll_deg×100    int16     目标横滚(°) 定点 ×100
// 6     2     pitch_deg×100   int16     目标俯仰(°) 定点 ×100
// 8     2     yaw_deg×100     int16     目标偏航(°) 定点 ×100
// 10    1     flags           uint8     bit0=valid bit1=predicted bit2=fading
// 11    2     crc16           uint16    CRC-16/CCITT (对偏移2..10计算)
//
// bit0 valid 的语义是「本帧指令权威，请跟随」，不是「视觉当前有效」：
// 视觉丢失回中期间指令仍权威（角度在按速率回零），该帧 valid=1、fading=1。
// 若回中帧发 valid=0，飞控按失效保护会把舵机直接打回中位，反而产生阶跃。

static constexpr uint8_t  GUIDANCE_MSG_ID = 0x02;
static constexpr uint8_t  GUIDANCE_PAYLOAD_LEN = 7;
static constexpr uint8_t  GUIDANCE_FRAME_LEN   = 13;

struct AttitudeTarget {
    float roll_deg = 0;
    float pitch_deg = 0;
    float yaw_deg = 0;
    bool  valid = false;
    bool  predicted = false;
    bool  fading = false;
};

inline void pack_target_frame(uint8_t* buf, const AttitudeTarget& t) {
    auto packAngle = [](int16_t& dst, float deg) {
        long q = (long)std::lround(deg * 100.0);
        if (q > 32767) q = 32767;
        if (q < -32768) q = -32768;
        dst = (int16_t)q;
    };

    uint8_t flags = 0;
    if (t.valid)     flags |= 0x01;
    if (t.predicted) flags |= 0x02;
    if (t.fading)    flags |= 0x04;

    write_le<uint16_t>(buf + 0, VISION_SYNC);
    buf[2] = GUIDANCE_MSG_ID;
    buf[3] = GUIDANCE_PAYLOAD_LEN;
    int16_t r, p, y;
    packAngle(r, t.roll_deg);
    packAngle(p, t.pitch_deg);
    packAngle(y, t.yaw_deg);
    write_le<int16_t>(buf + 4, r);
    write_le<int16_t>(buf + 6, p);
    write_le<int16_t>(buf + 8, y);
    buf[10] = flags;

    uint16_t crc = crc16_ccitt(buf + 2, GUIDANCE_PAYLOAD_LEN + 2);  // msg_id..flags (9B)
    write_le<uint16_t>(buf + 11, crc);
}
