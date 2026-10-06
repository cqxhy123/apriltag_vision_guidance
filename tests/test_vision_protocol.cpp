#include "vision_protocol.h"
#include "test_framework.h"

#include <cstring>
#include <limits>

TEST(crc16_ccitt_check_vector)
{
    // Standard CRC-16/CCITT-FALSE (init 0xFFFF, no final xor) check value for
    // the ASCII string "123456789" is 0x29B1.
    const char* msg = "123456789";
    CHECK(crc16_ccitt(reinterpret_cast<const uint8_t*>(msg), 9) == 0x29B1);
}

// ─── MSG_GUIDANCE_TARGET（目标姿态角精简帧，13B）─────────────────────────

TEST(pack_target_frame_layout)
{
    AttitudeTarget t;
    t.roll_deg = 12.34f; t.pitch_deg = -5.0f; t.yaw_rate_dps = 0.0f;
    t.usable = true; t.predicted = false;

    uint8_t buf[GUIDANCE_FRAME_LEN];
    pack_target_frame(buf, t);

    CHECK(GUIDANCE_FRAME_LEN == GUIDANCE_PAYLOAD_LEN + 6);  // 7 + 头3 + crc2
    CHECK(buf[0] == 0xAA && buf[1] == 0x55);
    CHECK(buf[2] == GUIDANCE_MSG_ID);
    CHECK(buf[3] == GUIDANCE_PAYLOAD_LEN);

    // 定点 ×100 int16 小端
    auto rd = [&](int off) {
        int16_t v = 0; memcpy(&v, buf + off, 2); return v;
    };
    CHECK(rd(4) == 1234);   // 12.34° ×100
    CHECK(rd(6) == -500);   // -5.0° ×100
    CHECK(rd(8) == 0);
    CHECK(buf[10] == 0x01); // flags: bit0 valid

    // CRC 覆盖 msg_id..flags（偏移2 起 9 字节）
    uint16_t expect = crc16_ccitt(buf + 2, 9);
    uint16_t stored = 0; memcpy(&stored, buf + 11, 2);
    CHECK(stored == expect);
}

TEST(pack_target_frame_predicted_clamp)
{
    AttitudeTarget t;
    t.roll_deg = 999.f; t.pitch_deg = -999.f; t.yaw_rate_dps = 0.3f;
    t.usable = false; t.predicted = true;
    uint8_t buf[GUIDANCE_FRAME_LEN];
    pack_target_frame(buf, t);
    int16_t r = 0, p = 0, y = 1;
    memcpy(&r, buf + 4, 2); memcpy(&p, buf + 6, 2); memcpy(&y, buf + 8, 2);
    CHECK(r == 32767);            // clamp
    CHECK(p == -32768);
    CHECK(y == 0);                // v1 yaw 历史语义不明确，兼容帧固定写 0
    CHECK(buf[10] == 0x02);       // flags: only bit1 predicted
}

// 串口是系统边界：NaN/Inf 传给 std::lround 是 UB，不能原样下发。
TEST(pack_target_frame_sanitizes_non_finite)
{
    const float nan = std::numeric_limits<float>::quiet_NaN();
    const float inf = std::numeric_limits<float>::infinity();
    AttitudeTarget t;
    t.roll_deg = nan; t.pitch_deg = inf; t.yaw_rate_dps = -inf;
    t.usable = true;
    uint8_t buf[GUIDANCE_FRAME_LEN];
    pack_target_frame(buf, t);
    int16_t r = 0, p = 0, y = 0;
    memcpy(&r, buf + 4, 2); memcpy(&p, buf + 6, 2); memcpy(&y, buf + 8, 2);
    CHECK(r == 0);                // 洗成 0，而不是 UB 后的垃圾值
    CHECK(p == 0);
    CHECK(y == 0);
    CHECK(buf[10] == 0x01);       // flags 不受影响
}

// ─── MSG_GUIDANCE_TARGET_V2（带序号+时间戳的指令帧，21B）──────────────────

TEST(pack_target_frame_v2_layout)
{
    AttitudeTarget t;
    t.roll_deg = 5.0f; t.pitch_deg = -2.5f; t.yaw_rate_dps = 12.5f;
    t.usable = true; t.predicted = false; t.fading = true;
    t.seq = 0xBEEF; t.timestamp_ms = 0x0BADF00Du;

    uint8_t buf[GUIDANCE_V2_FRAME_LEN];
    pack_target_frame_v2(buf, t);

    CHECK(GUIDANCE_V2_FRAME_LEN == GUIDANCE_V2_PAYLOAD_LEN + 6);   // 21 == 15 + 6
    CHECK(buf[0] == 0xAA && buf[1] == 0x55);
    CHECK(buf[2] == GUIDANCE_V2_MSG_ID);          // 0x04
    CHECK(buf[3] == GUIDANCE_V2_PAYLOAD_LEN);     // 15

    uint16_t seq = 0; memcpy(&seq, buf + 4, 2);
    CHECK(seq == 0xBEEF);
    uint32_t ts = 0; memcpy(&ts, buf + 6, 4);
    CHECK(ts == 0x0BADF00Du);
    uint16_t ttl = 0; memcpy(&ttl, buf + 10, 2);
    CHECK(ttl == GUIDANCE_TTL_MS);

    int16_t r = 0, p = 0, y = 0;
    memcpy(&r, buf + 12, 2); memcpy(&p, buf + 14, 2); memcpy(&y, buf + 16, 2);
    CHECK(r == 500);              // 5.00° ×100
    CHECK(p == -250);             // -2.50° ×100
    CHECK(y == 1250);             // 12.50 °/s ×100
    CHECK(buf[18] == 0x05);       // flags: bit0 可用 + bit2 回中

    // CRC 覆盖 msg_id..flags（偏移 2 起 17 字节）
    uint16_t expect = crc16_ccitt(buf + 2, GUIDANCE_V2_PAYLOAD_LEN + 2);
    uint16_t stored = 0; memcpy(&stored, buf + 19, 2);
    CHECK(stored == expect);
}

// v2 与 v1 必须靠 msg_id/长度区分：飞控按 id 分派、按长度门放行；相同长度会让
// 旧的精确长度校验放错帧进来。
TEST(pack_target_frame_v2_distinct_from_v1)
{
    CHECK(GUIDANCE_V2_MSG_ID != GUIDANCE_MSG_ID);
    CHECK(GUIDANCE_V2_PAYLOAD_LEN != GUIDANCE_PAYLOAD_LEN);
}

// ─── MSG_POSE_FEEDBACK（定点量测帧，30B）────────────────────────────────

TEST(pack_pose_frame_layout)
{
    PoseFeedback p;
    p.timestamp_ms = 0x0BADF00Du;
    p.px = 1.5f; p.py = -0.25f; p.pz = 0.75f;
    p.yaw_meas_deg = -12.5f;
    p.confidence = 80; p.tag_count = 5; p.max_rpe_x10 = 27;
    p.usable = true; p.predicted = false;

    uint8_t buf[POSE_FEEDBACK_FRAME_LEN];
    pack_pose_frame(buf, p);

    // 长度约定沿用 GUIDANCE 帧：frame = 4(头) + payload + 2(crc)
    CHECK(POSE_FEEDBACK_FRAME_LEN == POSE_FEEDBACK_PAYLOAD_LEN + 6);   // 30 == 24 + 6
    CHECK(buf[0] == 0xAA && buf[1] == 0x55);       // sync
    CHECK(buf[2] == POSE_FEEDBACK_MSG_ID);         // 0x03 — 与 GUIDANCE(0x02) 区分
    CHECK(buf[3] == POSE_FEEDBACK_PAYLOAD_LEN);    // 24

    uint32_t ts = 0; memcpy(&ts, buf + 4, 4);
    CHECK(ts == 0x0BADF00Du);

    float v = 0.f;
    memcpy(&v, buf + 8, 4);  CHECK(v == 1.5f);     // px
    memcpy(&v, buf + 12, 4); CHECK(v == -0.25f);   // py
    memcpy(&v, buf + 16, 4); CHECK(v == 0.75f);    // pz
    memcpy(&v, buf + 20, 4); CHECK(v == -12.5f);   // yaw

    CHECK(buf[24] == 80);   // confidence
    CHECK(buf[25] == 5);    // tag_count
    CHECK(buf[26] == 27);   // max_rpe_x10
    CHECK(buf[27] == 0x01); // flags: bit0 valid only

    // CRC 覆盖 msg_id..flags（偏移 2 起 26 字节）
    uint16_t expect = crc16_ccitt(buf + 2, POSE_FEEDBACK_PAYLOAD_LEN + 2);
    uint16_t stored = 0; memcpy(&stored, buf + 28, 2);
    CHECK(stored == expect);
}

// valid 与 predicted 是两回事：外推帧必须 valid=0 但 predicted=1，
// 飞控据此丢弃数值又能在日志里看见"正在外推"。
TEST(pack_pose_frame_predicted_is_not_valid)
{
    PoseFeedback p;
    p.px = 3.0f;
    p.usable = false; p.predicted = true;
    uint8_t buf[POSE_FEEDBACK_FRAME_LEN];
    pack_pose_frame(buf, p);
    CHECK(buf[27] == 0x02);   // 只有 bit1

    PoseFeedback q;
    q.usable = true; q.predicted = true;    // 同时置位时两个位都写
    pack_pose_frame(buf, q);
    CHECK(buf[27] == 0x03);
}

// 串口是系统边界：NaN/Inf 必须被洗掉，绝不能原样下发 —— 飞控解析端会中毒。
TEST(pack_pose_frame_sanitizes_nonfinite)
{
    PoseFeedback p;
    const float inf = std::numeric_limits<float>::infinity();
    const float nan = std::numeric_limits<float>::quiet_NaN();
    p.px = inf; p.py = -inf; p.pz = nan; p.yaw_meas_deg = 5.0f;
    p.usable = true;

    uint8_t buf[POSE_FEEDBACK_FRAME_LEN];
    pack_pose_frame(buf, p);

    float v = 1.f;
    memcpy(&v, buf + 8, 4);  CHECK(v == 0.0f);
    memcpy(&v, buf + 12, 4); CHECK(v == 0.0f);
    memcpy(&v, buf + 16, 4); CHECK(v == 0.0f);
    memcpy(&v, buf + 20, 4); CHECK(v == 5.0f);   // 有限值得以保留
}

// 质量位原样透传（越界钳位是调用方的责任 —— 字段本身是 uint8，见 pack_pose_frame）
TEST(pack_pose_frame_quality_passthrough)
{
    PoseFeedback p;
    p.confidence = 0; p.tag_count = 255; p.max_rpe_x10 = 3;
    uint8_t buf[POSE_FEEDBACK_FRAME_LEN];
    pack_pose_frame(buf, p);
    CHECK(buf[24] == 0);
    CHECK(buf[25] == 255);
    CHECK(buf[26] == 3);
}

TEST(pack_target_frame_v3_session_layout_and_remaining_ttl) {
    AttitudeTarget t;
    t.session_id = 0x0102030405060708ULL; t.seq = 65535;
    t.timestamp_ms = 42; t.roll_deg = -1.25f; t.pitch_deg = 2.5f;
    t.yaw_rate_dps = -7.5f;
    t.usable = true; t.fading = true;
    uint8_t wire[GUIDANCE_V3_FRAME_LEN];
    pack_target_frame_v3(wire, t, 50);
    CHECK(wire[0] == 0xAA && wire[1] == 0x55);
    CHECK(wire[2] == 0x05 && wire[3] == 23);
    uint64_t session; uint16_t seq, ttl, crc; int16_t roll, pitch, yawRate;
    memcpy(&session, wire + 4, 8); memcpy(&seq, wire + 12, 2);
    memcpy(&ttl, wire + 18, 2); memcpy(&roll, wire + 20, 2);
    memcpy(&pitch, wire + 22, 2); memcpy(&yawRate, wire + 24, 2);
    memcpy(&crc, wire + 27, 2);
    CHECK(session == t.session_id && seq == 65535);
    CHECK(ttl == 50 && roll == -125 && pitch == 250 && yawRate == -750);
    CHECK(wire[26] == 5);
    CHECK(crc == crc16_ccitt(wire + 2, 25));
}
