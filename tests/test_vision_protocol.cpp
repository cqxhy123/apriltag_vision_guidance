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

TEST(pack_frame_layout)
{
    VisionPose vp;
    vp.timestamp_ms = 0x12345678u;
    vp.px = 1.5f; vp.py = -2.25f; vp.pz = 3.0f;
    vp.roll_deg = 10.f; vp.pitch_deg = -20.f; vp.yaw_deg = 30.f;
    vp.confidence = 80; vp.tag_count = 3; vp.max_rpe_x10 = 15;
    vp.valid = true; vp.predicted = false;

    uint8_t buf[VISION_FRAME_LEN];
    pack_vision_frame(buf, vp);

    CHECK(buf[0] == 0xAA && buf[1] == 0x55);       // sync
    CHECK(buf[2] == VISION_MSG_ID);
    CHECK(buf[3] == VISION_PAYLOAD_LEN);           // 37

    // Little-endian fields (host is x86/ARM LE, which this protocol targets).
    CHECK(memcmp(buf + 4, &vp.timestamp_ms, 4) == 0);

    float px = 0.f; memcpy(&px, buf + 8, 4);       CHECK(px == 1.5f);
    float py = 0.f; memcpy(&py, buf + 12, 4);      CHECK(py == -2.25f);
    float pz = 0.f; memcpy(&pz, buf + 16, 4);      CHECK(pz == 3.0f);
    float roll = 0.f; memcpy(&roll, buf + 20, 4);  CHECK(roll == 10.f);
    float pitch = 0.f; memcpy(&pitch, buf + 24, 4); CHECK(pitch == -20.f);
    float yaw = 0.f; memcpy(&yaw, buf + 28, 4);    CHECK(yaw == 30.f);

    CHECK(buf[32] == 80);   // confidence
    CHECK(buf[33] == 3);    // tag_count
    CHECK(buf[34] == 15);   // max_rpe_x10
    CHECK(buf[35] == 0x01); // flags: bit0 valid set, bit1 predicted clear

    for (int i = 36; i <= 38; i++)
        CHECK(buf[i] == 0); // reserved

    // CRC covers msg_id..reserved (offset 2, len 37).
    uint16_t expect = crc16_ccitt(buf + 2, 37);
    uint16_t stored = 0;
    memcpy(&stored, buf + 39, 2);
    CHECK(stored == expect);
}

TEST(pack_frame_predicted_flag)
{
    VisionPose vp;
    vp.valid = true;
    vp.predicted = true;
    uint8_t buf[VISION_FRAME_LEN];
    pack_vision_frame(buf, vp);
    CHECK(buf[35] == 0x03); // both flags
}

TEST(pack_frame_roundtrip_size)
{
    // Whole frame = 4 header bytes (sync + msg_id + length) + payload.
    // VISION_PAYLOAD_LEN (37) counts from msg_id, so it already includes the
    // msg_id/length bytes: frame = payload + 4.
    CHECK(VISION_FRAME_LEN == VISION_PAYLOAD_LEN + 4);
    uint8_t buf[VISION_FRAME_LEN];
    VisionPose vp;
    vp.valid = true;
    pack_vision_frame(buf, vp);
    (void)buf;
}

// ─── MSG_GUIDANCE_TARGET（目标姿态角精简帧，13B）─────────────────────────

TEST(pack_target_frame_layout)
{
    AttitudeTarget t;
    t.roll_deg = 12.34f; t.pitch_deg = -5.0f; t.yaw_deg = 0.0f;
    t.valid = true; t.predicted = false;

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
    t.roll_deg = 999.f; t.pitch_deg = -999.f; t.yaw_deg = 0.3f;
    t.valid = false; t.predicted = true;
    uint8_t buf[GUIDANCE_FRAME_LEN];
    pack_target_frame(buf, t);
    int16_t r = 0, p = 0; memcpy(&r, buf + 4, 2); memcpy(&p, buf + 6, 2);
    CHECK(r == 32767);            // clamp
    CHECK(p == -32768);
    CHECK(buf[10] == 0x02);       // flags: only bit1 predicted
}

// ─── MSG_POSE_FEEDBACK（定点量测帧，30B）────────────────────────────────

TEST(pack_pose_frame_layout)
{
    PoseFeedback p;
    p.timestamp_ms = 0x0BADF00Du;
    p.px = 1.5f; p.py = -0.25f; p.pz = 0.75f;
    p.yaw_deg = -12.5f;
    p.confidence = 80; p.tag_count = 5; p.max_rpe_x10 = 27;
    p.valid = true; p.predicted = false;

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
    p.valid = false; p.predicted = true;
    uint8_t buf[POSE_FEEDBACK_FRAME_LEN];
    pack_pose_frame(buf, p);
    CHECK(buf[27] == 0x02);   // 只有 bit1

    PoseFeedback q;
    q.valid = true; q.predicted = true;    // 同时置位时两个位都写
    pack_pose_frame(buf, q);
    CHECK(buf[27] == 0x03);
}

// 串口是系统边界：NaN/Inf 必须被洗掉，绝不能原样下发 —— 飞控解析端会中毒。
TEST(pack_pose_frame_sanitizes_nonfinite)
{
    PoseFeedback p;
    const float inf = std::numeric_limits<float>::infinity();
    const float nan = std::numeric_limits<float>::quiet_NaN();
    p.px = inf; p.py = -inf; p.pz = nan; p.yaw_deg = 5.0f;
    p.valid = true;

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
