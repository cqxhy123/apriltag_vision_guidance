#include "vision_protocol.h"
#include "test_framework.h"

#include <cstring>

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
