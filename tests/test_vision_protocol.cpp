#include "vision_protocol.h"
#include "vision_output.h"
#include "fusion.h"
#include "source_time.h"
#include "test_framework.h"
#include <limits>

template<class T> T rd(const uint8_t* b,int off) { T v; std::memcpy(&v,b+off,sizeof v); return v; }
TEST(crc16_ccitt_check_vector) {
    CHECK(crc16_ccitt(reinterpret_cast<const uint8_t*>("123456789"),9)==0x29B1);
}
TEST(source_time_rejects_invalid_and_stalled_values) {
    CHECK(checked_source_time_ms(std::numeric_limits<double>::quiet_NaN()) == -1);
    CHECK(checked_source_time_ms(std::numeric_limits<double>::infinity()) == -1);
    CHECK(checked_source_time_ms(1e100) == -1);
    CHECK(checked_source_time_ms(-1) == -1);
    CHECK(checked_source_time_ms(0) == 0);
    auto first = source_frame_timing(0, -1);
    CHECK(first.sample_known && !first.interval_known);
    auto stalled = source_frame_timing(0, 0);
    CHECK(!stalled.sample_known && !stalled.interval_known);
    CHECK(!source_frame_timing(10, 20).sample_known);
    auto recovering = source_frame_timing(33, 0, false);
    CHECK(recovering.sample_known && !recovering.interval_known);
    auto next = source_frame_timing(33, 0);
    CHECK(next.sample_known && next.interval_known);
    CHECK_NEAR(next.dt_s, 0.033, 1e-9);
}
TEST(vision_packet_layout_and_crc) {
    VisionPacket p;
    p.session_id=0x0102030405060708ULL;p.seq=65535;p.sample_time_ms=0x1112131415161718ULL;
    p.age_ms=17;p.ttl_ms=83;p.status|=VS_POSITION|VS_ATTITUDE|VS_VELOCITY|VS_GUIDANCE_ENABLED|VS_COMMAND;
    p.position[0]=3;p.position[1]=-0.25f;p.velocity[2]=0.5f;
    p.roll_deg=-1.25f;p.pitch_deg=2.5f;p.yaw_rate_dps=-7.5f;p.tags_inliers=7;p.max_rpe_px=0.75f;
    uint8_t b[VISION_FRAME_LEN];pack_vision_frame(b,p);
    CHECK(VISION_FRAME_LEN==80 && b[0]==0xAA && b[1]==0x55 && b[2]==0x07 && b[3]==74);
    CHECK(b[4]==8 && b[11]==1 && rd<uint16_t>(b,12)==65535);
    CHECK(rd<uint64_t>(b,14)==p.sample_time_ms);
    CHECK(rd<uint16_t>(b,22)==17 && rd<uint16_t>(b,24)==83);
    CHECK(rd<uint16_t>(b,26)==(p.status & VISION_WIRE_STATUS_MASK));
    CHECK(rd<float>(b,28)==3 && rd<float>(b,32)==-0.25f && rd<float>(b,64)==0.5f);
    CHECK(rd<int16_t>(b,68)==-125 && rd<int16_t>(b,70)==250 && rd<int16_t>(b,72)==-750);
    CHECK(rd<uint16_t>(b,74)==7 && rd<uint16_t>(b,76)==75);
    CHECK(rd<uint16_t>(b,78)==crc16_ccitt(b+2,76));
    b[56]^=1;CHECK(rd<uint16_t>(b,78)!=crc16_ccitt(b+2,76));
}
TEST(vision_packet_quantized_quality_unknowns_and_age) {
    VisionPacket p;uint8_t b[VISION_FRAME_LEN];
    pack_vision_frame(b,p);CHECK(rd<uint16_t>(b,76)==UINT16_MAX);
    p.max_rpe_px=0.125f;p.age_ms=65534;pack_vision_frame(b,p);
    CHECK(rd<uint16_t>(b,76)==13 && rd<uint16_t>(b,22)==65534);
    p.max_rpe_px=1000;p.age_ms=UINT32_MAX;pack_vision_frame(b,p);
    CHECK(rd<uint16_t>(b,76)==UINT16_MAX && rd<uint16_t>(b,22)==UINT16_MAX);
    p.max_rpe_px=std::numeric_limits<float>::quiet_NaN();p.age_ms=65535;pack_vision_frame(b,p);
    CHECK(rd<uint16_t>(b,76)==UINT16_MAX && rd<uint16_t>(b,22)==UINT16_MAX);
    p.max_rpe_px=655.34f;pack_vision_frame(b,p);CHECK(rd<uint16_t>(b,76)==65534);
}
TEST(vision_packet_keeps_diagnostics_off_wire) {
    VisionPacket p;p.status|=VS_GUIDANCE_ENABLED|VS_COMMAND|VS_REACQUIRING|VS_COMMAND_PREDICTED|VS_FADING;
    uint8_t b[VISION_FRAME_LEN];pack_vision_frame(b,p);
    CHECK(rd<uint16_t>(b,26)==VS_COMMAND);
    CHECK(p.status & VS_REACQUIRING); // 原始诊断仍可写入CSV
}
TEST(vision_packet_nonfinite_clears_only_affected_validity) {
    VisionPacket p;
    p.status|=VS_POSITION|VS_ATTITUDE|VS_VELOCITY|VS_GUIDANCE_ENABLED|VS_COMMAND;
    p.position[1]=std::numeric_limits<float>::infinity();p.roll_deg=std::numeric_limits<float>::quiet_NaN();
    uint8_t b[VISION_FRAME_LEN]; pack_vision_frame(b,p);
    const auto flags=rd<uint16_t>(b,26);
    CHECK(!(flags&VS_POSITION) && !(flags&VS_COMMAND));
    CHECK((flags&VS_ATTITUDE) && (flags&VS_VELOCITY));
    CHECK(rd<float>(b,32)==0 && rd<int16_t>(b,68)==0);
}
TEST(vision_packet_invalid_quaternion_and_quantization) {
    VisionPacket p;p.status|=VS_ATTITUDE|VS_COMMAND|VS_GUIDANCE_ENABLED;
    for(float& v:p.attitude)v=0;
    p.roll_deg=std::numeric_limits<float>::max();p.pitch_deg=-p.roll_deg;
    uint8_t b[VISION_FRAME_LEN];pack_vision_frame(b,p);
    CHECK(!(rd<uint16_t>(b,26)&VS_ATTITUDE));CHECK(rd<float>(b,40)==1);
    CHECK(rd<int16_t>(b,68)==32767 && rd<int16_t>(b,70)==-32768);
    p.attitude[0]=2;pack_vision_frame(b,p);CHECK(rd<float>(b,40)==1);
}
TEST(vision_packet_prediction_is_not_measurement_but_may_have_command) {
    for(auto reason:{VS_PREDICTED,VS_GATED,VS_QUALITY_REJECT,VS_STATUS_ONLY}) {
        VisionPacket p;p.status|=VS_POSITION|VS_ATTITUDE|VS_VELOCITY|VS_GUIDANCE_ENABLED|VS_COMMAND|reason;
        sanitize_vision_packet(p);
        CHECK(!(p.status&(VS_POSITION|VS_ATTITUDE|VS_VELOCITY)));
        CHECK(p.status&VS_COMMAND);
    }
    VisionPacket p;p.status|=VS_COMMAND;sanitize_vision_packet(p);CHECK(!(p.status&VS_COMMAND));
}
FusedPose observed(const cv::Mat& r,cv::Vec3d t={0,0,3}) {
    FusedPose f;f.valid=true;f.has_raw=true;f.raw_t=t;f.raw_q=mat_to_quat(r);
    f.T_pltf_in_cam=build_4x4_transform(r,(cv::Mat_<double>(3,1)<<t[0],t[1],t[2]));
    f.total_area=1000;f.tag_count=1;return f;
}
TEST(vision_measurement_nominal_and_velocity_sign) {
    auto f=observed(euler_to_rot(180,0,0),{0.2,0.1,3});
    f.velocity_valid=true;f.vel_board_mps={1,2,3};
    auto p=make_vision_measurement(f);
    CHECK((p.status&(VS_POSITION|VS_ATTITUDE|VS_VELOCITY))==7);
    CHECK_NEAR(p.position[0],3,1e-6);CHECK_NEAR(p.position[1],0.2,1e-6);CHECK_NEAR(p.position[2],0.1,1e-6);
    CHECK_NEAR(std::abs(p.attitude[0]),1,1e-6);
    CHECK(p.velocity[0]==3 && p.velocity[1]==-1 && p.velocity[2]==2);
    CHECK(!(p.status&VS_COMMAND)); // 单标签观测也可发送，不依赖制导开关
}
TEST(vision_measurement_combined_rotations) {
    cv::Mat W=(cv::Mat_<double>(3,3)<<0,0,-1,1,0,0,0,-1,0);
    cv::Mat M=(cv::Mat_<double>(3,3)<<0,0,1,1,0,0,0,1,0);
    for(const auto& angles:std::vector<cv::Vec3d>{{10,0,0},{0,-20,0},{0,0,35},{12,-23,179}}) {
        cv::Mat expected=euler_to_rot(angles[0],angles[1],angles[2]);
        auto p=make_vision_measurement(observed(M.t()*expected.t()*W));
        cv::Vec4d q(p.attitude[0],p.attitude[1],p.attitude[2],p.attitude[3]);
        CHECK(cv::norm(quat_to_mat(q)-expected)<1e-5);
    }
}
TEST(vision_measurement_rejected_raw_is_not_valid) {
    auto f=observed(euler_to_rot(180,0,0));
    f.gated=true;auto p=make_vision_measurement(f);CHECK(!(p.status&VS_POSITION));CHECK(p.status&VS_GATED);
    f.gated=false;f.quality_reject=true;p=make_vision_measurement(f);CHECK(!(p.status&VS_ATTITUDE));
    f.quality_reject=false;f.predicted=true;p=make_vision_measurement(f);CHECK(!(p.status&VS_POSITION));
    f.predicted=false;f.reacquiring=true;p=make_vision_measurement(f);CHECK(p.status&VS_POSITION);CHECK(p.status&VS_REACQUIRING);
}
TEST(vision_velocity_initialization_and_reacquisition) {
    FilterConfig cfg;cfg.gate_enabled=false;cfg.reset_n=2;
    EwmaFilter filter(cfg);
    auto f=observed(euler_to_rot(180,0,0));
    auto first=filter.apply(f,0.033);CHECK(!first.velocity_valid);
    auto second=filter.apply(f,0.033);CHECK(second.velocity_valid);
    FusedPose lost;
    CHECK(!filter.apply(lost,0.033).velocity_valid);
    filter.apply(lost,0.033);
    CHECK(!filter.apply(f,0.033).velocity_valid);
}

TEST(vision_packet_independent_golden_vector) {
    VisionPacket p;p.session_id=1;p.seq=1;p.sample_time_ms=1000;
    p.age_ms=10;p.ttl_ms=190;p.status=0xC187;
    p.position[0]=3;p.position[1]=0.2f;p.position[2]=0.1f;
    p.roll_deg=1;p.pitch_deg=-2;p.yaw_rate_dps=3;p.tags_inliers=3;p.max_rpe_px=0.5f;
    const char* golden="AA55074A01000000000000000100E8030000000000000A00BE00078100004040CDCC4C3ECDCCCC3D0000803F000000000000000000000000000000000000000000000000640038FF2C01030032009408";
    uint8_t wire[VISION_FRAME_LEN];pack_vision_frame(wire,p);
    auto digit=[](char c){return c<='9'?c-'0':c-'A'+10;};
    for(int i=0;i<VISION_FRAME_LEN;++i)
        CHECK(wire[i]==((digit(golden[2*i])<<4)|digit(golden[2*i+1])));
}
