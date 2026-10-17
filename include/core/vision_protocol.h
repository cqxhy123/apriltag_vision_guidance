#pragma once
#include <cstdint>
#include <cstring>
#include <cmath>
#include <algorithm>
#include <limits>
#include <type_traits>

// 唯一对外串口格式：完整定义见 docs/serial_protocol.md。
inline constexpr uint16_t FRAME_SYNC = 0x55AA;
inline constexpr uint8_t VISION_MSG_ID = 0x06;
inline constexpr int VISION_FRAME_LEN = 108;
inline constexpr uint8_t VISION_PAYLOAD_LEN = VISION_FRAME_LEN - 6;
inline constexpr uint16_t GUIDANCE_TTL_MS = 200;

enum VisionStatus : uint16_t {
    VS_POSITION = 1u << 0, VS_ATTITUDE = 1u << 1, VS_VELOCITY = 1u << 2,
    VS_PREDICTED = 1u << 3, VS_REACQUIRING = 1u << 4,
    VS_GATED = 1u << 5, VS_QUALITY_REJECT = 1u << 6,
    VS_GUIDANCE_ENABLED = 1u << 7, VS_COMMAND = 1u << 8,
    VS_COMMAND_PREDICTED = 1u << 9, VS_FADING = 1u << 10,
    VS_REFERENCE_RESET = 1u << 11, VS_VIDEO = 1u << 12,
    VS_STATUS_ONLY = 1u << 13, VS_DEFAULT_MOUNT = 1u << 14,
    VS_SAMPLE_TIME = 1u << 15
};
struct VisionPacket {
    uint64_t session_id = 0;
    uint16_t seq = 0;
    uint64_t sample_time_ms = 0; // 相机=PC收帧steady_clock；视频=文件PTS
    uint64_t receive_time_ms = 0; // PC收帧steady_clock，非曝光时刻
    uint32_t age_ms = 0;          // 收帧到写入前的已知年龄，不含未知图传延迟
    uint16_t ttl_ms = GUIDANCE_TTL_MS;
    uint16_t status = VS_DEFAULT_MOUNT;
    float position[3] = {};       // 相机光心→板中心，FRD轴，m；未经时序平滑
    float attitude[4] = {1,0,0,0}; // 机体B→固定板面参考W，Hamilton wxyz
    float velocity[3] = {};       // 相机光心相对固定板的速度，W系，m/s；平滑估计
    float roll_deg = 0, pitch_deg = 0, yaw_rate_dps = 0;
    uint16_t tags_detected = 0, tags_inliers = 0;
    float max_rpe_px = 0, total_area_px = 0, area_score = 0;
    uint8_t reject_code = 0, time_source = 0; // 0未知，1PC收帧，2视频PTS
    uint32_t frame_id = 0;
};
inline uint16_t crc16_ccitt(const uint8_t* data, int len) {
    uint16_t crc = 0xFFFF;
    for (int i=0; i<len; ++i) {
        crc ^= uint16_t(data[i]) << 8;
        for (int b=0; b<8; ++b) crc = (crc & 0x8000) ? uint16_t((crc<<1)^0x1021) : uint16_t(crc<<1);
    }
    return crc;
}
// 整数显式小端；float 使用 IEEE754 binary32，与主机字节序无关。
template<class T> inline void write_le(uint8_t* dst, T value) {
    static_assert(std::is_integral_v<T>);
    using U = std::make_unsigned_t<T>;
    U bits = static_cast<U>(value);
    for (size_t i=0; i<sizeof(T); ++i) dst[i] = uint8_t(bits >> (8*i));
}
inline void write_float_le(uint8_t* dst, float value) {
    static_assert(sizeof(float)==4 && std::numeric_limits<float>::is_iec559);
    uint32_t bits; std::memcpy(&bits,&value,4); write_le(dst,bits);
}
inline void sanitize_vision_packet(VisionPacket& p) {
    auto group = [&](float* values, int n, uint16_t valid) {
        bool finite=true;
        for (int i=0;i<n;++i) finite &= std::isfinite(values[i]);
        if (!finite) { p.status &= ~valid; for(int i=0;i<n;++i) values[i]=0; }
    };
    group(p.position,3,VS_POSITION); group(p.velocity,3,VS_VELOCITY);
    group(p.attitude,4,VS_ATTITUDE);
    double norm=0; for (float v:p.attitude) norm += double(v)*v;
    if (norm < 1e-12 || !std::isfinite(norm)) {
        p.status &= ~VS_ATTITUDE; p.attitude[0]=1;
        p.attitude[1]=p.attitude[2]=p.attitude[3]=0;
    } else { norm=std::sqrt(norm); for(float& v:p.attitude) v=float(v/norm); }
    if (p.status & (VS_PREDICTED|VS_GATED|VS_QUALITY_REJECT|VS_STATUS_ONLY))
        p.status &= ~(VS_POSITION|VS_ATTITUDE|VS_VELOCITY);
    if (!(p.status & VS_GUIDANCE_ENABLED)) p.status &= ~VS_COMMAND;
    if (!std::isfinite(p.roll_deg)||!std::isfinite(p.pitch_deg)||!std::isfinite(p.yaw_rate_dps)) {
        p.status &= ~VS_COMMAND; p.roll_deg=p.pitch_deg=p.yaw_rate_dps=0;
    }
    auto nonnegative=[](float v){return std::isfinite(v)&&v>=0 ? v:0.0f;};
    p.max_rpe_px=nonnegative(p.max_rpe_px); p.total_area_px=nonnegative(p.total_area_px);
    p.area_score=std::min(100.0f,nonnegative(p.area_score));
}
inline void pack_vision_frame(uint8_t* buf, VisionPacket p) {
    sanitize_vision_packet(p);
    auto angle=[](float v){return int16_t(std::lround(std::clamp(double(v)*100.0,-32768.0,32767.0)));};
    write_le(buf,FRAME_SYNC); buf[2]=VISION_MSG_ID; buf[3]=VISION_PAYLOAD_LEN;
    write_le(buf+4,p.session_id); write_le(buf+12,p.seq);
    write_le(buf+14,p.sample_time_ms); write_le(buf+22,p.receive_time_ms);
    write_le(buf+30,p.age_ms); write_le(buf+34,p.ttl_ms); write_le(buf+36,p.status);
    for(int i=0;i<3;++i) write_float_le(buf+38+4*i,p.position[i]);
    for(int i=0;i<4;++i) write_float_le(buf+50+4*i,p.attitude[i]);
    for(int i=0;i<3;++i) write_float_le(buf+66+4*i,p.velocity[i]);
    write_le(buf+78,angle(p.roll_deg)); write_le(buf+80,angle(p.pitch_deg)); write_le(buf+82,angle(p.yaw_rate_dps));
    write_le(buf+84,p.tags_detected); write_le(buf+86,p.tags_inliers);
    write_float_le(buf+88,p.max_rpe_px); write_float_le(buf+92,p.total_area_px); write_float_le(buf+96,p.area_score);
    buf[100]=p.reject_code; buf[101]=p.time_source; write_le(buf+102,p.frame_id);
    write_le(buf+106,crc16_ccitt(buf+2,104));
}
