#pragma once

#include <cstdint>
#include <cstring>
#include <cmath>

// ============================================================================
// PC → STM32 下行协议：两帧，各自独立开关、可同时下发
// ============================================================================
// 飞控按自己当前模式订阅其中一帧；PC 侧**没有模式概念**。
//
//   0x02 MSG_GUIDANCE_TARGET (13B)  制导模式：PC 闭位置环，下发姿态**指令**
//   0x03 MSG_POSE_FEEDBACK   (30B)  定点模式：PC 当传感器，下发位姿**量测**
//
// 两帧共用同一套约定（一份解析代码通吃）：
//   - 帧头 sync(0xAA55) + msg_id + length；**length = 载荷字节数**
//     （帧长 = 4 + length + 2）。CRC 覆盖 msg_id..载荷末字节（length + 2 B）。
//   - 小端序；CRC-16/CCITT-FALSE（poly 0x1021、init 0xFFFF、无最终异或）。
//   - flags 位序一致：bit0 = 可用 / bit1 = 含外推 / bit2 = 正在回中。
//     「**可用**」只有一层含义：本帧内容可信、消费方可以直接用。两帧的差别只在
//     它**对消费方意味着什么**：0x02 可用 ⇒ 跟随该指令；0x03 可用 ⇒ 可喂估计器。
//     （旧文档把它写成"两帧 valid 语义相反"，那是把一个共享概念说成了两个概念。）
//
// 帧间隔**不固定**：两帧都是"有新数据才发"，下行率跟随视觉帧率（约 20 fps）。

// 同步字（小端写入后线上字节序为 AA 55）
static constexpr uint16_t FRAME_SYNC = 0x55AA;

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

// ============================================================================
// MSG_GUIDANCE_TARGET — 目标姿态角帧 (13 字节, msg_id = 0x02)
// ============================================================================
// 视觉制导 PID 输出：飞控只消费期望 roll/pitch/yaw。竖直标签板约定：期望机头
// 对板面法线、相机瞄向板中心并保持 standoff 距离。
//
// 偏移  长度  字段            类型       说明
// 0     2     sync            0xAA55    帧头
// 2     1     msg_id          0x02      消息类型
// 3     1     length          7         载荷长度
// 4     2     roll_cmd_×100   int16     目标横滚指令(°) ×100
// 6     2     pitch_cmd_×100  int16     目标俯仰指令(°) ×100
// 8     2     yaw_cmd_×100    int16     目标偏航指令(°) ×100
// 10    1     flags           uint8     bit0=可用 bit1=含外推 bit2=正在回中
// 11    2     crc16           uint16    覆盖偏移 2..10
//
// bit0「可用」= 本帧指令权威，请跟随。视觉丢失回中期间指令仍然权威（角度在按
// 速率归零），此时 可用=1 且 回中=1。若发 可用=0，飞控按失效保护会把舵机直接
// 打回中位，反而产生阶跃。
//
// **本帧没有 timestamp**：指令年龄只能由到达时刻估计（0x03 有 timestamp）。

static constexpr uint8_t  GUIDANCE_MSG_ID = 0x02;
static constexpr uint8_t  GUIDANCE_PAYLOAD_LEN = 7;
static constexpr uint8_t  GUIDANCE_FRAME_LEN   = 13;

struct AttitudeTarget {
    float roll_deg = 0;
    float pitch_deg = 0;
    float yaw_cmd_deg = 0;   // 目标偏航**指令**角（区别于 PoseFeedback::yaw_meas_deg）
    bool  usable = false;    // wire flags bit0：本帧指令可用（权威）
    bool  predicted = false; // bit1：PID 吃的是外推位姿
    bool  fading = false;    // bit2：视觉丢失，正在按速率回中
};

inline void pack_target_frame(uint8_t* buf, const AttitudeTarget& t) {
    auto packAngle = [](int16_t& dst, float deg) {
        long q = (long)std::lround(deg * 100.0);
        if (q > 32767) q = 32767;
        if (q < -32768) q = -32768;
        dst = (int16_t)q;
    };

    uint8_t flags = 0;
    if (t.usable)    flags |= 0x01;
    if (t.predicted) flags |= 0x02;
    if (t.fading)    flags |= 0x04;

    write_le<uint16_t>(buf + 0, FRAME_SYNC);
    buf[2] = GUIDANCE_MSG_ID;
    buf[3] = GUIDANCE_PAYLOAD_LEN;
    int16_t r, p, y;
    packAngle(r, t.roll_deg);
    packAngle(p, t.pitch_deg);
    packAngle(y, t.yaw_cmd_deg);
    write_le<int16_t>(buf + 4, r);
    write_le<int16_t>(buf + 6, p);
    write_le<int16_t>(buf + 8, y);
    buf[10] = flags;

    uint16_t crc = crc16_ccitt(buf + 2, GUIDANCE_PAYLOAD_LEN + 2);  // msg_id..flags (9B)
    write_le<uint16_t>(buf + 11, crc);
}

// ============================================================================
// MSG_POSE_FEEDBACK — 视觉位姿量测帧 (30 字节, msg_id = 0x03)
// ============================================================================
// 用途：**定点自稳定**。此模式下 PC 不是控制器而是传感器 —— 飞控自己的估计器
// 把本帧当「低频绝对量测」吃进去，补 IMU/GPS 的长期漂移。这与 0x02 的角色根本
// 不同：那个是 PC 闭完位置环后下的指令。
//
// 偏移  长度  字段            类型       说明
// 0     2     sync            0xAA55    帧头
// 2     1     msg_id          0x03      消息类型
// 3     1     length          24        载荷长度 (off 4..27)
// 4     4     timestamp_ms    uint32    采样时刻，PC steady_clock 相对进程起点(ms)
// 8     4     px              float32   板心在机体 X 前 (m)
// 12    4     py              float32   板心在机体 Y 右 (m)
// 16    4     pz              float32   板心在机体 Z 下 (m)
// 20    4     yaw_meas_deg    float32   机体相对板的真航向(°)，机头正对板心=0，
//                                        机头偏向板系 +X 为正（board_relative_yaw_deg）
// 24    1     confidence      uint8     0-100
// 25    1     tag_count       uint8     参与融合的内点标签数
// 26    1     max_rpe_x10     uint8     最大重投影误差 (px×10)
// 27    1     flags           uint8     bit0=可用 bit1=含外推（bit2 保留，恒 0）
// 28    2     crc16           uint16    覆盖偏移 2..27，共 26B
//
// px/py/pz 是**板心在机体系下的坐标**（机体 FRD），不是机体在世界系的位置。
// 飞控要拿它当"机体相对板/世界的位置"，用**自己估计的姿态**转过去即可：
//     p_body_in_board = −R_bw · p_board_in_body        // R_bw: 机体→板/世界
// 推导：t_C（板心在相机系）= t_B 经相机/机体轴置换（camera_to_body_frd）而来；
// 机体在板系的坐标 = −R_PCᵀ·t_C，把 t_C = Mᵀ·t_B、R_PC = (R_PB·M)ᵀ 代进去，
// 中间的两个置换矩阵 M·Mᵀ 抵消，得 −R_PB·t_B。注意是 **R_bw 右乘**，不是转置；
// 且**有负号**（量的是"机体相对板"，不是"板相对机体"）。
// 不要让 PC 先用视觉姿态转一遍 —— 视觉姿态误差会直接污染位置，且两个误差源相关。
//
// bit0「可用」= 本帧量测新鲜可信（与 0x02 的同一概念，只是消费方含义不同：
// 这里指的是"可以喂给估计器"）。外推帧 **可用=0 且 含外推=1**，飞控必须丢弃。
//
// timestamp_ms 是 PC 进程内的相对毫秒（steady_clock 减去启动点），**不是**绝对
// 时钟，飞控不可当挂钟用。它的用途是①估算量测年龄 ②判别量测是否真的更新
// —— 丢失期间重发的陈旧帧 timestamp 保持不变，飞控据此能区分
// 「链路活着但视觉瞎了」与「链路断了」。uint32 约 49.7 天回绕。

static constexpr uint8_t  POSE_FEEDBACK_MSG_ID = 0x03;
static constexpr uint8_t  POSE_FEEDBACK_PAYLOAD_LEN = 24;
static constexpr uint8_t  POSE_FEEDBACK_FRAME_LEN   = 30;

struct PoseFeedback {
    uint32_t timestamp_ms = 0;   // PC steady_clock 相对进程起点
    float    px = 0, py = 0, pz = 0;  // 板心在机体系 FRD (m)
    float    yaw_meas_deg = 0;   // 机体相对板真航向**量测**(°)
    uint8_t  confidence = 0;     // 0-100
    uint8_t  tag_count = 0;
    uint8_t  max_rpe_x10 = 0;
    bool     usable = false;     // wire flags bit0：量测新鲜可信（外推帧必须为 false）
    bool     predicted = false;  // bit1：融合正在外推，位置是猜的，FC 必须忽略
};

inline void pack_pose_frame(uint8_t* buf, const PoseFeedback& p) {
    // 串口是系统边界：EPnP/融合若产出 NaN/Inf，原样下发会让飞控解析端中毒。
    // 只洗浮点 —— 质量位是 uint8 字段，越界由调用方在赋值前钳位（类型层面
    // 已限制范围，本函数再夹一次是死代码）。
    auto sane = [](float v) { return std::isfinite(v) ? v : 0.0f; };

    uint8_t flags = 0;
    if (p.usable)    flags |= 0x01;
    if (p.predicted) flags |= 0x02;
    // bit2 保留（0x02 用「正在回中」，本帧无此概念，恒 0）

    write_le<uint16_t>(buf + 0, FRAME_SYNC);
    buf[2] = POSE_FEEDBACK_MSG_ID;
    buf[3] = POSE_FEEDBACK_PAYLOAD_LEN;
    write_le<uint32_t>(buf + 4,  p.timestamp_ms);
    write_le<float>   (buf + 8,  sane(p.px));
    write_le<float>   (buf + 12, sane(p.py));
    write_le<float>   (buf + 16, sane(p.pz));
    write_le<float>   (buf + 20, sane(p.yaw_meas_deg));
    buf[24] = p.confidence;
    buf[25] = p.tag_count;
    buf[26] = p.max_rpe_x10;
    buf[27] = flags;

    uint16_t crc = crc16_ccitt(buf + 2, POSE_FEEDBACK_PAYLOAD_LEN + 2);  // msg_id..flags (26B)
    write_le<uint16_t>(buf + 28, crc);
}
