#pragma once

#include <cstdint>
#include <cstring>
#include <cmath>

// ============================================================================
// PC → STM32 下行协议：帧各自独立开关、可同时下发
// ============================================================================
// 飞控按自己当前模式订阅其中一帧；PC 侧**没有模式概念**。
//
//   0x02 MSG_GUIDANCE_TARGET    (13B)  制导模式：PC 闭位置环，下发姿态**指令**（旧版）
//   0x04 MSG_GUIDANCE_TARGET_V2 (21B)  同上，但带 **seq+timestamp+ttl**、yaw 为角速率
//                                      —— 由 `guidance_v2_enabled` 切换，默认由 V3 优先；两版
//                                      互斥（同一节拍只发其一），飞控同时能解两帧。
//   0x03 MSG_POSE_FEEDBACK      (30B)  定点模式：PC 当传感器，下发位姿**量测**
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
// 视觉制导 PID 输出：飞控消费期望 roll/pitch 与 yaw 目标角速率。竖直标签板约定：期望机头
// 对板面法线、相机瞄向板中心并保持 standoff 距离。
//
// 偏移  长度  字段            类型       说明
// 0     2     sync            0xAA55    帧头
// 2     1     msg_id          0x02      消息类型
// 3     1     length          7         载荷长度
// 4     2     roll_cmd_×100   int16     目标横滚指令(°) ×100
// 6     2     pitch_cmd_×100  int16     目标俯仰指令(°) ×100
// 8     2     yaw_legacy      int16     旧版保留字段，PC 固定发送 0
// 10    1     flags           uint8     bit0=可用 bit1=含外推 bit2=正在回中
// 11    2     crc16           uint16    覆盖偏移 2..10
//
// ⚠ v1 的 yaw 历史量纲不一致，PC 固定发送 0，飞控也丢弃该字段。启用偏航制导必须
// 使用 v2/v3；两版把 yaw 明确定义为目标角速率(°/s)。
// roll/pitch 是**绝对期望姿态角**，与 v5 的 SBUS 摇杆同一入口、同一限幅(±30°)。
//
// bit0「可用」= 本帧指令权威，请跟随。视觉丢失回中期间指令仍然权威（角度在按
// 速率归零），此时 可用=1 且 回中=1。**v5 没有"按失效保护把舵机打回中位"的分支**
// （早期注释引用的 `V5.2 Control_ForceSafe` 属已不存在的版本）：发 可用=0 只是让
// 解析端 `APP_Guidance_Stop()`、控制交回 SBUS，再走正常姿态外环回中。
//
// **本帧没有 timestamp**：指令年龄只能由到达时刻估计（0x03 有 timestamp）。

static constexpr uint8_t  GUIDANCE_MSG_ID = 0x02;
static constexpr uint8_t  GUIDANCE_PAYLOAD_LEN = 7;
static constexpr uint8_t  GUIDANCE_FRAME_LEN   = 13;

struct AttitudeTarget {
    float roll_deg = 0;
    float pitch_deg = 0;
    float yaw_rate_dps = 0;  // v2/v3 目标偏航角速率；v1 打包时固定写 0
    bool  usable = false;    // wire flags bit0：本帧指令可用（权威）
    bool  predicted = false; // bit1：PID 吃的是外推位姿
    bool  fading = false;    // bit2：视觉丢失，正在按速率回中
    // v2 帧专用（v1 打包忽略）：指令序号与生成时刻。**每条新指令 +1**（发送线程不重发，
    // 故同一 seq 重复基本只来自链路层重复/乱序）。飞控据此判丢包/重排/重复。
    uint16_t seq = 0;
    uint32_t timestamp_ms = 0;   // 生成时刻，PC steady_clock 相对进程起点(ms)
    uint64_t session_id = 0;    // v3: PC 持久化递增会话；检测启动时分配，视频循环不变
};

inline void pack_target_frame(uint8_t* buf, const AttitudeTarget& t) {
    auto packAngle = [](int16_t& dst, float deg) {
        // 串口是系统边界：NaN/Inf 传给 std::lround 是 UB（不是"合理截断"）。
        // 与 pack_pose_frame 的 sane() 同一处理 —— PID 侧已有 isfinite 守卫，
        // 这里是最后一道，防将来有人绕过 PidGuidance 直接填 AttitudeTarget。
        if (!std::isfinite(deg)) deg = 0.0f;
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
    packAngle(y, 0.0f);             // v1 yaw 量纲含混，禁止下发
    write_le<int16_t>(buf + 4, r);
    write_le<int16_t>(buf + 6, p);
    write_le<int16_t>(buf + 8, y);
    buf[10] = flags;

    uint16_t crc = crc16_ccitt(buf + 2, GUIDANCE_PAYLOAD_LEN + 2);  // msg_id..flags (9B)
    write_le<uint16_t>(buf + 11, crc);
}

// ============================================================================
// MSG_GUIDANCE_TARGET_V2 — 带序号+时间戳的指令帧 (21 字节, msg_id = 0x04)
// ============================================================================
// 与 0x02 同义（PC 闭位置环的姿态指令），额外带 **seq + timestamp + ttl**，并把
// yaw 明确定义为**角速率(°/s)**（0x02 的兼容字段固定为 0 且飞控忽略）。
// **必须新开 msg_id**：v5 解析对每个 id 要求精确长度，改 0x02 会因长度门不符被丢。
// 旧固件遇到本帧会在长度门安全丢弃（sync_drops++），不破坏解析 —— 见 v5/Core/Src/app_vision.c。
//
// 偏移  长度  字段            类型       说明
// 0     2     sync            0xAA55     帧头
// 2     1     msg_id          0x04
// 3     1     length          15         载荷长度
// 4     2     seq             uint16     指令序号；每条新指令 +1
// 6     4     timestamp_ms    uint32     生成时刻，PC steady_clock 相对进程起点(ms)
// 10    2     ttl_ms          uint16     指令有效时长；FC 取 min(ttl,500)，500 仍为硬上限
// 12    2     roll_cmd_×100   int16      目标横滚指令(°)
// 14    2     pitch_cmd_×100  int16      目标俯仰指令(°)
// 16    2     yaw_rate_×100   int16      目标偏航**角速率**(°/s)；PC 暂恒 0
// 18    1     flags           uint8      bit0 可用 / bit1 含外推 / bit2 正在回中
// 19    2     crc16           uint16     覆盖偏移 2..18，共 17B
//
// 发送线程不重发；载荷/提交时间原子快照，取得I/O锁后检查200ms预算。
// V2重复/倒序不续命，静默不清序号。默认V3(0x05)使用持久化递增会话，
// 不再依赖静默判断PC重启；详见 docs/guidance_v3.md。

static constexpr uint8_t  GUIDANCE_V2_MSG_ID      = 0x04;
static constexpr uint8_t  GUIDANCE_V2_PAYLOAD_LEN = 15;
static constexpr uint8_t  GUIDANCE_V2_FRAME_LEN   = 21;
// 指令有效时长默认值（ms）：PC ~20Hz 出新指令，200ms ≈ 4 帧，短于飞控 500ms 硬上限。
static constexpr uint16_t GUIDANCE_TTL_MS         = 200;

inline void pack_target_frame_v2(uint8_t* buf, const AttitudeTarget& t,
                                 uint16_t ttl_ms = GUIDANCE_TTL_MS) {
    auto packAngle = [](int16_t& dst, float deg) {
        if (!std::isfinite(deg)) deg = 0.0f;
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
    buf[2] = GUIDANCE_V2_MSG_ID;
    buf[3] = GUIDANCE_V2_PAYLOAD_LEN;
    write_le<uint16_t>(buf + 4,  t.seq);
    write_le<uint32_t>(buf + 6,  t.timestamp_ms);
    write_le<uint16_t>(buf + 10, ttl_ms);
    int16_t r, p, y;
    packAngle(r, t.roll_deg);
    packAngle(p, t.pitch_deg);
    packAngle(y, t.yaw_rate_dps);  // v2/v3 语义 = 角速率(°/s)
    write_le<int16_t>(buf + 12, r);
    write_le<int16_t>(buf + 14, p);
    write_le<int16_t>(buf + 16, y);
    buf[18] = flags;

    uint16_t crc = crc16_ccitt(buf + 2, GUIDANCE_V2_PAYLOAD_LEN + 2);   // msg_id..flags (17B)
    write_le<uint16_t>(buf + 19, crc);
}

// v3: 新 ID，旧 0x04 不改。payload=session_id:u64 + v2 payload，29B 总长。
// session 必须持久化严格递增；FC 只接受更大 session，同 session 按 seq 判新旧。
static constexpr uint8_t GUIDANCE_V3_MSG_ID = 0x05;
static constexpr uint8_t GUIDANCE_V3_PAYLOAD_LEN = 23;
static constexpr uint8_t GUIDANCE_V3_FRAME_LEN = 29;
inline void pack_target_frame_v3(uint8_t* buf, const AttitudeTarget& t,
                                 uint16_t ttl_ms = GUIDANCE_TTL_MS) {
    uint8_t v2[GUIDANCE_V2_FRAME_LEN];
    pack_target_frame_v2(v2, t, ttl_ms);
    write_le<uint16_t>(buf, FRAME_SYNC);
    buf[2] = GUIDANCE_V3_MSG_ID;
    buf[3] = GUIDANCE_V3_PAYLOAD_LEN;
    write_le<uint64_t>(buf + 4, t.session_id);
    std::memcpy(buf + 12, v2 + 4, GUIDANCE_V2_PAYLOAD_LEN);
    write_le<uint16_t>(buf + 27, crc16_ccitt(buf + 2, 25));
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
    // 串口是系统边界：IPPE/融合若产出 NaN/Inf，原样下发会让飞控解析端中毒。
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
