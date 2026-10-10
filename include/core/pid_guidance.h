#pragma once

#include "types.h"
#include <cmath>

// ─── 视觉制导 PID：平台相对位置 → 目标姿态角 ──────────────────────────────
// Qt-free，只依赖 core。几何约定（竖直标签板，机体 FRD x前/y右/z下）：
//   pitch 通道 ← (px − standoff_m)   保持离板距离 D
//   roll  通道 ← py                  横向对中板中心
//   yaw   通道 ← 平台相对偏航(°)      输出目标偏航角速率(°/s)，默认 Kp=0
//   高度(pz)与油门不由本模块控制，故不在此输入。
//
// 每通道 D 项吃的是**平台相对平动速度的机体系分量**（由板系位置差分得到、
// 纯平动、已剔除相机自身转动耦合），不是误差的有限差分：
//   pitch 用 vx（前向），roll 用 vy（横向）。
// 位置 → 姿态 → 横向加速度 → 位置 是双积分器，纯 P 闭它无阻尼、必然等幅振荡；
// D 项是唯一让它收敛的东西。yaw 没有角速率估计来源，其 kd 无效（恒按 0 处理）。
//
// 输出符号：姿态指令 → 位置是**负增益** plant（命令 +pitch 是要朝板飞，px 减小），
// 代 u = Kp·e + Kd·ė 得特征方程 s² + b·Kd·s + b·Kp = 0，b>0，故 Kp>0 且 Kd>0
// 稳定。现场若发现方向反，必须**同时翻 Kp 与 Kd 的符号** —— D 项是相加项而非
// 乘 Kp，单独翻 Kp 会把 D 变成正反馈。
//
// 不设位置死区：中心附近的抖动由 D 项抑制。加死区只会在中心附近制造极限环，
// 并把定位精度直接卡死在死区宽度上。
class PidGuidance {
public:
    struct Input {
        double px = 0.0;             // 板中心相对机体 前 (m)
        double py = 0.0;             // 板中心相对机体 右 (m)
        double vx = 0.0;             // 平台相对机体 前向速度 (m/s)，pitch 的 D 源
        double vy = 0.0;             // 平台相对机体 右向速度 (m/s)，roll 的 D 源
        double platform_yaw_deg = 0; // 平台相对机体偏航(°)，正对≈0
        double dt_s = 0.033;         // 两次更新间隔 (s)
        bool valid = false;          // 融合有效（非 Lost）
        bool predicted = false;      // 融合丢失外推中
    };
    struct Output {
        bool enabled = false;
        bool valid = false;          // 指令是否权威；回中期间仍为 true（见 update）
        bool predicted = false;
        bool fading = false;         // 视觉丢失，正在按速率回中
        double roll_deg = 0.0;
        double pitch_deg = 0.0;
        double yaw_rate_dps = 0.0;
    };

    // 相同设置保留积分；实际改动清积分，保留新限幅内的上次输出。新会话调用 reset。
    void configure(const PidConfig& c);
    Output update(const Input& in);
    void reset();

private:
    double channel(double& integ, const PidTuning& g,
                   double err, double deriv, double dt, bool integrate);

    PidConfig cfg_;
    double intRoll_ = 0.0, intPitch_ = 0.0, intYaw_ = 0.0;
    // 上次指令角。视觉丢失时从这里按速率回中；配置热更时保留它以免指令跳变。
    double outRoll_ = 0.0, outPitch_ = 0.0, outYaw_ = 0.0;
};
