#pragma once

#include "types.h"
#include <cmath>

// ─── 视觉制导 PID：平台相对位置 → 目标姿态角 ──────────────────────────────
// Qt-free，只依赖 core。几何约定（竖直标签板，机体 FRD x前/y右/z下）：
//   pitch 通道 ← (px − standoff_m)   保持离板距离 D
//   roll  通道 ← py                  横向对中板中心
//   yaw   通道 ← 平台相对偏航(°)      对齐机头（默认 Kp=0，标定后启用）
//   pz / px 仅监视，不出姿态。
// 输出符号取决于飞控姿态约定：若现场发现方向反，翻该通道 Kp 符号即可，
// Kp 允许为负。
class PidGuidance {
public:
    struct Input {
        double px = 0.0;             // 板中心相对机体 前 (m)
        double py = 0.0;             // 板中心相对机体 右 (m)
        double pz = 0.0;             // 板中心相对机体 下 (m)，仅监视
        double platform_yaw_deg = 0; // 平台相对机体偏航(°)，正对≈0
        double dt_s = 0.033;         // 两次更新间隔 (s)
        bool valid = false;          // 融合有效（非 Lost）
        bool predicted = false;      // 融合丢失外推中
    };
    struct Output {
        bool enabled = false;
        bool valid = false;
        bool predicted = false;
        double roll_deg = 0.0;
        double pitch_deg = 0.0;
        double yaw_deg = 0.0;
        double off_vert_m = 0.0;     // pz 监视（上下偏移）
        double range_m = 0.0;        // px 监视（到板距离）
        double err_roll_m = 0.0;     // 调试：送入 roll 通道的误差
        double err_pitch_m = 0.0;    // 调试：送入 pitch 通道的误差
        double err_yaw_deg = 0.0;    // 调试：送入 yaw 通道的误差
    };

    void configure(const PidConfig& c);
    Output update(const Input& in);
    void reset();

private:
    double channel(double& integ, double& prevErr, bool& inited,
                   const PidTuning& g, double err, double dt);

    PidConfig cfg_;
    double intRoll_ = 0.0, intPitch_ = 0.0, intYaw_ = 0.0;
    double prevRoll_ = 0.0, prevPitch_ = 0.0, prevYaw_ = 0.0;
    bool rollInit_ = false, pitchInit_ = false, yawInit_ = false;
};
