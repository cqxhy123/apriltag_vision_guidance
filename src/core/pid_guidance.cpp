#include "pid_guidance.h"

namespace {

// 把 v 朝 0 移动最多 step，不越过 0。
double approachZero(double v, double step)
{
    if (std::fabs(v) <= step) return 0.0;
    return v - (v > 0.0 ? step : -step);
}

} // namespace

void PidGuidance::configure(const PidConfig& c)
{
    cfg_ = c;
    // 只清积分，**保留** outRoll_/outPitch_/outYaw_：配置是运行中热更的，
    // 清掉指令量会让目标姿态角瞬间跳变，而飞控姿态外环的 D 项作用在误差
    // 差分上，会把这一跳变成一次角速度冲击。
    intRoll_ = intPitch_ = intYaw_ = 0.0;
}

void PidGuidance::reset()
{
    intRoll_ = intPitch_ = intYaw_ = 0.0;
    outRoll_ = outPitch_ = outYaw_ = 0.0;
}

double PidGuidance::channel(double& integ, const PidTuning& g,
                            double err, double deriv, double dt, bool integrate)
{
    const double lim = std::fabs(g.out_limit_deg);

    if (integrate) {
        integ += err * dt;
        // 积分抗饱和：积分项单独限制在输出限幅当量内，防超调/停机后积分堆积
        const double iMax = (g.ki != 0.0) ? lim / std::fabs(g.ki) : lim;
        if (integ >  iMax) integ =  iMax;
        if (integ < -iMax) integ = -iMax;
    }

    double out = g.kp * err + g.ki * integ + g.kd * deriv;
    if (out >  lim) out =  lim;
    if (out < -lim) out = -lim;
    return out;
}

PidGuidance::Output PidGuidance::update(const Input& in)
{
    Output o;
    o.enabled = cfg_.enabled;

    if (!cfg_.enabled) {
        reset();                       // 关闭期间不累积任何状态，输出恒 0
        return o;
    }

    // 只要启用，指令就是权威的 —— 包括回中期间。以 valid=false 下发回中角是
    // 自相矛盾的：飞控若按 valid=false 走失效保护，会把舵机直接打回中位
    // （V5.2 的 Control_ForceSafe 绕过渐变限制），正是这里要避免的阶跃。
    // 丢失由 fading 位单独标记。
    o.valid = true;
    o.predicted = in.predicted;

    const double dt = std::fmin(std::fmax(in.dt_s, 0.001), 0.25);

    if (!in.valid) {
        // 视觉丢失：把上次指令按配置速率斜坡拉回 0。
        // 不冻结（飞机会一直朝旧方向修正、越修越偏），也不瞬时归零（给飞控
        // 姿态外环一记阶跃）。注意这是"滑行"而非"刹停"：姿态归零 = 横向力
        // 归零，飞机保持最后的相对速度漂移，需要靠遥控接手或另加阻尼项。
        o.fading = true;
        intRoll_ = intPitch_ = intYaw_ = 0.0;
        const double step = cfg_.fade_deg_per_s * dt;
        outRoll_  = approachZero(outRoll_,  step);
        outPitch_ = approachZero(outPitch_, step);
        outYaw_   = approachZero(outYaw_,   step);
    } else {
        const double eRoll  = in.py;
        const double ePitch = in.px - cfg_.standoff_m;
        const double eYaw   = in.platform_yaw_deg;

        // 外推帧的速度是模型外推出来的，拿它积分会被绕上去；只跑 P/D。
        const bool integrate = !in.predicted;

        // D 源是该通道误差的时间导数：d(px−D)/dt = vx，d(py)/dt = vy。
        // yaw 没有角速率估计，恒传 0（kd 失效）。
        outRoll_  = channel(intRoll_,  cfg_.roll,  eRoll,  in.vy, dt, integrate);
        outPitch_ = channel(intPitch_, cfg_.pitch, ePitch, in.vx, dt, integrate);
        outYaw_   = channel(intYaw_,   cfg_.yaw,   eYaw,   0.0,   dt, integrate);
    }

    o.roll_deg  = outRoll_;
    o.pitch_deg = outPitch_;
    o.yaw_deg   = outYaw_;
    return o;
}
