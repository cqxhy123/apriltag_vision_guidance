#include "pid_guidance.h"
#include <algorithm>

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
    const auto sameTuning = [](const PidTuning& a, const PidTuning& b) {
        return a.kp == b.kp && a.ki == b.ki && a.kd == b.kd
            && a.out_limit == b.out_limit;
    };
    // 重复应用或只修改速度平滑时，不能把已有积分当成一次重新整定清空。
    if (cfg_.enabled == c.enabled && cfg_.standoff_m == c.standoff_m
        && cfg_.fade_deg_per_s == c.fade_deg_per_s
        && cfg_.vel_limit_mps == c.vel_limit_mps && cfg_.min_tags == c.min_tags
        && sameTuning(cfg_.roll, c.roll) && sameTuning(cfg_.pitch, c.pitch)
        && sameTuning(cfg_.yaw, c.yaw)) return;
    cfg_ = c;
    // 用户降低限幅时，旧输出必须立刻符合新范围；丢失回中也不能越界。
    outRoll_ = std::clamp(outRoll_, -std::fabs(c.roll.out_limit), std::fabs(c.roll.out_limit));
    outPitch_ = std::clamp(outPitch_, -std::fabs(c.pitch.out_limit), std::fabs(c.pitch.out_limit));
    outYaw_ = std::clamp(outYaw_, -std::fabs(c.yaw.out_limit), std::fabs(c.yaw.out_limit));
    // 只清积分，**保留** outRoll_/outPitch_/outYaw_：配置是运行中热更的，
    // 保留新限幅内的指令量，清掉它会让目标姿态角/偏航角速度瞬间跳变，而飞控姿态外环的 D 项作用在误差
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
    const double lim = std::fabs(g.out_limit);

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

    // 只要启用，指令就是权威的 —— 包括回中期间。回中帧发 valid=1 的动机是
    // **连贯性**：PC 自己的角度斜坡比飞控侧的接管过渡更贴合本模块的 PID 状态，
    // 中途切成 valid=0 会打断这条斜坡。丢失由 fading 位单独标记。
    // （注：早期注释说飞控"按 valid=false 走失效保护把舵机打回中位"——那是已不
    //  存在的 V5.2 行为；v5 里 valid=0 只是把控制交回 SBUS 并平滑回中，不是阶跃。）
    o.valid = true;
    o.predicted = in.predicted;

    const double dt = std::fmin(std::fmax(in.dt_s, 0.001), 0.25);

    // 输入必须有限。NaN 会让 channel() 里的限幅比较（NaN > lim 恒为假）全部失效，
    // 一旦写进积分器就**永远是 NaN**（只有 configure() 才清），再被 packAngle 的
    // lround 变成垃圾定值 —— 下发出去是满偏指令，比丢帧更坏。串口是系统边界，
    // 非有限输入一律与视觉丢失同等对待（按速率回中，后面也会清零积分）。
    const bool finiteInput = std::isfinite(in.px) && std::isfinite(in.py)
        && std::isfinite(in.platform_yaw_deg)
        && std::isfinite(in.vx) && std::isfinite(in.vy);

    if (!in.valid || !finiteInput) {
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

        // D 源是平台相对平动速度的机体系分量：pitch 吃 vx（前向），roll 吃 vy（横向）。
        // yaw 没有角速率估计，恒传 0（kd 失效）。
        outRoll_  = channel(intRoll_,  cfg_.roll,  eRoll,  in.vy, dt, integrate);
        outPitch_ = channel(intPitch_, cfg_.pitch, ePitch, in.vx, dt, integrate);
        outYaw_   = channel(intYaw_,   cfg_.yaw,   eYaw,   0.0,   dt, integrate);
    }

    o.roll_deg  = outRoll_;
    o.pitch_deg = outPitch_;
    o.yaw_rate_dps = outYaw_;
    return o;
}
