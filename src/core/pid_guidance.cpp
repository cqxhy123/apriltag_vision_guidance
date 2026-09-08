#include "pid_guidance.h"

void PidGuidance::configure(const PidConfig& c)
{
    cfg_ = c;
    reset();
}

void PidGuidance::reset()
{
    intRoll_ = intPitch_ = intYaw_ = 0.0;
    prevRoll_ = prevPitch_ = prevYaw_ = 0.0;
    rollInit_ = pitchInit_ = yawInit_ = false;
}

double PidGuidance::channel(double& integ, double& prevErr, bool& inited,
                            const PidTuning& g, double err, double dt)
{
    const double lim = std::fabs(g.out_limit_deg);

    integ += err * dt;
    // 积分抗饱和：积分项单独限制在输出限幅当量内，防超调/停机后积分堆积
    const double iMax = (g.ki != 0.0) ? lim / std::fabs(g.ki) : lim;
    if (integ >  iMax) integ =  iMax;
    if (integ < -iMax) integ = -iMax;

    const double deriv = inited ? (err - prevErr) / dt : 0.0;
    prevErr = err;
    inited = true;

    double out = g.kp * err + g.ki * integ + g.kd * deriv;
    if (out >  lim) out =  lim;
    if (out < -lim) out = -lim;
    return out;
}

PidGuidance::Output PidGuidance::update(const Input& in)
{
    Output o;
    o.enabled = cfg_.enabled;
    o.off_vert_m = in.pz;
    o.range_m = in.px;

    if (!cfg_.enabled) {
        reset();                       // 关闭期间不累积积分
        return o;
    }
    o.valid = in.valid;
    o.predicted = in.predicted;
    if (!in.valid) {                   // 彻底丢失：清状态，由上层保持上次目标角
        reset();
        return o;
    }

    const double dt = std::fmin(std::fmax(in.dt_s, 0.001), 0.25);

    double eRoll = in.py;
    if (std::fabs(eRoll) < cfg_.deadband_m) eRoll = 0.0;
    double ePitch = in.px - cfg_.standoff_m;
    if (std::fabs(ePitch) < cfg_.deadband_m) ePitch = 0.0;
    const double eYaw = in.platform_yaw_deg;

    o.roll_deg  = channel(intRoll_,  prevRoll_,  rollInit_,  cfg_.roll,  eRoll,  dt);
    o.pitch_deg = channel(intPitch_, prevPitch_, pitchInit_, cfg_.pitch, ePitch, dt);
    o.yaw_deg   = channel(intYaw_,   prevYaw_,   yawInit_,   cfg_.yaw,   eYaw,   dt);

    o.err_roll_m  = eRoll;
    o.err_pitch_m = ePitch;
    o.err_yaw_deg = eYaw;
    return o;
}
