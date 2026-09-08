#include "pid_guidance.h"
#include "test_framework.h"

// ─── 视觉制导 PID 单元测试 ────────────────────────────────────────────────

static PidConfig cfgWith(double rollKp)
{
    PidConfig c;
    c.enabled = true;
    c.standoff_m = 1.5;
    c.deadband_m = 0.03;
    c.roll.kp = rollKp;
    c.pitch.kp = rollKp;
    c.yaw.kp = 0.0;          // 偏航通道默认停用
    c.roll.out_limit_deg = 30.0;
    c.pitch.out_limit_deg = 30.0;
    return c;
}

static PidGuidance::Input sample()
{
    PidGuidance::Input in;
    in.dt_s = 0.033;
    in.valid = true;
    return in;
}

TEST(pid_disabled_outputs_zero_and_resets)
{
    PidConfig c;                       // enabled = false
    PidGuidance pid;
    pid.configure(c);
    PidGuidance::Input in = sample();
    in.px = 5.0; in.py = 3.0;
    auto out = pid.update(in);
    CHECK(!out.enabled);
    CHECK(out.roll_deg == 0.0 && out.pitch_deg == 0.0 && out.yaw_deg == 0.0);
}

TEST(pid_proportional_mapping)
{
    PidGuidance pid;
    pid.configure(cfgWith(2.0));
    PidGuidance::Input in = sample();
    in.px = 2.0;                       // err = px − standoff(1.5) = +0.5
    in.py = 0.5;                       // err_roll = +0.5
    auto out = pid.update(in);
    CHECK(out.roll_deg == 1.0);        // 0.5 m × 2 deg/m
    CHECK(out.pitch_deg == 1.0);
    CHECK(out.yaw_deg == 0.0);         // kp=0
    CHECK(out.enabled);
}

TEST(pid_deadband_zeroes_small_errors)
{
    PidGuidance pid;
    pid.configure(cfgWith(2.0));
    PidGuidance::Input in = sample();
    in.px = 1.5;                       // 精确 D → 误差 0
    in.py = 0.01;                      // < deadband 0.03
    auto out = pid.update(in);
    CHECK(out.roll_deg == 0.0);
    CHECK(out.pitch_deg == 0.0);
}

TEST(pid_clamps_output_limit)
{
    PidConfig c = cfgWith(200.0);      // 超大增益触发限幅
    PidGuidance pid;
    pid.configure(c);
    PidGuidance::Input in = sample();
    in.py = 1.0;
    auto out = pid.update(in);
    CHECK(out.roll_deg == 30.0);       // out_limit_deg
}

TEST(pid_lost_resets_no_integral_windup)
{
    PidConfig c = cfgWith(2.0);
    c.roll.ki = 1.0;
    PidGuidance pid;
    pid.configure(c);

    PidGuidance::Input in = sample();
    in.py = 0.5;
    pid.update(in);                    // 积分累积
    in.valid = false;                  // 彻底丢失
    auto out = pid.update(in);
    CHECK(!out.valid);
    CHECK(out.roll_deg == 0.0);

    in.valid = true;                   // 恢复：应从干净状态起步
    auto out2 = pid.update(in);
    // 首帧输出 = kp·err + ki·(err·dt) = 1.0 + 0.0165（无上段积分残留堆积）
    CHECK(out2.roll_deg > 1.0 && out2.roll_deg < 1.02);
}
