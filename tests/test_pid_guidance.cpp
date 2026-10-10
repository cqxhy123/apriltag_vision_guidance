#include "pid_guidance.h"
#include "test_framework.h"

#include <cmath>
#include <limits>

// ─── 视觉制导 PID 单元测试 ────────────────────────────────────────────────

static PidConfig cfgWith(double rollKp)
{
    PidConfig c;
    c.enabled = true;
    c.standoff_m = 1.5;
    c.roll.kp = rollKp;
    c.pitch.kp = rollKp;
    c.yaw.kp = 0.0;          // 偏航通道默认停用
    c.roll.out_limit = 30.0;
    c.pitch.out_limit = 30.0;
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
    CHECK(out.roll_deg == 0.0 && out.pitch_deg == 0.0 && out.yaw_rate_dps == 0.0);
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
    CHECK(out.yaw_rate_dps == 0.0);    // kp=0
    CHECK(out.enabled);
    CHECK(out.valid);
    CHECK(!out.fading);
}

TEST(pid_reapplying_same_settings_preserves_integral)
{
    PidGuidance pid;
    auto cfg = cfgWith(0.0);
    cfg.roll.ki = 1.0;
    pid.configure(cfg);
    auto in = sample();
    in.py = 1.0;
    in.dt_s = 0.25;
    pid.update(in);
    const auto before = pid.update(in);
    CHECK_NEAR(before.roll_deg, 0.5, 1e-9);
    pid.configure(cfg);
    CHECK_NEAR(pid.update(in).roll_deg, 0.75, 1e-9);
    cfg.roll.ki = 2.0; // 实际改动增益仍清积分，避免继承旧积分量。
    pid.configure(cfg);
    CHECK_NEAR(pid.update(in).roll_deg, 0.5, 1e-9);
    pid.reset();
    CHECK_NEAR(pid.update(in).roll_deg, 0.5, 1e-9);
}

TEST(pid_lower_limits_apply_during_loss_fade)
{
    PidGuidance pid;
    auto cfg = cfgWith(40.0);
    cfg.yaw.kp = 2.0;
    pid.configure(cfg);
    auto in = sample();
    in.py = 0.5; in.px = 2.0; in.platform_yaw_deg = 10.0;
    CHECK_NEAR(pid.update(in).roll_deg, 20.0, 1e-9);
    cfg.roll.out_limit = cfg.pitch.out_limit = 2.0;
    cfg.yaw.out_limit = 1.0;
    pid.configure(cfg);
    in.valid = false;
    const auto out = pid.update(in);
    CHECK(out.fading);
    CHECK(std::fabs(out.roll_deg) <= 2.0 && std::fabs(out.pitch_deg) <= 2.0);
    CHECK(std::fabs(out.yaw_rate_dps) <= 1.0);
}

// 死区已移除：小误差也必须照常产生指令，否则定位精度被卡在死区宽度上。
TEST(pid_no_deadband_small_error_still_acts)
{
    PidGuidance pid;
    pid.configure(cfgWith(2.0));
    PidGuidance::Input in = sample();
    in.px = 1.5;                       // 精确 D → 误差 0
    in.py = 0.01;                      // 很小，但不再是死区
    auto out = pid.update(in);
    CHECK(out.roll_deg == 0.02);       // 0.01 m × 2 deg/m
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
    CHECK(out.roll_deg == 30.0);       // out_limit
}

TEST(pid_yaw_output_is_rate_and_obeys_its_limit)
{
    PidConfig c = cfgWith(0.0);
    c.yaw.kp = 2.0;              // 15° 视觉航向误差 -> 30°/s，随后被限幅
    c.yaw.out_limit = 20.0;
    PidGuidance pid;
    pid.configure(c);
    PidGuidance::Input in = sample();
    in.platform_yaw_deg = 15.0;
    auto out = pid.update(in);
    CHECK(out.yaw_rate_dps == 20.0);
}

// D 项吃实测速度：out = kp·e + kd·ė，其中 ė = vy。
// 误差正在扩大（vy 与 e 同号）→ D 加大指令；误差正在自行收敛（vy 与 e 反号）
// → D 减小指令。这是阻尼的定义，也是本改动最需要防的反号回归。
TEST(pid_velocity_term_provides_damping)
{
    PidConfig c = cfgWith(2.0);
    c.roll.kd = 1.0;

    auto outWithVy = [&](double vy) {
        PidGuidance pid;
        pid.configure(c);
        PidGuidance::Input in = sample();
        in.py = 0.5;                   // e = +0.5 → P 项 = 1.0
        in.vy = vy;
        return pid.update(in).roll_deg;
    };

    const double noVel = outWithVy(0.0);
    const double speeding = outWithVy(+0.5);   // 误差在扩大
    const double damping = outWithVy(-0.5);    // 误差在自行收敛

    CHECK_NEAR(noVel, 1.0, 1e-9);
    CHECK(speeding > noVel);           // D 强化：1.0 + 0.5
    CHECK(damping < noVel);            // D 抑制：1.0 − 0.5
    CHECK_NEAR(speeding, 1.5, 1e-9);
    CHECK_NEAR(damping,  0.5, 1e-9);
}

// 视觉丢失：按速率回中，不是瞬时归零、也不是冻结上次指令。
TEST(pid_loss_fades_to_zero_at_configured_rate)
{
    PidConfig c = cfgWith(40.0);       // py=0.5 → 20°
    c.fade_deg_per_s = 30.0;
    c.roll.out_limit = 45.0;

    PidGuidance pid;
    pid.configure(c);

    PidGuidance::Input in = sample();
    in.dt_s = 0.1;
    in.py = 0.5;
    CHECK_NEAR(pid.update(in).roll_deg, 20.0, 1e-9);

    in.valid = false;                  // 丢失
    auto f1 = pid.update(in);
    CHECK(f1.fading);
    CHECK(f1.valid);                   // 回中帧仍是权威指令（见 PidGuidance::update）
    CHECK_NEAR(f1.roll_deg, 17.0, 1e-9);   // 20 − 30·0.1，不是瞬时归零

    // 继续丢失 → 单调降到 0，且不越界
    double prev = f1.roll_deg;
    for (int i = 0; i < 20; ++i) {
        auto f = pid.update(in);
        CHECK(f.roll_deg <= prev + 1e-9);
        CHECK(f.roll_deg >= 0.0);
        prev = f.roll_deg;
    }
    CHECK(prev == 0.0);
}

// 配置是运行中热更的：清掉指令量会让目标角跳变，而飞控姿态外环的 D 项作用在
// 误差差分上，会把这一跳变成一次角速度冲击。故 configure() 必须保留上次输出。
TEST(pid_configure_keeps_last_output_no_step)
{
    PidConfig c = cfgWith(40.0);
    c.fade_deg_per_s = 30.0;
    c.roll.out_limit = 45.0;

    PidGuidance pid;
    pid.configure(c);

    PidGuidance::Input in = sample();
    in.dt_s = 0.1;
    in.py = 0.5;
    CHECK_NEAR(pid.update(in).roll_deg, 20.0, 1e-9);

    pid.configure(c);                  // 热更（参数不变）
    in.valid = false;
    auto out = pid.update(in);
    CHECK_NEAR(out.roll_deg, 17.0, 1e-9);   // 从 20 继续回中，而不是从 0 起跳
}

// 外推帧的位置是模型推出来的，拿它积分会被绕上去 —— 只跑 P/D。
TEST(pid_predicted_frames_skip_integration)
{
    PidConfig c;
    c.enabled = true;
    c.standoff_m = 1.5;
    c.roll.kp = 0.0; c.roll.kd = 0.0; c.roll.ki = 1.0;
    c.roll.out_limit = 30.0;

    PidGuidance pid;
    pid.configure(c);

    PidGuidance::Input in = sample();
    in.dt_s = 0.1;
    in.py = 1.0;
    in.predicted = false;
    CHECK_NEAR(pid.update(in).roll_deg, 0.1, 1e-9);   // integ = 1.0·0.1

    in.predicted = true;
    CHECK_NEAR(pid.update(in).roll_deg, 0.1, 1e-9);   // 积分未再累积
}

// 丢失不清积分就够了，但恢复后应从干净状态起步（无残留积分堆积）。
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
    CHECK(out.fading);
    // 丢失帧同步清零积分，故恢复后首帧输出 = kp·err + ki·(err·dt)，无残留堆积
    in.valid = true;
    auto out2 = pid.update(in);
    CHECK(out2.roll_deg > 1.0 && out2.roll_deg < 1.02);
}

// ─── 非有限输入（串口是系统边界）────────────────────────────────────────────
// NaN 会让 channel() 里的限幅比较全部失效（NaN > lim 恒为假），一旦写进积分器
// 就永远是 NaN（只有 configure() 才清），再被 packAngle 的 lround 变成垃圾定值
// → 下发出去是满偏指令，比丢帧更坏。故非有限输入必须整体按视觉丢失处理。
TEST(pid_non_finite_input_fades_and_does_not_poison_integrator)
{
    PidConfig c = cfgWith(40.0);
    c.fade_deg_per_s = 30.0;
    c.roll.ki = 1.0;                   // 有积分才谈得上被污染
    c.roll.out_limit = 45.0;

    PidGuidance pid;
    pid.configure(c);

    PidGuidance::Input in = sample();
    in.dt_s = 0.1;
    in.px = 1.5;                       // pitch 误差 0
    in.py = 0.5;
    CHECK_NEAR(pid.update(in).roll_deg, 20.05, 1e-9);   // 40·0.5 + 1·(0.5·0.1)

    in.py = std::numeric_limits<double>::quiet_NaN();
    auto bad = pid.update(in);
    CHECK(bad.fading);                 // 与丢失同等对待
    CHECK(bad.valid);                  // 回中帧仍是权威指令
    CHECK(std::isfinite(bad.roll_deg));
    CHECK(std::isfinite(bad.pitch_deg));
    CHECK_NEAR(bad.roll_deg, 17.05, 1e-9);   // 从 20.05 按 30°/s 回中，不是 NaN

    // 恢复后必须干净起步（积分已被回中分支清零），证明 NaN 没有留在积分器里
    in.py = 0.5;
    auto rec = pid.update(in);
    CHECK(std::isfinite(rec.roll_deg));
    CHECK_NEAR(rec.roll_deg, 20.05, 1e-9);
}

// 五个输入字段任意一个非有限都要被挡住（漏一个就是同一条中毒路径）。
TEST(pid_any_non_finite_input_field_is_treated_as_loss)
{
    const double nan = std::numeric_limits<double>::quiet_NaN();
    for (int which = 0; which < 5; ++which) {
        PidConfig c = cfgWith(40.0);
        c.fade_deg_per_s = 30.0;
        c.roll.out_limit = 45.0;

        PidGuidance pid;
        pid.configure(c);

        PidGuidance::Input in = sample();
        in.dt_s = 0.1;
        in.px = 1.5; in.py = 0.5;
        in.vx = 0.0; in.vy = 0.0;
        in.platform_yaw_deg = 0.0;
        CHECK_NEAR(pid.update(in).roll_deg, 20.0, 1e-9);

        if (which == 0) in.px = nan;
        if (which == 1) in.py = nan;
        if (which == 2) in.vx = nan;
        if (which == 3) in.vy = nan;
        if (which == 4) in.platform_yaw_deg = nan;

        auto out = pid.update(in);
        CHECK(out.fading);
        CHECK(std::isfinite(out.roll_deg) && std::isfinite(out.pitch_deg));
        CHECK(out.roll_deg < 20.0);    // 从 20 开始回中（未被 NaN 破坏）
    }
}
