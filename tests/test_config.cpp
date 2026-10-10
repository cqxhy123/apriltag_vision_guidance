#include "config.h"
#include "types.h"
#include "quaternion.h"
#include "test_framework.h"

#include <cstdio>
#include <fstream>
#include <map>
#include <string>

namespace {

std::string writeTempFile(const char* name, const std::string& content)
{
    std::string path = std::string("_agv_test_") + name;
    std::ofstream f(path);
    f << content;
    f.close();
    return path;
}

void removeTempFile(const std::string& path)
{
    std::remove(path.c_str());
}

} // namespace

TEST(read_tag_config_basic)
{
    std::string path = writeTempFile("tags.txt",
        "# comment line\n"
        "10 0.137 -0.21 0.21 0.0 0.0 0.0 0.0   # trailing comment\n"
        "9  0.137 -0.21 -0.21 0 0 0 0\n"
        "this line is not parseable and must be skipped\n"
        "7 0.0 0 0 0 0 0 0  # invalid (zero) size -> skipped\n"
        "3  0.078 0 0.14 0 0 0 0\n");

    std::map<int, TagConfig> cfgs;
    CHECK(read_tag_config(path, cfgs));

    CHECK(cfgs.size() == 3);               // bad + invalid-size lines dropped
    CHECK(cfgs.count(10) == 1);
    CHECK(cfgs.count(3) == 1);
    CHECK(cfgs.count(7) == 0);             // invalid size never inserted

    const TagConfig& t = cfgs[10];
    CHECK_NEAR(t.tag_size, 0.137, 1e-9);
    CHECK_NEAR(t.x, -0.21, 1e-9);
    CHECK_NEAR(t.y, 0.21, 1e-9);

    // Identity rotation + pure translation (x,y,z) -> T_platform_in_tag has
    // inverse translation (-x,-y,-z) and identity rotation.
    CHECK(t.T_platform_in_tag.rows == 4 && t.T_platform_in_tag.cols == 4);
    CHECK_NEAR(t.T_platform_in_tag.at<double>(0, 3), 0.21, 1e-9);   // -(-0.21)
    CHECK_NEAR(t.T_platform_in_tag.at<double>(1, 3), -0.21, 1e-9);  // -0.21
    CHECK_NEAR(t.T_platform_in_tag.at<double>(0, 0), 1.0, 1e-9);

    removeTempFile(path);
}

TEST(read_tag_config_missing_file_returns_false)
{
    std::map<int, TagConfig> cfgs;
    CHECK(!read_tag_config("_agv_test_does_not_exist.txt", cfgs));
}

TEST(read_filter_config_all_keys)
{
    std::string path = writeTempFile("filter.txt",
        "alpha_min = 0.30\n"
        "alpha_max = 0.70\n"
        "vel_alpha = 0.35\n"
        "ref_area = 5000.0\n"
        "reset_n = 10\n"
        "warmup_n = 3\n"
        "max_rpe = 3.0\n"
        "roi_margin = 0.3\n"
        "roi_full_frame_interval = 30\n"
        "gate_enabled = 0\n"
        "gate_slack_m = 0.8\n"
        "gate_k = 2.5\n"
        "reacquire_n = 5\n"
        "joint_pnp_enabled = 0\n"
        "joint_solve_eps_px = 0.7\n"
        "r_jump_max_deg = 40.0\n"
        "guidance_v2_enabled = 0\n"
        "guidance_v3_enabled = 0\n"
        "unknown_key = 42   # ignored\n"
        "# comment\n");

    FilterConfig fc;
    CHECK(read_filter_config(path, fc));
    CHECK_NEAR(fc.alpha_min, 0.30, 1e-9);
    CHECK_NEAR(fc.alpha_max, 0.70, 1e-9);
    CHECK_NEAR(fc.vel_alpha, 0.35, 1e-9);
    CHECK_NEAR(fc.ref_area, 5000.0, 1e-9);
    CHECK(fc.reset_n == 10);
    CHECK(fc.warmup_n == 3);
    CHECK_NEAR(fc.max_rpe, 3.0, 1e-9);
    CHECK_NEAR(fc.roi_margin, 0.3, 1e-9);
    CHECK(fc.roi_full_frame_interval == 30);
    CHECK(!fc.gate_enabled);
    CHECK_NEAR(fc.gate_slack_m, 0.8, 1e-9);
    CHECK_NEAR(fc.gate_k, 2.5, 1e-9);
    CHECK(fc.reacquire_n == 5);
    CHECK(!fc.joint_pnp_enabled);
    CHECK_NEAR(fc.joint_solve_eps_px, 0.7, 1e-9);
    CHECK_NEAR(fc.r_jump_max_deg, 40.0, 1e-9);
    CHECK(!fc.guidance_v2_enabled);
    CHECK(!fc.guidance_v3_enabled);

    removeTempFile(path);
}

TEST(read_filter_config_partial_overwrites_defaults)
{
    // Missing keys must keep the struct's defaults.
    std::string path = writeTempFile("filter2.txt", "max_rpe = 1.5\n");
    FilterConfig fc;
    CHECK(read_filter_config(path, fc));
    CHECK_NEAR(fc.max_rpe, 1.5, 1e-9);
    CHECK_NEAR(fc.alpha_min, 0.10, 1e-9);   // untouched default from types.h
    CHECK_NEAR(fc.ref_area, 5000.0, 1e-9);
    removeTempFile(path);
}

TEST(read_filter_config_missing_file_returns_false)
{
    FilterConfig fc;
    CHECK(!read_filter_config("_agv_test_no_filter.txt", fc));
}

TEST(read_filter_config_rejects_invalid_numeric_values)
{
    const auto path = writeTempFile("invalid_filter.txt",
        "alpha_min = nan\nalpha_max = inf\nvel_alpha = 0.6junk\n"
        "ref_area = 0\nreset_n = 1e30\nwarmup_n = 2.5\n"
        "roi_full_frame_interval = -1\nreacquire_n = 0\npid_min_tags = -inf\n"
        "pid_roll_kp = nan\npid_pitch_kd = -2.5\n");
    FilterConfig fc;
    const FilterConfig defaults;
    CHECK(read_filter_config(path, fc));
    CHECK_NEAR(fc.alpha_min, defaults.alpha_min, 1e-9);
    CHECK_NEAR(fc.alpha_max, defaults.alpha_max, 1e-9);
    CHECK_NEAR(fc.vel_alpha, defaults.vel_alpha, 1e-9);
    CHECK_NEAR(fc.ref_area, defaults.ref_area, 1e-9);
    CHECK(fc.reset_n == defaults.reset_n);
    CHECK(fc.warmup_n == defaults.warmup_n);
    CHECK(fc.roi_full_frame_interval == defaults.roi_full_frame_interval);
    CHECK(fc.reacquire_n == defaults.reacquire_n);
    CHECK(fc.pid.min_tags == defaults.pid.min_tags);
    CHECK_NEAR(fc.pid.roll.kp, defaults.pid.roll.kp, 1e-9);
    CHECK_NEAR(fc.pid.pitch.kd, -2.5, 1e-9);
    removeTempFile(path);
}

TEST(read_filter_config_pid_keys)
{
    std::string path = writeTempFile("filter_pid.txt",
        "pid_enabled = 1\n"
        "pid_standoff_m = 2.25\n"
        "pid_fade_deg_per_s = 45.0\n"
        "pid_vel_limit_mps = 1.5\n"
        "pid_min_tags = 4\n"
        "pid_roll_kp = 4.0\n"
        "pid_roll_ki = 0.1\n"
        "pid_roll_kd = 1.25\n"
        "pid_roll_limit_deg = 20.0\n"
        "pid_pitch_kp = 3.0\n"
        "pid_pitch_ki = 0.2\n"
        "pid_pitch_kd = 0.75\n"
        "pid_pitch_limit_deg = 25.0\n"
        "pid_yaw_kp = 0.5\n"
        "pid_yaw_ki = 0.0\n"
        "pid_yaw_kd = 0.0\n"
        "pid_yaw_rate_limit_dps = 15.0\n");

    FilterConfig fc;
    CHECK(read_filter_config(path, fc));
    CHECK(fc.pid.enabled);
    CHECK_NEAR(fc.pid.standoff_m, 2.25, 1e-9);
    CHECK_NEAR(fc.pid.fade_deg_per_s, 45.0, 1e-9);
    CHECK_NEAR(fc.pid.vel_limit_mps, 1.5, 1e-9);
    CHECK(fc.pid.min_tags == 4);
    CHECK_NEAR(fc.pid.roll.kp, 4.0, 1e-9);
    CHECK_NEAR(fc.pid.roll.ki, 0.1, 1e-9);
    CHECK_NEAR(fc.pid.roll.kd, 1.25, 1e-9);
    CHECK_NEAR(fc.pid.roll.out_limit, 20.0, 1e-9);
    CHECK_NEAR(fc.pid.pitch.kp, 3.0, 1e-9);
    CHECK_NEAR(fc.pid.pitch.ki, 0.2, 1e-9);
    CHECK_NEAR(fc.pid.pitch.kd, 0.75, 1e-9);
    CHECK_NEAR(fc.pid.pitch.out_limit, 25.0, 1e-9);
    CHECK_NEAR(fc.pid.yaw.kp, 0.5, 1e-9);
    CHECK_NEAR(fc.pid.yaw.out_limit, 15.0, 1e-9);

    removeTempFile(path);
}

// 死区已从控制律移除。旧配置里的 pid_deadband_m 必须被当作未知键忽略，
// 而不是悄悄写进某个字段。
TEST(read_filter_config_ignores_removed_deadband_key)
{
    std::string path = writeTempFile("filter_dead.txt", "pid_deadband_m = 0.02\n");
    FilterConfig fc;
    CHECK(read_filter_config(path, fc));
    CHECK(fc.pid.enabled == false);              // 未被其它键意外打开
    CHECK_NEAR(fc.pid.standoff_m, 1.5, 1e-9);    // 仍是 types.h 的默认
    CHECK(fc.pid.min_tags == 3);                 // 制导闸门默认值（types.h）
    removeTempFile(path);
}

// pose_feedback_enabled 与 pid_enabled 是两件独立的事（量测 vs 指令），
// 解析必须互不串扰。
TEST(read_filter_config_pose_feedback_independent_of_pid)
{
    std::string path = writeTempFile("filter_pose.txt",
        "pose_feedback_enabled = 1\n"
        "pid_enabled = 0\n");
    FilterConfig fc;
    CHECK(read_filter_config(path, fc));
    CHECK(fc.pose_feedback_enabled);
    CHECK(fc.pid.enabled == false);

    std::string path2 = writeTempFile("filter_pose2.txt",
        "pose_feedback_enabled = 0\n"
        "pid_enabled = 1\n");
    FilterConfig fc2;
    CHECK(read_filter_config(path2, fc2));
    CHECK(fc2.pose_feedback_enabled == false);
    CHECK(fc2.pid.enabled);

    removeTempFile(path);
    removeTempFile(path2);
}

TEST(read_filter_config_pose_feedback_defaults_off)
{
    FilterConfig fc;
    CHECK(fc.pose_feedback_enabled == false);   // types.h 默认关闭，安全侧
}
