#include "config.h"
#include "quaternion.h"
#include <fstream>
#include <sstream>
#include <iostream>
#include <cmath>
#include <limits>
#include <stdexcept>

using namespace cv;
using namespace std;

bool read_tag_config(const string& filepath, map<int, TagConfig>& configs)
{
    ifstream f(filepath);
    if (!f.is_open()) {
        cerr << "[ERROR] Cannot open tag config: " << filepath << endl;
        return false;
    }

    string line;
    int line_no = 0;
    while (getline(f, line)) {
        line_no++;
        size_t pos = line.find('#');
        if (pos != string::npos) line = line.substr(0, pos);
        while (!line.empty() && isspace((unsigned char)line.front())) line.erase(0, 1);
        while (!line.empty() && isspace((unsigned char)line.back())) line.pop_back();
        if (line.empty()) continue;

        istringstream iss(line);
        TagConfig cfg;
        if (!(iss >> cfg.id >> cfg.tag_size >> cfg.x >> cfg.y >> cfg.z
                    >> cfg.roll >> cfg.pitch >> cfg.yaw)) {
            cerr << "[WARN] Tag config line " << line_no << " parse error, skipping." << endl;
            continue;
        }
        if (cfg.tag_size <= 0) {
            cerr << "[WARN] Tag " << cfg.id << " has invalid size, skipping." << endl;
            continue;
        }

        Mat R = euler_to_rot(cfg.roll, cfg.pitch, cfg.yaw);
        Mat t = (Mat_<double>(3, 1) << cfg.x, cfg.y, cfg.z);
        Mat T_tag_in_platform = build_4x4_transform(R, t);
        cfg.T_platform_in_tag  = inv_4x4(T_tag_in_platform);

        configs[cfg.id] = cfg;
        cout << "[CONFIG] Tag " << cfg.id << ": size=" << cfg.tag_size
             << "m, pos=(" << cfg.x << "," << cfg.y << "," << cfg.z
             << "), rpy=(" << cfg.roll << "," << cfg.pitch << "," << cfg.yaw << ")" << endl;
    }
    f.close();
    cout << "[CONFIG] Loaded " << configs.size() << " tag configurations." << endl;
    return !configs.empty();
}

bool read_filter_config(const string& filepath, FilterConfig& fc)
{
    ifstream f(filepath);
    if (!f.is_open()) {
        cout << "[CONFIG] No filter_config.txt — using defaults." << endl;
        return false;
    }
    string line;
    while (getline(f, line)) {
        size_t pos = line.find('#');
        if (pos != string::npos) line = line.substr(0, pos);
        while (!line.empty() && isspace((unsigned char)line.front())) line.erase(0, 1);
        while (!line.empty() && isspace((unsigned char)line.back())) line.pop_back();
        if (line.empty()) continue;
        size_t eq = line.find('=');
        if (eq == string::npos) continue;
        string key = line.substr(0, eq);
        string val = line.substr(eq + 1);
        while (!key.empty() && isspace((unsigned char)key.back())) key.pop_back();
        while (!val.empty() && isspace((unsigned char)val.front())) val.erase(0, 1);
        while (!val.empty() && isspace((unsigned char)val.back())) val.pop_back();
        double v;
        try {
            size_t consumed = 0;
            v = stod(val, &consumed);
            if (consumed != val.size() || !std::isfinite(v))
                throw std::invalid_argument("not a finite number");
            const bool integerKey = key == "reset_n" || key == "warmup_n"
                || key == "roi_full_frame_interval" || key == "reacquire_n"
                || key == "pid_min_tags";
            if (integerKey && (v < 1.0 || v > std::numeric_limits<int>::max()
                               || std::trunc(v) != v))
                throw std::invalid_argument("not a positive integer");
            if (key == "ref_area" && v <= 0.0)
                throw std::invalid_argument("area must be positive");
        }
        catch (...) {
            cerr << "[CONFIG] Bad value for " << key << ": " << val << endl;
            continue;
        }
        if      (key == "alpha_min")  fc.alpha_min = v;
        else if (key == "alpha_max")  fc.alpha_max = v;
        else if (key == "ref_area")   fc.ref_area  = v;
        else if (key == "reset_n")    fc.reset_n   = (int)v;
        else if (key == "warmup_n")   fc.warmup_n  = (int)v;
        else if (key == "max_rpe")    fc.max_rpe   = v;
        else if (key == "roi_margin") fc.roi_margin = v;
        else if (key == "roi_full_frame_interval") fc.roi_full_frame_interval = (int)v;
        else if (key == "vel_alpha")  fc.vel_alpha = v;
        else if (key == "gate_enabled") fc.gate_enabled = (v != 0.0);
        else if (key == "gate_slack_m") fc.gate_slack_m = v;
        else if (key == "gate_k")       fc.gate_k = v;
        else if (key == "reacquire_n")  fc.reacquire_n = (int)v;
        else if (key == "joint_pnp_enabled")  fc.joint_pnp_enabled = (v != 0.0);
        else if (key == "joint_solve_eps_px") fc.joint_solve_eps_px = v;
        else if (key == "r_jump_max_deg")     fc.r_jump_max_deg = v;
        else if (key == "pose_feedback_enabled") fc.pose_feedback_enabled = (v != 0.0);
        else if (key == "guidance_v3_enabled")   fc.guidance_v3_enabled = (v != 0.0);
        else if (key == "guidance_v2_enabled")   fc.guidance_v2_enabled = (v != 0.0);
        else if (key == "pid_enabled")   fc.pid.enabled  = (v != 0.0);
        else if (key == "pid_standoff_m")fc.pid.standoff_m = v;
        else if (key == "pid_fade_deg_per_s") fc.pid.fade_deg_per_s = v;
        else if (key == "pid_vel_limit_mps")  fc.pid.vel_limit_mps = v;
        else if (key == "pid_min_tags")       fc.pid.min_tags = (int)v;
        else if (key == "pid_roll_kp")   fc.pid.roll.kp  = v;
        else if (key == "pid_roll_ki")   fc.pid.roll.ki  = v;
        else if (key == "pid_roll_kd")   fc.pid.roll.kd  = v;
        else if (key == "pid_roll_limit_deg")   fc.pid.roll.out_limit = v;
        else if (key == "pid_pitch_kp")  fc.pid.pitch.kp = v;
        else if (key == "pid_pitch_ki")  fc.pid.pitch.ki = v;
        else if (key == "pid_pitch_kd")  fc.pid.pitch.kd = v;
        else if (key == "pid_pitch_limit_deg")  fc.pid.pitch.out_limit = v;
        else if (key == "pid_yaw_kp")    fc.pid.yaw.kp  = v;
        else if (key == "pid_yaw_ki")    fc.pid.yaw.ki  = v;
        else if (key == "pid_yaw_kd")    fc.pid.yaw.kd  = v;
        else if (key == "pid_yaw_rate_limit_dps" || key == "pid_yaw_limit_deg")
            fc.pid.yaw.out_limit = v; // 后者兼容旧配置
        else cout << "[CONFIG] Unknown key: " << key << endl;
    }
    cout << "[CONFIG] Filter: alpha=" << fc.alpha_min << "~" << fc.alpha_max
         << ", vel_alpha=" << fc.vel_alpha
         << ", ref=" << fc.ref_area << ", reset=" << fc.reset_n
         << ", warmup=" << fc.warmup_n << ", max_rpe=" << fc.max_rpe
         << ", roi_margin=" << fc.roi_margin
         << ", roi_ff_int=" << fc.roi_full_frame_interval
         << ", gate=" << (fc.gate_enabled ? "on" : "off")
         << "(slack=" << fc.gate_slack_m << "m,k=" << fc.gate_k << ")"
         << ", reacquire_n=" << fc.reacquire_n
         << ", joint_pnp=" << (fc.joint_pnp_enabled ? "on" : "off")
         << "(eps=" << fc.joint_solve_eps_px << "px,rjump=" << fc.r_jump_max_deg << "deg)"
     << endl;
    cout << "[CONFIG] PID: enabled=" << (fc.pid.enabled ? "on" : "off")
         << ", standoff=" << fc.pid.standoff_m << "m"
         << ", fade=" << fc.pid.fade_deg_per_s << "deg/s"
         << ", vel_limit=" << fc.pid.vel_limit_mps << "m/s"
         << ", min_tags=" << fc.pid.min_tags
         << ", roll(kp=" << fc.pid.roll.kp << " ki=" << fc.pid.roll.ki
         << " kd=" << fc.pid.roll.kd << " lim=" << fc.pid.roll.out_limit << "deg)"
         << ", pitch(kp=" << fc.pid.pitch.kp << " ki=" << fc.pid.pitch.ki
         << " kd=" << fc.pid.pitch.kd << " lim=" << fc.pid.pitch.out_limit << "deg)"
         << ", yaw(kp=" << fc.pid.yaw.kp << " ki=" << fc.pid.yaw.ki
         << " kd=" << fc.pid.yaw.kd << " lim=" << fc.pid.yaw.out_limit << "deg/s)"
     << endl;
    cout << "[CONFIG] PoseFeedback(定点量测帧): "
         << (fc.pose_feedback_enabled ? "on" : "off") << endl;
    cout << "[CONFIG] 指令帧版本: " << (fc.guidance_v3_enabled ? "v3(0x05,持久会话)" : (fc.guidance_v2_enabled ? "v2(0x04,序号+时间戳)" : "v1(0x02)"))
         << endl;
    return true;
}
