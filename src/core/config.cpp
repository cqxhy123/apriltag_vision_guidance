#include "config.h"
#include "quaternion.h"
#include <fstream>
#include <sstream>
#include <iostream>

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
        try { v = stod(val); }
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
        else if (key == "pose_feedback_enabled") fc.pose_feedback_enabled = (v != 0.0);
        else if (key == "pid_enabled")   fc.pid.enabled  = (v != 0.0);
        else if (key == "pid_standoff_m")fc.pid.standoff_m = v;
        else if (key == "pid_fade_deg_per_s") fc.pid.fade_deg_per_s = v;
        else if (key == "pid_vel_limit_mps")  fc.pid.vel_limit_mps = v;
        else if (key == "pid_roll_kp")   fc.pid.roll.kp  = v;
        else if (key == "pid_roll_ki")   fc.pid.roll.ki  = v;
        else if (key == "pid_roll_kd")   fc.pid.roll.kd  = v;
        else if (key == "pid_roll_limit_deg")   fc.pid.roll.out_limit_deg = v;
        else if (key == "pid_pitch_kp")  fc.pid.pitch.kp = v;
        else if (key == "pid_pitch_ki")  fc.pid.pitch.ki = v;
        else if (key == "pid_pitch_kd")  fc.pid.pitch.kd = v;
        else if (key == "pid_pitch_limit_deg")  fc.pid.pitch.out_limit_deg = v;
        else if (key == "pid_yaw_kp")    fc.pid.yaw.kp  = v;
        else if (key == "pid_yaw_ki")    fc.pid.yaw.ki  = v;
        else if (key == "pid_yaw_kd")    fc.pid.yaw.kd  = v;
        else if (key == "pid_yaw_limit_deg")     fc.pid.yaw.out_limit_deg = v;
        else cout << "[CONFIG] Unknown key: " << key << endl;
    }
    cout << "[CONFIG] Filter: alpha=" << fc.alpha_min << "~" << fc.alpha_max
         << ", vel_alpha=" << fc.vel_alpha
         << ", ref=" << fc.ref_area << ", reset=" << fc.reset_n
         << ", warmup=" << fc.warmup_n << ", max_rpe=" << fc.max_rpe
         << ", roi_margin=" << fc.roi_margin
         << ", roi_ff_int=" << fc.roi_full_frame_interval
     << endl;
    cout << "[CONFIG] PID: enabled=" << (fc.pid.enabled ? "on" : "off")
         << ", standoff=" << fc.pid.standoff_m << "m"
         << ", fade=" << fc.pid.fade_deg_per_s << "deg/s"
         << ", vel_limit=" << fc.pid.vel_limit_mps << "m/s"
         << ", roll(kp=" << fc.pid.roll.kp << " ki=" << fc.pid.roll.ki
         << " kd=" << fc.pid.roll.kd << " lim=" << fc.pid.roll.out_limit_deg << "deg)"
         << ", pitch(kp=" << fc.pid.pitch.kp << " ki=" << fc.pid.pitch.ki
         << " kd=" << fc.pid.pitch.kd << " lim=" << fc.pid.pitch.out_limit_deg << "deg)"
         << ", yaw(kp=" << fc.pid.yaw.kp << " ki=" << fc.pid.yaw.ki
         << " kd=" << fc.pid.yaw.kd << " lim=" << fc.pid.yaw.out_limit_deg << "deg)"
     << endl;
    cout << "[CONFIG] PoseFeedback(定点量测帧): "
         << (fc.pose_feedback_enabled ? "on" : "off") << endl;
    return true;
}
