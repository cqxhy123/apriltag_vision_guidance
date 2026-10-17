#include "csv_logger.h"

#include <iostream>
#include <sstream>
#include <iomanip>
#include <cmath>
#include <vector>

using namespace std;

namespace {

string num(double v) {
    if (!std::isfinite(v)) return string();   // 非有限 → 空字段，绝不写 nan
    ostringstream o; o << fixed << setprecision(6) << v; return o.str();
}
string numI(long long v) { return to_string(v); }

string join(const vector<string>& f) {
    string s;
    for (size_t i = 0; i < f.size(); i++) { if (i) s += ','; s += f[i]; }
    return s;
}

} // namespace

const char* frame_csv_header() {
    return "timestamp_ms,frame_id,dt_ms,pose_ok,predicted,fading,guidance_tag_ok,reacquiring,reject_code,"
           "tags_detected,tags_inliers,total_area,warmup,lost_count,"
           "raw_t_x,raw_t_y,raw_t_z,raw_q_w,raw_q_x,raw_q_y,raw_q_z,"
           "fused_t_x,fused_t_y,fused_t_z,fused_q_w,fused_q_x,fused_q_y,fused_q_z,"
           "fused_roll_deg,fused_pitch_deg,fused_yaw_deg,fused_yaw_board_deg,fused_distance_m,"
           "vel_cam_x,vel_cam_y,vel_cam_z,vel_body_x,vel_body_y,vel_body_z,vel_clamped,"
           "pid_enabled,pid_roll_deg,pid_pitch_deg,pid_yaw_rate_dps,"
           "send_guidance,send_roll_deg,send_pitch_deg,send_yaw_rate_dps,send_flags,send_seq,"
           "tx_seq,tx_ok,guidance_session,packet_submitted,packet_status,sample_time_ms,receive_time_ms,max_rpe_px,area_score,time_source";
}

const char* tag_csv_header() {
    return "timestamp_ms,frame_id,tag_id,area_px,rpe,status,"
           "cx0,cy0,cx1,cy1,cx2,cy2,cx3,cy3,"
           "tvec_x,tvec_y,tvec_z,q_w,q_x,q_y,q_z";
}

// 列序必须与 frame_csv_header() 一致（共 60 列）。
string format_frame_row(const FrameLog& f) {
    vector<string> c;
    c.reserve(60);
    c.push_back(numI(f.timestamp_ms));
    c.push_back(numI(f.frame_id));
    c.push_back(num(f.dt_ms));
    c.push_back(f.pose_ok ? "1" : "0");
    c.push_back(f.predicted ? "1" : "0");
    c.push_back(f.fading ? "1" : "0");
    c.push_back(f.guidance_tag_ok ? "1" : "0");
    c.push_back(f.reacquiring ? "1" : "0");
    c.push_back(numI(f.reject_code));
    c.push_back(numI(f.tags_detected));
    c.push_back(numI(f.tags_inliers));
    c.push_back(num(f.total_area));
    c.push_back(numI(f.warmup));
    c.push_back(numI(f.lost_count));

    if (f.has_raw) {
        c.push_back(num(f.raw_t[0])); c.push_back(num(f.raw_t[1])); c.push_back(num(f.raw_t[2]));
        for (int i = 0; i < 4; i++) c.push_back(num(f.raw_q[i]));
    } else {
        for (int i = 0; i < 7; i++) c.push_back("");
    }

    if (f.has_fused) {
        c.push_back(num(f.fused_t[0])); c.push_back(num(f.fused_t[1])); c.push_back(num(f.fused_t[2]));
        for (int i = 0; i < 4; i++) c.push_back(num(f.fused_q[i]));
    } else {
        for (int i = 0; i < 7; i++) c.push_back("");
    }

    if (f.has_fused) {
        c.push_back(num(f.fused_euler_deg[0]));
        c.push_back(num(f.fused_euler_deg[1]));
        c.push_back(num(f.fused_euler_deg[2]));
        c.push_back(num(f.fused_yaw_board_deg));
        c.push_back(num(f.fused_distance_m));
    } else {
        for (int i = 0; i < 5; i++) c.push_back("");
    }

    c.push_back(num(f.vel_cam[0]));  c.push_back(num(f.vel_cam[1]));  c.push_back(num(f.vel_cam[2]));
    c.push_back(num(f.vel_body[0])); c.push_back(num(f.vel_body[1])); c.push_back(num(f.vel_body[2]));
    c.push_back(f.vel_clamped ? "1" : "0");

    c.push_back(f.pid_enabled ? "1" : "0");
    c.push_back(num(f.pid_target[0]));
    c.push_back(num(f.pid_target[1]));
    c.push_back(num(f.pid_target[2]));

    c.push_back(f.send_guidance ? "1" : "0");
    c.push_back(num(f.send_guidance_cmd[0]));
    c.push_back(num(f.send_guidance_cmd[1]));
    c.push_back(num(f.send_guidance_cmd[2]));
    c.push_back(numI(f.send_flags));
    c.push_back(numI(f.send_seq));

    c.push_back(numI(f.tx_seq));
    c.push_back(numI(f.tx_ok));
    c.push_back(std::to_string(f.guidance_session));
    c.push_back(f.packet_submitted ? "1" : "0");
    c.push_back(std::to_string(f.packet_status));
    c.push_back(std::to_string(f.sample_time_ms));
    c.push_back(std::to_string(f.receive_time_ms));
    c.push_back(num(f.max_rpe_px));
    c.push_back(num(f.area_score));
    c.push_back(std::to_string(f.time_source));
    return join(c);
}

// 列序必须与 tag_csv_header() 一致（共 21 列）。
string format_tag_row(const TagLog& t) {
    vector<string> c;
    c.reserve(21);
    c.push_back(numI(t.timestamp_ms));
    c.push_back(numI(t.frame_id));
    c.push_back(numI(t.tag_id));
    c.push_back(num(t.area_px));
    c.push_back(num(t.rpe));
    c.push_back(numI(t.status));
    for (int i = 0; i < 8; i++) c.push_back(num(t.corners[i]));
    if (t.has_pose) {
        c.push_back(num(t.tvec[0])); c.push_back(num(t.tvec[1])); c.push_back(num(t.tvec[2]));
        for (int i = 0; i < 4; i++) c.push_back(num(t.q[i]));
    } else {
        for (int i = 0; i < 7; i++) c.push_back("");
    }
    return join(c);
}

void CsvLogger::writer_loop() {
    std::deque<std::string> batch;
    auto last_flush = std::chrono::steady_clock::now();
    for (;;) {
        {
            std::unique_lock<std::mutex> lk(mtx_);
            cv_.wait_for(lk, std::chrono::milliseconds(kFlushIntervalMs), [this] {
                return !pending_.empty() || !running_.load(std::memory_order_relaxed);
            });
            if (pending_.empty() && !running_.load(std::memory_order_relaxed))
                break;
            batch.swap(pending_);
        }
        for (const auto& line : batch) write_one(line);
        batch.clear();
        if (!fs_.good()) {
            failed_.store(true, std::memory_order_release);
            running_.store(false, std::memory_order_release);
            break;
        }
        auto now = std::chrono::steady_clock::now();
        if (now - last_flush >= std::chrono::milliseconds(kFlushIntervalMs)) {
            fs_.flush();
            if (!fs_.good()) {
                failed_.store(true, std::memory_order_release);
                running_.store(false, std::memory_order_release);
                break;
            }
            last_flush = now;
        }
    }
}

bool CsvLogger::open(const std::string& path, const std::string& header) {
    // 重开前结束旧写线程；写盘失败留下的队列不能串入下一次检测日志。
    close();
    fs_.clear();
    failed_.store(false, std::memory_order_release);
    fs_.open(path);
    if (!fs_.is_open()) { failed_.store(true, std::memory_order_release); return false; }
    if (!header.empty()) fs_ << header << '\n';
    if (!fs_.good()) { failed_.store(true, std::memory_order_release); fs_.close(); return false; }
    running_ = true;
    dropped_ = 0;
    writer_thr_ = std::thread(&CsvLogger::writer_loop, this);
    return true;
}

void CsvLogger::write(std::string line) {
    if (!running_.load(std::memory_order_acquire)) return;
    std::lock_guard<std::mutex> lk(mtx_);
    if (pending_.size() >= kMaxPending) {
        // Writer thread is behind (slow disk). Bound memory by dropping the
        // oldest rows; detection must keep running even if logging lags.
        pending_.pop_front();
        ++dropped_;
        if (dropped_ % kDropWarnEvery == 0)
            std::cerr << "[CSV] writer lagging: dropped " << dropped_
                      << " rows (queue cap " << kMaxPending << ")" << std::endl;
    }
    pending_.push_back(std::move(line));
    cv_.notify_one();
}

void CsvLogger::close() {
    running_ = false;
    cv_.notify_all();
    if (writer_thr_.joinable()) writer_thr_.join();
    if (fs_.is_open()) fs_.close();
    {
        std::lock_guard<std::mutex> lk(mtx_);
        pending_.clear();
    }
    failed_.store(false, std::memory_order_release);
}

CsvLogger::~CsvLogger() {
    close();
}
