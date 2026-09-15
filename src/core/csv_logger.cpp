#include "csv_logger.h"

#include <iostream>

using namespace std;

bool CsvLogger::open(const string& path) {
    fs_.open(path);
    if (!fs_.is_open()) return false;
    fs_ << "timestamp_ms,frame_id,tag_id,t_x,t_y,t_z,"
        << "q_w,q_x,q_y,q_z,roll_deg,pitch_deg,yaw_deg,area_px,"
        << "fused_t_x,fused_t_y,fused_t_z,"
        << "fused_q_w,fused_q_x,fused_q_y,fused_q_z,"
        << "fused_roll_deg,fused_pitch_deg,fused_yaw_deg,"
        << "total_tags,total_area_px,fused_distance_m,"
        << "fused_vx_mps,fused_vy_mps,fused_vz_mps,"
        << "pid_roll_deg,pid_pitch_deg,pid_yaw_deg\n";
    running_ = true;
    dropped_ = 0;
    writer_thr_ = thread(&CsvLogger::writer_loop, this);
    return true;
}

void CsvLogger::write(const PoseData& pd) {
    if (!running_.load(memory_order_acquire)) return;
    lock_guard<mutex> lk(mtx_);
    if (pending_.size() >= kMaxPending) {
        // Writer thread is behind (slow disk). Bound memory by dropping the
        // oldest rows; detection must keep running even if logging lags.
        pending_.pop_front();
        ++dropped_;
        if (dropped_ % kDropWarnEvery == 0)
            cerr << "[CSV] writer lagging: dropped " << dropped_
                 << " rows (queue cap " << kMaxPending << ")" << endl;
    }
    pending_.push_back(pd);
    cv_.notify_one();
}

void CsvLogger::close() {
    running_ = false;
    cv_.notify_all();
    if (writer_thr_.joinable()) writer_thr_.join();
    if (fs_.is_open()) fs_.close();
}

CsvLogger::~CsvLogger() {
    close();
}
