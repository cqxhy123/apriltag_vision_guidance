#pragma once

#include "types.h"
#include <fstream>
#include <iomanip>
#include <thread>
#include <mutex>
#include <condition_variable>
#include <deque>
#include <atomic>
#include <chrono>

class CsvLogger {
    std::ofstream fs_;
    std::thread writer_thr_;
    std::mutex mtx_;
    std::condition_variable cv_;
    std::deque<PoseData> pending_;
    std::atomic<bool> running_{false};

    // A slow disk (full drive / USB drive / AV scan) previously let pending_
    // grow without bound until the process ran out of memory. Cap the queue
    // and drop the oldest rows when the writer can't keep up. Also flush at
    // least once per second so a crash loses at most ~1s of data instead of
    // the whole std::ofstream buffer.
    static constexpr size_t kMaxPending      = 4096;  // ~1 MB at ~250 B/row
    static constexpr size_t kDropWarnEvery   = 1024;
    static constexpr int    kFlushIntervalMs = 1000;

    int64_t dropped_ = 0;

    void writer_loop() {
        std::deque<PoseData> batch;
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
            for (const auto& pd : batch) write_one(pd);
            batch.clear();
            auto now = std::chrono::steady_clock::now();
            if (now - last_flush >= std::chrono::milliseconds(kFlushIntervalMs)) {
                fs_.flush();
                last_flush = now;
            }
        }
    }

    void write_one(const PoseData& pd) {
        fs_ << std::fixed << std::setprecision(6);
        fs_ << pd.timestamp_ms << "," << pd.frame_id << "," << pd.tag_id << ","
            << pd.t[0] << "," << pd.t[1] << "," << pd.t[2] << ","
            << pd.q[0] << "," << pd.q[1] << "," << pd.q[2] << "," << pd.q[3] << ","
            << pd.euler_deg[0] << "," << pd.euler_deg[1] << "," << pd.euler_deg[2] << "," << pd.area_px << ","
            << pd.fused_t[0] << "," << pd.fused_t[1] << "," << pd.fused_t[2] << ","
            << pd.fused_q[0] << "," << pd.fused_q[1] << "," << pd.fused_q[2] << "," << pd.fused_q[3] << ","
            << pd.fused_euler_deg[0] << "," << pd.fused_euler_deg[1] << "," << pd.fused_euler_deg[2] << ","
            << pd.total_tags << "," << pd.total_area << "," << pd.fused_distance << ","
            << pd.fused_vel_mps[0] << "," << pd.fused_vel_mps[1] << "," << pd.fused_vel_mps[2] << ","
            << pd.pid_target_deg[0] << "," << pd.pid_target_deg[1] << "," << pd.pid_target_deg[2] << "\n";
    }

public:
    bool open(const std::string& path);
    void close();
    void write(const PoseData& pd);
    ~CsvLogger();
};
