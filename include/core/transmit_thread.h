#pragma once

#include "types.h"
#include "serial_link.h"
#include "vision_protocol.h"
#include <thread>
#include <mutex>
#include <atomic>
#include <chrono>

/// Fixed-rate binary transmitter — sends MSG_GUIDANCE_TARGET frames (视觉制导
/// PID 输出的目标姿态角) at a fixed interval. Also parses incoming IMU lines
/// ("I:ax,ay,az,gx,gy,gz") into last_imu.
/// Currently no GUI consumer reads last_imu; reserved for IMU fusion.
class FixedRateTransmitter {
public:
    FixedRateTransmitter(int tx_interval_ms = 20)
        : tx_ms_(tx_interval_ms) {}

    void start();
    void stop();
    bool open(const char* port, int baud);
    bool open_auto(int baud);
    bool isConnected() const;

    /// Port actually connected to (last_port) while serial_ok_, else empty.
    std::string connectedPort() const;
    /// Machine-readable reason of the last failed open (see SerialLink::last_error).
    std::string lastError() const;

    /// Queue latest target attitude for transmission (called from detection thread).
    void sendTarget(const AttitudeTarget& target);

    struct ImuData {
        float ax, ay, az;
        float gx, gy, gz;
    };
    ImuData last_imu = {};

    /// Copy the most recently transmitted frame (hex) and any raw bytes
    /// received since the previous call. Thread-safe; typically polled once
    /// per detection frame from the GUI worker thread.
    /// @return true if at least one side has new content.
    bool takeTraffic(std::string& txHex, std::string& rxText);

    ~FixedRateTransmitter();

private:
    void loop();
    bool tryWriteFrame(const uint8_t* data, int len);
    void readIncoming();   // receive + accumulate raw + parse IMU lines

    SerialLink           sl_;
    std::thread          thr_;
    std::mutex           mtx_;
    mutable std::mutex io_mtx_; // serializes sl_ use vs loop-thread / retry reopen
    AttitudeTarget       latest_;
    bool                 has_data_ = false;
    std::atomic<bool>    running_{true};

    std::atomic<bool>    serial_ok_{false};
    int                  write_fail_count_ = 0;
    static constexpr int kMaxWriteFails = 3;
    int tx_ms_;

    // ── Traffic snapshot (for the GUI serial monitor) ────────────────
    std::mutex        traffic_mtx_;
    std::string       last_tx_hex_;   // hex of the last successful TX frame
    std::string       rx_pending_;    // raw RX bytes since last takeTraffic()

    char imu_line_[128]{};
    int  imu_pos_ = 0;
};
