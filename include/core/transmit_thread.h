#pragma once

#include "types.h"
#include "serial_link.h"
#include "vision_protocol.h"
#include <thread>
#include <mutex>
#include <atomic>
#include <chrono>

/// Fixed-rate binary transmitter — sends MSG_GUIDANCE_TARGET frames (视觉制导
/// PID 输出的目标姿态角) and, when enabled, MSG_POSE_FEEDBACK frames (定点
/// 自稳定用的位姿量测). Also parses incoming IMU lines
/// ("I:ax,ay,az,gx,gy,gz") into last_imu.
/// Currently no GUI consumer reads last_imu; reserved for IMU fusion.
///
/// 「定长节拍」是本类的轮询节奏，不是发送周期：两路载荷各自「有新数据才发」
/// （发完立刻清标志），故实际下行率跟随检测帧率（约 20 Hz），且帧间隔不固定。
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

    /// Queue latest pose measurement for transmission (called from detection thread).
    /// 与 sendTarget 各自独立的新鲜标志 —— 一条量测只发一次，FC 侧无需按
    /// timestamp 去重。外推/丢失帧由调用方置 valid=false 后照样下发。
    void sendPose(const PoseFeedback& pose);

    /// **实测下行帧率**（帧/秒）：每秒真正写到串口线上的协议帧数（0x02 与 0x03
    /// 各算一帧），不是轮询节拍、也不是 write 次数。两帧都开时约为视觉帧率的 2 倍。
    /// 每秒结算一次，一阶平滑抑制抖动；未连接时为 0。
    double measuredFrameHz() const { return frame_hz_.load(); }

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
    PoseFeedback         pose_;        // 独立的第二路载荷（定点量测）
    bool                 has_pose_ = false;
    std::atomic<bool>    running_{true};

    std::atomic<bool>    serial_ok_{false};
    int                  write_fail_count_ = 0;
    static constexpr int kMaxWriteFails = 3;
    int tx_ms_;

    // 实测下行帧率（只由 loop 线程写，别处只读）
    std::atomic<double>  frame_hz_{0.0};
    double               framesInWindow_ = 0.0;
    std::chrono::steady_clock::time_point hzWindowStart_{};

    // ── Traffic snapshot (for the GUI serial monitor) ────────────────
    std::mutex        traffic_mtx_;
    std::string       last_tx_hex_;   // hex of the last successful TX burst
                                      // (guidance + pose frames written in one tick)
    std::string       rx_pending_;    // raw RX bytes since last takeTraffic()

    char imu_line_[128]{};
    int  imu_pos_ = 0;
};
