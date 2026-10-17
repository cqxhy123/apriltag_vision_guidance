#pragma once

#include "types.h"
#include "serial_link.h"
#include "vision_protocol.h"
#include <thread>
#include <mutex>
#include <atomic>
#include <chrono>

/// 单一视觉报文发送器：每个新快照最多发送一次，轮询不是重发。
/// 上行原始字节透传，不解析接收方状态。
class FixedRateTransmitter {
public:
    FixedRateTransmitter(int tx_interval_ms = 20)
        : tx_ms_(tx_interval_ms) {}

    void start();
    void stop();
    bool open(const char* port, int baud);
    bool open_auto(int baud);
    bool isConnected() const;

    /// Port actually connected to, else empty. **不碰串口 I/O 锁**（走端口名缓存）——
    /// 检测线程每帧都要问它，绝不能被串口读写的锁挡住。
    std::string connectedPort() const;
    /// Machine-readable reason of the last failed open (see SerialLink::last_error).
    std::string lastError() const;

    void sendPacket(const VisionPacket& packet);
    /// 撤销队列和已取走但尚未写入的快照。
    void discardPacket();
    /// 每秒成功写入本机串口的完整报文数。
    double measuredFrameHz() const { return frame_hz_.load(); }

    /// 取走最近一次完整报文写入结果；未有新结果时返回 false，避免同一结果
    /// 在后续多行 CSV 里重复出现。发送线程快于检测线程时只保留最新结果。
    static constexpr uint32_t kNoWrite = 0xFFFFFFFFu;
    bool takeLastWriteResult(uint16_t& seq, int& ok) {
        const uint32_t v = last_write_pack_.exchange(kNoWrite);
        if (v == kNoWrite) return false;
        seq = (uint16_t)(v >> 1);
        ok  = (int)(v & 1u);
        return true;
    }

    /// Take newly transmitted frame bytes (hex) and raw bytes
    /// received since the previous call. Thread-safe; GUI worker polls every
    /// 100ms independently of camera frames.
    /// @return true if at least one side has new content.
    bool takeTraffic(std::string& txHex, std::string& rxText);

    ~FixedRateTransmitter();

private:
    void loop();
    bool tryWritePacket(VisionPacket packet, int64_t generated_ms, uint64_t generation);
    int  readIncoming();   // receive + accumulate raw bytes；返回本次读到的字节数
    void setConnectedPort(const char* p);   // 端口名缓存（open/重连时更新）

    SerialLink           sl_;
    std::thread          thr_;
    std::mutex           mtx_;
    mutable std::mutex io_mtx_; // serializes sl_ use vs loop-thread / retry reopen
    VisionPacket latest_;
    bool has_data_ = false;
    std::atomic<bool> running_{false};
    uint64_t target_generation_ = 0;
    uint64_t reference_epoch_ = 0; // mtx_保护；每个重置事件递增，防止写入期间的新重置被清除
    bool reference_reset_pending_ = false; // 直到含重置标记的图像报文成功写入
    std::atomic<uint32_t> last_write_pack_{kNoWrite};   // seq<<1|ok，见 takeLastWriteResult()
    std::atomic<uint32_t> skipped_stale_{0};            // 超龄未发快照数
    int64_t t_latched_ms_ = -1; // 与 latest_ 共用 mtx_，读取时一起复制
    // 排队超过200ms的完整快照丢弃，避免将积压数据标为新鲜输出。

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
    std::string       last_tx_hex_;   // new successful TX burst since last takeTraffic
                                      // (one complete visual packet)
    std::string       rx_pending_;    // raw RX bytes since last takeTraffic()

    // 端口名缓存（读侧无锁路径用）。锁序固定：io_mtx_ → port_mtx_，绝不反向。
    mutable std::mutex port_mtx_;
    std::string        connected_port_;
};
