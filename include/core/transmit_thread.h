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
/// 自稳定用的位姿量测)。上行只做**原始字节透传**（供串口面板显示），不做任何解析：
/// 当前协议没有 PC 需要的上行消息；飞控若将来要加，先定义格式（编码/频率/单位）。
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

    /// Port actually connected to, else empty. **不碰串口 I/O 锁**（走端口名缓存）——
    /// 检测线程每帧都要问它，绝不能被串口读写的锁挡住。
    std::string connectedPort() const;
    /// Machine-readable reason of the last failed open (see SerialLink::last_error).
    std::string lastError() const;

    /// Queue latest target attitude for transmission (called from detection thread).
    void sendTarget(const AttitudeTarget& target);
    /// 撤销尚未开始写入的旧目标；返回后不会再写这些旧目标。
    void discardTarget();

    /// 指令帧版本（三者互斥，优先级 **v3 > v2 > v1**），开始检测时推入、运行中不变：
    ///   v3(0x05) 持久会话 session_id + seq/timestamp/ttl（`guidance_v3_enabled`，默认开）
    ///   v2(0x04) seq/timestamp/ttl（`guidance_v2_enabled`）
    ///   v1(0x02) 旧格式
    /// 参数页勾选框只在下次启动切换（会话中禁止降级）。线程安全（atomic）。
    void setUseV2(bool use_v2) { use_v2_.store(use_v2, std::memory_order_relaxed); }
    void setUseV3(bool use_v3) { use_v3_.store(use_v3, std::memory_order_relaxed); }

    /// Queue latest pose measurement for transmission (called from detection thread).
    /// 与 sendTarget 各自独立的新鲜标志 —— 一条量测只发一次，FC 侧无需按
    /// timestamp 去重。外推/丢失帧由调用方置 valid=false 后照样下发。
    void sendPose(const PoseFeedback& pose);

    /// **本机写入帧率**（帧/秒）：每秒成功写入串口驱动的协议帧数（指令帧与 0x03
    /// 各算一帧），不是轮询节拍、也不是 write 次数。两帧都开时约为视觉帧率的 2 倍。
    /// 每秒结算一次，一阶平滑抑制抖动，空窗口归零；不代表飞控已收到。
    double measuredFrameHz() const { return frame_hz_.load(); }

    /// 取走最近一次指令帧写入结果；未有新结果时返回 false，避免同一结果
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
    bool tryWriteFrame(const uint8_t* data, int len, int64_t generated_ms,
                       int target_len, uint64_t generation, bool& target_written);
    int  readIncoming();   // receive + accumulate raw bytes；返回本次读到的字节数
    void setConnectedPort(const char* p);   // 端口名缓存（open/重连时更新）

    SerialLink           sl_;
    std::thread          thr_;
    std::mutex           mtx_;
    mutable std::mutex io_mtx_; // serializes sl_ use vs loop-thread / retry reopen
    AttitudeTarget       latest_;
    bool                 has_data_ = false;
    PoseFeedback         pose_;        // 独立的第二路载荷（定点量测）
    bool                 has_pose_ = false;
    std::atomic<bool>    running_{false};
    uint64_t target_generation_ = 0; // mtx_ 保护；撤销操作还先获取 io_mtx_
    std::atomic<bool>    use_v2_{true};   // 指令帧版本（见 setUseV2）
    std::atomic<bool>    use_v3_{true};   // 默认使用明确会话的 v3
    std::atomic<uint32_t> last_write_pack_{kNoWrite};   // seq<<1|ok，见 takeLastWriteResult()
    std::atomic<uint32_t> skipped_stale_{0};            // 超龄未发的指令帧计数（tryWriteFrame 每 128 条告警）
    int64_t t_latched_ms_ = -1; // 与 latest_ 共用 mtx_，读取时一起复制
    // 指令帧龄超此值(ms)则**不发**：发送线程若被串口写阻塞/抢占，锁存指令会滞留；把
    // 它当"新指令"发出去会让飞控按**过期**位姿执行一段。宁可不发(飞控超时交回)。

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
                                      // (guidance + pose frames written in one tick)
    std::string       rx_pending_;    // raw RX bytes since last takeTraffic()

    // 端口名缓存（读侧无锁路径用）。锁序固定：io_mtx_ → port_mtx_，绝不反向。
    mutable std::mutex port_mtx_;
    std::string        connected_port_;
};
