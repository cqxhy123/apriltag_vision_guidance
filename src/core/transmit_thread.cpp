#include "transmit_thread.h"
#include <iostream>
#include <chrono>
#include <utility>
#include "command_freshness.h"

using namespace std;
using namespace std::chrono;

void FixedRateTransmitter::sendTarget(const AttitudeTarget& target)
{
    lock_guard<mutex> lk(mtx_);
    latest_ = target;
    has_data_ = true;
    t_latched_ms_ = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
}

void FixedRateTransmitter::sendPose(const PoseFeedback& pose)
{
    lock_guard<mutex> lk(mtx_);
    pose_ = pose;
    has_pose_ = true;
}

void FixedRateTransmitter::discardTarget()
{
    // 与真正写入串行，既撤销队列，也使已取走但尚在等待 I/O 锁的快照失效。
    lock_guard<mutex> io(io_mtx_);
    lock_guard<mutex> lk(mtx_);
    ++target_generation_;
    has_data_ = false;
}

void FixedRateTransmitter::loop()
{
    hzWindowStart_ = steady_clock::now();
    framesInWindow_ = 0.0;

    while (running_.load(memory_order_acquire)) {
        this_thread::sleep_for(milliseconds(tx_ms_));
        if (!running_.load(memory_order_acquire)) break;

        AttitudeTarget t;  bool freshT;
        PoseFeedback   p;  bool freshP;
        int64_t generated_ms;
        uint64_t generation;
        {
            lock_guard<mutex> lk(mtx_);
            t = latest_;  freshT = has_data_;  has_data_ = false;
            generated_ms = t_latched_ms_;
            generation = target_generation_;
            p = pose_;    freshP = has_pose_;  has_pose_ = false;
        }

        // 超龄指令帧不发（发送线程被串口写阻塞/抢占时锁存帧会滞留 → 飞控按过期位姿
        // 执行）。判龄与"剩余 TTL"写在 tryWriteFrame 里：按生成时刻算，超龄则丢指令帧，
        // 但同一 tick 的 0x03 量测帧独立照发。

        // 本 tick 要发的帧拼进一个缓冲区、一次写：省一次 sl_.write，且让串口
        // 监视面板的「最近一帧 hex」能同时看到两帧（tryWriteFrame 每调一次就整体
        // 替换 last_tx_hex_，分两次写会让先发的那帧被覆盖掉）。FC 侧按 0xAA55
        // 同步头逐帧扫描，粘包无影响。
        // 两路各自独立判 fresh：某帧没新数据就不发，故同一 tick 可能只发其中一帧。
        uint8_t buf[GUIDANCE_V3_FRAME_LEN + POSE_FEEDBACK_FRAME_LEN];
        int n = 0;
        int target_len = 0;
        if (freshT) {
            // v2: seq/时间戳随该指令一起发出。发送线程**不重发**（只在有新提交时才发），
            // seq 每条新指令 +1。
            if (use_v3_.load(std::memory_order_relaxed)) {
                pack_target_frame_v3(buf + n, t); n += GUIDANCE_V3_FRAME_LEN;
            } else if (use_v2_.load(std::memory_order_relaxed)) {
                pack_target_frame_v2(buf + n, t); n += GUIDANCE_V2_FRAME_LEN;
            } else {
                pack_target_frame(buf + n, t);    n += GUIDANCE_FRAME_LEN;
            }
            target_len = n;
        }
        if (freshP) { pack_pose_frame(buf + n, p);   n += POSE_FEEDBACK_FRAME_LEN; }
        if (n > 0) {
            bool target_written = false;
            const bool ok = tryWriteFrame(buf, n, generated_ms, target_len, generation, target_written);
            if (ok) framesInWindow_ += (target_written ? 1 : 0) + (freshP ? 1 : 0);
            // 记录本次**指令帧**写的 seq 与结果（供日志按 seq 关联"是否真写成功"）。
            // 本 tick 没有指令帧（只发了 0x03）→ 不覆盖上次的指令写结果。
            if (freshT) last_write_pack_.store(((uint32_t)t.seq << 1) | (target_written ? 1u : 0u));
        }

        // 每秒结算实测下行帧率（帧/秒）。一阶平滑：1s 窗口的原始计数会随视觉
        // 帧率一起抖，取整显示会跳。
        const auto now = steady_clock::now();
        const double elapsed = duration<double>(now - hzWindowStart_).count();
        if (elapsed >= 1.0) {
            const double hz = framesInWindow_ / elapsed;
            const double prev = frame_hz_.load();
            frame_hz_.store(hz == 0.0 ? 0.0 : (prev > 0.0 ? prev * 0.6 + hz * 0.4 : hz));
            framesInWindow_ = 0.0;
            hzWindowStart_ = now;
        }

        // 抽空驱动缓冲（读是"立即返回"模式，抽到 0 字节为止；上限防病态设备）
        for (int i = 0; i < 16 && readIncoming() > 0; i++) {}
    }
}

int FixedRateTransmitter::readIncoming()
{
    char buf[128];
    int n;
    {
        lock_guard<mutex> lk(io_mtx_);
        n = sl_.receive(buf, (int)sizeof(buf));
        // 设备被拔/失效（receive 已把句柄关掉）→ 立刻把链路判死。否则在「两个下行
        // 开关都没开、不发帧」时没有任何写失败来暴露掉线，界面会一直显示「已连接」。
        // 判死后由 worker 的 applyLinkState 走掉线分支 → 2s 自动重连。
        if (n == 0 && sl_.last_error == "device_lost")
            serial_ok_ = false;
    }
    if (n <= 0) {
        if (!serial_ok_.load())
            setConnectedPort(nullptr);   // 清端口名缓存，界面随即显示断开
        return 0;
    }

    {
        lock_guard<mutex> lk(traffic_mtx_);
        rx_pending_.append(buf, (size_t)n);
        if (rx_pending_.size() > 8192)                  // bound the snapshot
            rx_pending_.erase(0, rx_pending_.size() - 8192);
    }
    return n;
}

void FixedRateTransmitter::setConnectedPort(const char* p)
{
    lock_guard<mutex> lk(port_mtx_);
    connected_port_ = (p && *p) ? std::string(p) : std::string();
}

void FixedRateTransmitter::start()
{
    if (thr_.joinable()) return;
    running_.store(true, memory_order_release);
    thr_ = thread(&FixedRateTransmitter::loop, this);
}

void FixedRateTransmitter::stop()
{
    running_.store(false, memory_order_release);
    if (thr_.joinable()) thr_.join();
    lock_guard<mutex> lk(mtx_);
    has_data_ = false;
    has_pose_ = false;
    frame_hz_.store(0.0);
}

bool FixedRateTransmitter::open(const char* port, int baud)
{
    bool ok;
    {
        lock_guard<mutex> lk(io_mtx_);
        ok = sl_.open(port, baud);
        serial_ok_ = ok;
        write_fail_count_ = 0;
    }
    setConnectedPort(ok ? port : nullptr);   // 锁序：io_mtx_ 先于 port_mtx_
    return ok;
}

bool FixedRateTransmitter::open_auto(int baud)
{
    bool ok;
    std::string port;
    {
        lock_guard<mutex> lk(io_mtx_);
        ok = open_serial_auto(sl_, baud);
        serial_ok_ = ok;
        write_fail_count_ = 0;
        if (ok) port = sl_.last_port;
    }
    setConnectedPort(port.empty() ? nullptr : port.c_str());
    return ok;
}

std::string FixedRateTransmitter::connectedPort() const
{
    if (!serial_ok_.load()) return std::string();
    lock_guard<mutex> lk(port_mtx_);
    return connected_port_;
}

std::string FixedRateTransmitter::lastError() const
{
    lock_guard<mutex> lk(io_mtx_);
    return sl_.last_error;
}

bool FixedRateTransmitter::isConnected() const
{
    return serial_ok_.load();
}

bool FixedRateTransmitter::tryWriteFrame(const uint8_t* data, int len,
                                        int64_t generated_ms, int target_len,
                                        uint64_t generation, bool& target_written)
{
    lock_guard<mutex> lk(io_mtx_);
    target_written = false;
    if (!running_.load(memory_order_acquire)) return false;
    bool stale_target = false;
    int write_budget_ms = 200;
    uint8_t wire[GUIDANCE_V3_FRAME_LEN + POSE_FEEDBACK_FRAME_LEN];
    if (len <= 0 || len > static_cast<int>(sizeof(wire))) return false;
    std::memcpy(wire, data, len);
    if (target_len > 0) {
        bool cancelled;
        {
            lock_guard<mutex> lk(mtx_);
            cancelled = generation != target_generation_;
        }
        const int64_t now_ms = duration_cast<milliseconds>(steady_clock::now().time_since_epoch()).count();
        const uint16_t ttl = remaining_command_ttl(generated_ms, now_ms);
        if (ttl == 0 || cancelled) {
            // 超龄：丢指令帧，但同 tick 的 0x03 仍发。周期性告警（每 128 条）便于发现
            // "发送线程被长期阻塞"这类病态。
            if (!cancelled && (++skipped_stale_ % 128u) == 1u)
                cerr << "[TX] 指令帧超龄未发（生成→发送已超 " << GUIDANCE_TTL_MS
                     << " ms），累计 " << skipped_stale_ << " 条" << endl;
            stale_target = true;
            len -= target_len;
            if (len <= 0) return false;
            std::memmove(wire, wire + target_len, len); // 0x03 独立，仍可发送
        } else if (wire[2] == GUIDANCE_V2_MSG_ID || wire[2] == GUIDANCE_V3_MSG_ID) {
            write_budget_ms = ttl;
            // 把**剩余 TTL**（按生成时刻算，已扣掉排队与 I/O 等待）写进帧并重算 CRC，
            // 使飞控的超时窗口与"生成后多久"对齐，而非"接收后多久"。
            const int ttl_offset = wire[2] == GUIDANCE_V3_MSG_ID ? 18 : 10;
            write_le<uint16_t>(wire + ttl_offset, ttl);
            write_le<uint16_t>(wire + target_len - 2, crc16_ccitt(wire + 2, target_len - 4));
        }
    }
    data = wire;
    if (!sl_.isOpen() || len <= 0) {
        serial_ok_ = false;
        return false;
    }
    if (sl_.write(data, len, write_budget_ms)) {
        target_written = target_len > 0 && !stale_target;
        write_fail_count_ = 0;
        serial_ok_ = true;
        {
            lock_guard<mutex> lk(traffic_mtx_);
            last_tx_hex_.clear();
            static const char* kHex = "0123456789ABCDEF";
            for (int i = 0; i < len; i++) {
                last_tx_hex_.push_back(kHex[(data[i] >> 4) & 0xF]);
                last_tx_hex_.push_back(kHex[data[i] & 0xF]);
                last_tx_hex_.push_back(' ');
            }
            if (!last_tx_hex_.empty()) last_tx_hex_.pop_back();   // trailing space
        }
        return true;
    }
    write_fail_count_++;
    if (running_.load(memory_order_acquire) &&
        write_fail_count_ >= kMaxWriteFails && !sl_.last_port.empty()) {
        cerr << "[SERIAL] Write failed " << write_fail_count_
             << " times, reconnecting..." << endl;
        sl_.close();
        if (sl_.open(sl_.last_port.c_str(), sl_.last_baud)) {
            write_fail_count_ = 0;
            serial_ok_ = true;
            setConnectedPort(sl_.last_port.c_str());
            cout << "[SERIAL] Reconnected." << endl;
        } else {
            serial_ok_ = false;
            setConnectedPort(nullptr);
            cerr << "[SERIAL] Reconnect failed." << endl;
        }
    }
    return false;
}

bool FixedRateTransmitter::takeTraffic(std::string& txHex, std::string& rxText)
{
    lock_guard<mutex> lk(traffic_mtx_);
    txHex = std::move(last_tx_hex_);
    rxText = std::move(rx_pending_);
    last_tx_hex_.clear();
    rx_pending_.clear();
    return !txHex.empty() || !rxText.empty();
}

FixedRateTransmitter::~FixedRateTransmitter()
{
    stop();
}
