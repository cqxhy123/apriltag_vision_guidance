#include "transmit_thread.h"
#include <iostream>
#include <chrono>
#include <utility>
#include "command_freshness.h"

using namespace std;
using namespace std::chrono;

void FixedRateTransmitter::sendPacket(const VisionPacket& packet)
{
    lock_guard<mutex> lk(mtx_);
    latest_ = packet;
    if (packet.status & VS_REFERENCE_RESET) {
        ++reference_epoch_;
        reference_reset_pending_ = true;
    }
    has_data_ = true;
    t_latched_ms_ = duration_cast<milliseconds>(steady_clock::now().time_since_epoch()).count();
}

void FixedRateTransmitter::discardPacket()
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

        VisionPacket packet;
        bool fresh;
        int64_t generated_ms;
        uint64_t generation;
        uint64_t reference_epoch;
        {
            lock_guard<mutex> lk(mtx_);
            packet = latest_; fresh = has_data_; has_data_ = false;
            generated_ms = t_latched_ms_;
            generation = target_generation_;
            reference_epoch = reference_epoch_;
            if (reference_reset_pending_ && !(packet.status & VS_STATUS_ONLY))
                packet.status |= VS_REFERENCE_RESET;
        }
        if (fresh) {
            const bool ok = tryWritePacket(packet, generated_ms, generation);
            if (ok) {
                ++framesInWindow_;
                if ((packet.status & VS_REFERENCE_RESET) && !(packet.status & VS_STATUS_ONLY)) {
                    lock_guard<mutex> lk(mtx_);
                    if (reference_epoch_ == reference_epoch) reference_reset_pending_ = false;
                }
            }
            last_write_pack_.store((uint32_t(packet.seq) << 1) | (ok ? 1u : 0u));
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
    reference_reset_pending_ = false;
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

bool FixedRateTransmitter::tryWritePacket(VisionPacket packet, int64_t generated_ms,
                                         uint64_t generation)
{
    lock_guard<mutex> lk(io_mtx_);
    if (!running_.load(memory_order_acquire)) return false;
    {
        lock_guard<mutex> dataLock(mtx_);
        if (generation != target_generation_) return false;
    }
    const int64_t now_ms = duration_cast<milliseconds>(steady_clock::now().time_since_epoch()).count();
    const uint16_t ttl = remaining_command_ttl(generated_ms, now_ms);
    if (ttl == 0) { ++skipped_stale_; return false; }
    packet.ttl_ms = ttl;
    packet.age_ms = (packet.receive_time_ms == 0 || packet.receive_time_ms > uint64_t(now_ms)) ? UINT32_MAX
        : uint32_t(std::min<uint64_t>(UINT32_MAX, uint64_t(now_ms)-packet.receive_time_ms));
    uint8_t wire[VISION_FRAME_LEN];
    pack_vision_frame(wire, packet);
    const auto* data = wire;
    const int len = VISION_FRAME_LEN;
    if (!sl_.isOpen()) { serial_ok_ = false; return false; }
    const int write_budget_ms = ttl;
    if (sl_.write(data, len, write_budget_ms)) {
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
