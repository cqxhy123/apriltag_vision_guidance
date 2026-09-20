#include "transmit_thread.h"
#include <iostream>
#include <chrono>

using namespace std;
using namespace std::chrono;

void FixedRateTransmitter::sendTarget(const AttitudeTarget& target)
{
    lock_guard<mutex> lk(mtx_);
    latest_ = target;
    has_data_ = true;
}

void FixedRateTransmitter::sendPose(const PoseFeedback& pose)
{
    lock_guard<mutex> lk(mtx_);
    pose_ = pose;
    has_pose_ = true;
}

void FixedRateTransmitter::loop()
{
    hzWindowStart_ = steady_clock::now();
    framesInWindow_ = 0.0;

    while (running_.load(memory_order_acquire)) {
        this_thread::sleep_for(milliseconds(tx_ms_));

        AttitudeTarget t;  bool freshT;
        PoseFeedback   p;  bool freshP;
        {
            lock_guard<mutex> lk(mtx_);
            t = latest_;  freshT = has_data_;  has_data_ = false;
            p = pose_;    freshP = has_pose_;  has_pose_ = false;
        }

        // 本 tick 要发的帧拼进一个缓冲区、一次写：省一次 sl_.write，且让串口
        // 监视面板的「最近一帧 hex」能同时看到两帧（tryWriteFrame 每调一次就整体
        // 替换 last_tx_hex_，分两次写会让先发的那帧被覆盖掉）。FC 侧按 0xAA55
        // 同步头逐帧扫描，粘包无影响。
        // 两路各自独立判 fresh：某帧没新数据就不发，故同一 tick 可能只发其中一帧。
        const int nFrames = (freshT ? 1 : 0) + (freshP ? 1 : 0);
        uint8_t buf[GUIDANCE_FRAME_LEN + POSE_FEEDBACK_FRAME_LEN];
        int n = 0;
        if (freshT) { pack_target_frame(buf + n, t); n += GUIDANCE_FRAME_LEN; }
        if (freshP) { pack_pose_frame(buf + n, p);   n += POSE_FEEDBACK_FRAME_LEN; }
        if (n > 0 && tryWriteFrame(buf, n))
            framesInWindow_ += nFrames;   // 真写上线才计数

        // 每秒结算实测下行帧率（帧/秒）。一阶平滑：1s 窗口的原始计数会随视觉
        // 帧率一起抖，取整显示会跳。
        const auto now = steady_clock::now();
        const double elapsed = duration<double>(now - hzWindowStart_).count();
        if (elapsed >= 1.0) {
            const double hz = framesInWindow_ / elapsed;
            const double prev = frame_hz_.load();
            frame_hz_.store(prev > 0.0 ? prev * 0.6 + hz * 0.4 : hz);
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
    thr_ = thread(&FixedRateTransmitter::loop, this);
}

void FixedRateTransmitter::stop()
{
    running_.store(false, memory_order_release);
    if (thr_.joinable()) thr_.join();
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

bool FixedRateTransmitter::tryWriteFrame(const uint8_t* data, int len)
{
    lock_guard<mutex> lk(io_mtx_);
    if (!sl_.isOpen() || len <= 0) {
        serial_ok_ = false;
        return false;
    }
    if (sl_.write(data, len)) {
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
    if (write_fail_count_ >= kMaxWriteFails && !sl_.last_port.empty()) {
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
    txHex  = last_tx_hex_;
    rxText = rx_pending_;
    rx_pending_.clear();
    return !txHex.empty() || !rxText.empty();
}

FixedRateTransmitter::~FixedRateTransmitter()
{
    stop();
}
