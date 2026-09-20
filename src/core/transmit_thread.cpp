#include "transmit_thread.h"
#include <iostream>
#include <chrono>

#ifdef _MSC_VER
#pragma warning(disable : 4996)
#endif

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

        readIncoming();   // always drain the RX side (IMU / replies)
    }
}

void FixedRateTransmitter::readIncoming()
{
    char buf[128];
    int n;
    {
        lock_guard<mutex> lk(io_mtx_);
        n = sl_.receive(buf, (int)sizeof(buf));
    }
    if (n <= 0) return;

    {
        lock_guard<mutex> lk(traffic_mtx_);
        rx_pending_.append(buf, (size_t)n);
        if (rx_pending_.size() > 8192)                  // bound the snapshot
            rx_pending_.erase(0, rx_pending_.size() - 8192);
    }

    for (int i = 0; i < n; i++) {
        char c = buf[i];
        if (c == '\n' || c == '\r') {
            if (imu_pos_ > 0) {
                imu_line_[imu_pos_] = '\0';
                imu_pos_ = 0;
                if (imu_line_[0] == 'I' && imu_line_[1] == ':') {
                    sscanf(imu_line_ + 2, "%f,%f,%f,%f,%f,%f",
                           &last_imu.ax, &last_imu.ay, &last_imu.az,
                           &last_imu.gx, &last_imu.gy, &last_imu.gz);
                }
            }
        } else if (imu_pos_ < (int)sizeof(imu_line_) - 1) {
            imu_line_[imu_pos_++] = c;
        }
    }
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
    lock_guard<mutex> lk(io_mtx_);
    bool ok = sl_.open(port, baud);
    serial_ok_ = ok;
    write_fail_count_ = 0;
    return ok;
}

bool FixedRateTransmitter::open_auto(int baud)
{
    lock_guard<mutex> lk(io_mtx_);
    bool ok = open_serial_auto(sl_, baud);
    serial_ok_ = ok;
    write_fail_count_ = 0;
    return ok;
}

std::string FixedRateTransmitter::connectedPort() const
{
    lock_guard<mutex> lk(io_mtx_);
    if (serial_ok_ && sl_.isOpen()) return sl_.last_port;
    return std::string();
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
            cout << "[SERIAL] Reconnected." << endl;
        } else {
            serial_ok_ = false;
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
