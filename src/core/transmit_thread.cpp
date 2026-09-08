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

void FixedRateTransmitter::loop()
{
    while (running_.load(memory_order_acquire)) {
        this_thread::sleep_for(milliseconds(tx_ms_));

        AttitudeTarget t;
        bool fresh;
        {
            lock_guard<mutex> lk(mtx_);
            t = latest_;
            fresh = has_data_;
            has_data_ = false;  // consume — send each update at most once
        }
        if (fresh) {
            uint8_t buf[GUIDANCE_FRAME_LEN];
            pack_target_frame(buf, t);
            tryWriteFrame(buf, GUIDANCE_FRAME_LEN);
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
