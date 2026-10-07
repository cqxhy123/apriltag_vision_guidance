#include "capture_thread.h"

#include <chrono>

namespace {
double elapsedMs(std::chrono::steady_clock::time_point from)
{
    return std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - from).count();
}
}

CaptureThread::CaptureThread(int idx, int req_w, int req_h) {
    camera_index_ = idx;
    const auto openStart = std::chrono::steady_clock::now();
    opened_ = cap.open(idx);
    open_ms_ = elapsedMs(openStart);
    if (!opened_) return;
    const auto resolutionStart = std::chrono::steady_clock::now();
    if (req_w > 0 && req_h > 0) {
        // MSMF 的 set(W/H) 会重新协商媒体格式。设备本来就是目标分辨率时
        // 不要再 set 一遍，否则图传采集卡可能卡在初始化/首帧阶段。
        const int currentW = (int)cap.get(cv::CAP_PROP_FRAME_WIDTH);
        const int currentH = (int)cap.get(cv::CAP_PROP_FRAME_HEIGHT);
        if (currentW != req_w || currentH != req_h) {
            cap.set(cv::CAP_PROP_FRAME_WIDTH, req_w);
            cap.set(cv::CAP_PROP_FRAME_HEIGHT, req_h);
        }
    }
    cacheProps();   // 读回实际生效分辨率（相机可能不认目标值）
    resolution_ms_ = elapsedMs(resolutionStart);
    start();
}

CaptureThread::~CaptureThread() {
    // 先停线程再 release：采集线程可能正阻塞在 cap.read()，并发 release/read
    // 是未定义行为（Windows MSMF 上停止检测偶发崩溃）。
    running = false;
    if (thr.joinable()) thr.join();
    cap.release();
}

void CaptureThread::cacheProps() {
    width_  = (int)cap.get(cv::CAP_PROP_FRAME_WIDTH);
    height_ = (int)cap.get(cv::CAP_PROP_FRAME_HEIGHT);
    backend_ = cap.getBackendName();   // 实际协商到的后端（线程启动前读，避免跨线程）
}

void CaptureThread::start() {
    const auto controlsStart = std::chrono::steady_clock::now();
    if (backend_ == "DSHOW") {
        cap.set(cv::CAP_PROP_BUFFERSIZE, 1);
        cap.set(cv::CAP_PROP_AUTO_EXPOSURE, 0.25);  // DirectShow 约定 0.25=手动
        cap.set(cv::CAP_PROP_AUTO_WB, 0);
    }
    controls_ms_ = elapsedMs(controlsStart);
    first_frame_start_ = std::chrono::steady_clock::now();
    thr = std::thread([this] {
        auto t0 = std::chrono::steady_clock::now();
        int cnt = 0;
        while (running) {
            cv::Mat f;
            if (!cap.read(f)) {
                if (!running) break;
                std::this_thread::sleep_for(std::chrono::milliseconds(5));
                continue;
            }
            double pending = -1.0;
            first_frame_ms_.compare_exchange_strong(pending, elapsedMs(first_frame_start_));
            const int64_t cap_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                std::chrono::steady_clock::now().time_since_epoch()).count();
            {
                std::lock_guard<std::mutex> lk(mtx);
                std::swap(frame, f);
                ts_ms_ = cap_ms;
                pub_id++;
            }
            cv.notify_one();

            // 每秒统计一次实际出帧率（相机/图传自己给到的速率，与检测是否跟得上无关）
            cnt++;
            const auto now = std::chrono::steady_clock::now();
            const double elapsed = std::chrono::duration<double>(now - t0).count();
            if (elapsed >= 1.0) {
                fps_measured_.store(cnt / elapsed);
                cnt = 0;
                t0 = now;
            }
        }
    });
}

bool CaptureThread::read(cv::Mat& out, int& sub_id, int64_t& ts_ms, int timeout_ms) {
    std::unique_lock<std::mutex> lk(mtx);
    if (!cv.wait_for(lk, std::chrono::milliseconds(timeout_ms),
                     [&] { return pub_id > sub_id; }))
        return false;
    std::swap(out, frame);
    sub_id = pub_id;
    ts_ms  = ts_ms_;
    return true;
}
