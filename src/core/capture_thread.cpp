#include "capture_thread.h"

#include <chrono>

CaptureThread::CaptureThread(int idx, int req_w, int req_h) {
    opened_ = cap.open(idx);
    if (opened_ && req_w > 0 && req_h > 0) {
        cap.set(cv::CAP_PROP_FRAME_WIDTH, req_w);
        cap.set(cv::CAP_PROP_FRAME_HEIGHT, req_h);
    }
    cacheProps();   // 读回实际生效分辨率（相机可能不认目标值）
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
    cap.set(cv::CAP_PROP_BUFFERSIZE, 1);        // 尽量只留最新帧，防止旧帧排队
    cap.set(cv::CAP_PROP_AUTO_EXPOSURE, 0.25);  // 手动曝光（DirectShow 约定 0.25=手动）
    cap.set(cv::CAP_PROP_AUTO_WB, 0);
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
