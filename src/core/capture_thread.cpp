#include "capture_thread.h"

CaptureThread::CaptureThread(int idx, int req_w, int req_h) {
    opened_ = cap.open(idx);
    if (opened_ && req_w > 0 && req_h > 0) {
        cap.set(cv::CAP_PROP_FRAME_WIDTH, req_w);
        cap.set(cv::CAP_PROP_FRAME_HEIGHT, req_h);
    }
    cacheProps();   // 读回实际生效分辨率（相机可能不认目标值）
    start();
}
CaptureThread::CaptureThread(const std::string& path) {
    isVideo_ = true;
    opened_ = cap.open(path);
    cacheProps();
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
    fps_    = cap.get(cv::CAP_PROP_FPS);
}

void CaptureThread::start() {
    cap.set(cv::CAP_PROP_BUFFERSIZE, 1);
    cap.set(cv::CAP_PROP_AUTO_EXPOSURE, 0.25);
    cap.set(cv::CAP_PROP_AUTO_WB, 0);
    thr = std::thread([this] {
        while (running) {
            cv::Mat f;
            if (!cap.read(f)) {
                if (!running) break;
                if (isVideo_) {
                    cap.set(cv::CAP_PROP_POS_FRAMES, 0);   // 视频回放：到末尾回绕
                    if (!cap.read(f)) {
                        std::this_thread::sleep_for(std::chrono::milliseconds(5));
                        continue;
                    }
                } else {
                    std::this_thread::sleep_for(std::chrono::milliseconds(5));
                    continue;
                }
            }
            {
                std::lock_guard<std::mutex> lk(mtx);
                std::swap(frame, f);
                pub_id++;
            }
            cv.notify_one();
        }
    });
}

bool CaptureThread::read(cv::Mat& out, int& sub_id, int timeout_ms) {
    std::unique_lock<std::mutex> lk(mtx);
    if (!cv.wait_for(lk, std::chrono::milliseconds(timeout_ms),
                     [&] { return pub_id > sub_id; }))
        return false;
    std::swap(out, frame);
    sub_id = pub_id;
    return true;
}

void CaptureThread::rewind(int& sub_id) {
    std::lock_guard<std::mutex> lk(mtx);
    cap.set(cv::CAP_PROP_POS_FRAMES, 0);
    pub_id = 0;
    sub_id = 0;
}
