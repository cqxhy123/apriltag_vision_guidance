#pragma once

#include <opencv2/opencv.hpp>
#include <thread>
#include <mutex>
#include <condition_variable>
#include <atomic>
#include <string>

struct CaptureThread {
    cv::VideoCapture cap;
    cv::Mat frame;
    int  pub_id = 0;
    std::atomic<bool> running{true};
    std::mutex mtx;
    std::condition_variable cv;
    std::thread thr;

    explicit CaptureThread(int idx);
    explicit CaptureThread(const std::string& path);
    ~CaptureThread();

    void start();
    bool read(cv::Mat& out, int& sub_id, int timeout_ms = 1000);
    void rewind(int& sub_id);

    // 属性在构造函数内(采集线程启动前)探测并缓存；线程运行后 cap 只归采集线程，
    // 调用方读缓存避免跨线程访问 cv::VideoCapture。
    bool   is_opened() const { return opened_; }
    int    get_width()  const { return width_; }
    int    get_height() const { return height_; }
    double get_fps()    const { return fps_; }

private:
    void cacheProps();
    bool opened_ = false;
    int  width_ = 0, height_ = 0;
    double fps_ = 0.0;
    bool isVideo_ = false;   // 视频文件回放（读失败可回绕）；摄像头仅重试
};
