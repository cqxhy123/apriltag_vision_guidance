#pragma once

#include <opencv2/opencv.hpp>
#include <thread>
#include <mutex>
#include <condition_variable>
#include <atomic>
#include <string>
#include <chrono>

struct CaptureThread {
    cv::VideoCapture cap;
    cv::Mat frame;
    int  pub_id = 0;
    int64_t ts_ms_ = 0;   // 当前 frame 的采集时刻（steady_clock 毫秒），随帧一起 pub
    std::atomic<bool> running{true};
    std::mutex mtx;
    std::condition_variable cv;
    std::thread thr;

    // req_w/req_h>0 时在打开后、读属性前尝试设置目标分辨率（内参贴该分辨率）。
    // 相机若不支持，cacheProps 读回实际值，调用方可按实际缩放 K。
    explicit CaptureThread(int idx, int req_w = 0, int req_h = 0);
    ~CaptureThread();

    void start();

    // 阻塞至多 timeout_ms 等一帧新的（pub_id 前进）；取不到返回 false。
    // 超时须大于相机周期，否则轮询早到的这一轮会空转跳过。
    // ts_ms 输出该帧的**采集时刻**（steady_clock 毫秒；比"检测结束时刻"更接近曝光，
    // 用于按真实帧间隔算速度/PID dt）。
    bool read(cv::Mat& out, int& sub_id, int64_t& ts_ms, int timeout_ms = 1000);

    // 属性在构造函数内(采集线程启动前)探测并缓存；线程运行后 cap 只归采集线程，
    // 调用方读缓存避免跨线程访问 cv::VideoCapture。
    bool is_opened() const { return opened_; }
    int  get_width()  const { return width_; }
    int  get_height() const { return height_; }

    // 采集线程实测的相机/图传实际出帧率（每秒统计一次；尚未满 1s 时为 0）。
    // 与检测帧率对照可分辨「相机就慢」与「处理不过来」。
    double measured_fps() const { return fps_measured_.load(); }
    // 真正协商成功的后端名（MSMF / DSHOW / …）。图传这类 UVC 设备对后端敏感，
    // 出问题时要先知道走的是哪条路。
    std::string backend() const { return backend_; }
    int camera_index() const { return camera_index_; }
    double open_ms() const { return open_ms_; }
    double resolution_ms() const { return resolution_ms_; }
    double controls_ms() const { return controls_ms_; }
    double first_frame_ms() const { return first_frame_ms_.load(); }

private:
    void cacheProps();
    bool opened_ = false;
    int  width_ = 0, height_ = 0;
    std::atomic<double> fps_measured_{0.0};
    std::string backend_;
    int camera_index_ = -1;
    double open_ms_ = 0.0;
    double resolution_ms_ = 0.0;
    double controls_ms_ = 0.0;
    std::chrono::steady_clock::time_point first_frame_start_;
    std::atomic<double> first_frame_ms_{-1.0};
};
