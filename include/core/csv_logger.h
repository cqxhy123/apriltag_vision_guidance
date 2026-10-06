#pragma once

#include "types.h"
#include <fstream>
#include <thread>
#include <mutex>
#include <condition_variable>
#include <deque>
#include <atomic>
#include <chrono>
#include <string>

// 异步按行写盘。行内容由调用方格式化（format_frame_row / format_tag_row），
// 本类只负责在独立线程里把行写进文件、限队、定期 flush —— 检测线程永不阻塞在磁盘上。
class CsvLogger {
    std::ofstream fs_;
    std::thread writer_thr_;
    std::mutex mtx_;
    std::condition_variable cv_;
    std::deque<std::string> pending_;
    std::atomic<bool> running_{false};
    std::atomic<bool> failed_{false};

    // 磁盘慢（满盘/USB/杀软扫描）时队列会无界增长直到 OOM。限队并丢最旧的，
    // 保证检测照跑。至少每秒 flush 一次，崩溃最多丢 ~1s。
    static constexpr size_t kMaxPending      = 8192;   // ~2 MB at ~50 列/行
    static constexpr size_t kDropWarnEvery   = 1024;
    static constexpr int    kFlushIntervalMs = 1000;

    int64_t dropped_ = 0;

    void writer_loop();
    void write_one(const std::string& line) { fs_ << line << '\n'; }

public:
    bool open(const std::string& path, const std::string& header);
    void close();
    void write(std::string line);
    bool failed() const { return failed_.load(std::memory_order_acquire); }
    ~CsvLogger();
};

// 行格式化（与文件解耦，可单测）。产生不含换行的单行 CSV。
// 缺失值写空字段（不是 0）—— 区分「无数据」与「数值为 0」。
std::string format_frame_row(const FrameLog& f);
std::string format_tag_row(const TagLog& t);

// 两张表的表头（列序必须与对应 format_* 一致）。
const char* frame_csv_header();
const char* tag_csv_header();
