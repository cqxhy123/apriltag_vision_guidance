#pragma once

#include <opencv2/opencv.hpp>
#include <string>

// 读标定文件。camera_matrix / dist_coeffs 为必填；若文件记录了标定时的
// 采样分辨率 image_width / image_height（新版），通过 out_w/out_h 返回
// （可为 nullptr，旧文件无该字段时保持 0）。
bool load_calibration(const std::string& path, cv::Mat& K, cv::Mat& D,
    int* out_w = nullptr, int* out_h = nullptr);

// 写标定文件。img_w/img_h 记录标定采样分辨率（内参绑定它，缺省 0 不写）。
bool save_calibration(const std::string& path, const cv::Mat& K, const cv::Mat& D,
    double rms, int bw, int bh, float sq, int n,
    int img_w = 0, int img_h = 0);

// 把针孔内参 K 从标定分辨率缩放到另一分辨率：fx/cx 乘 sx，fy/cy 乘 sy。
// 图像整幅缩放（非裁切）在针孔模型下严格等价于该缩放，用于检测实际分辨率
// 与标定分辨率不一致时保持 K 有效。D 无需缩放（畸变已归一化）。
cv::Mat scale_camera_matrix(const cv::Mat& K, double sx, double sy);
