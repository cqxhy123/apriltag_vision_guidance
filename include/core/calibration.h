#pragma once

#include <opencv2/opencv.hpp>
#include <string>

bool load_calibration(const std::string& path, cv::Mat& K, cv::Mat& D);
bool save_calibration(const std::string& path, const cv::Mat& K, const cv::Mat& D,
    double rms, int bw, int bh, float sq, int n);
