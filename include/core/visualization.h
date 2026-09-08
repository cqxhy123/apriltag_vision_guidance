#pragma once

#include "types.h"
#include <opencv2/opencv.hpp>

void draw_axes(cv::Mat& frame, const cv::Vec3d& rvec, const cv::Vec3d& tvec,
    const cv::Mat& K, const cv::Mat& dist, double axis_len, int thickness);

void draw_platform_center(cv::Mat& frame, const FusedPose& fused,
    const cv::Mat& K, const cv::Mat& dist, double axis_len);
