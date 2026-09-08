#pragma once

#include <opencv2/opencv.hpp>
#include <vector>

cv::Vec4d mat_to_quat(const cv::Mat& R);
cv::Mat   quat_to_mat(const cv::Vec4d& q);
cv::Vec4d quat_slerp(const cv::Vec4d& q1, const cv::Vec4d& q2, double t);
cv::Vec4d quat_weighted_average(const std::vector<cv::Vec4d>& quats, const std::vector<double>& weights);

cv::Mat build_4x4_transform(const cv::Mat& R, const cv::Mat& t);
void    decompose_4x4(const cv::Mat& T, cv::Mat& R, cv::Mat& t);
cv::Mat inv_4x4(const cv::Mat& T);

cv::Mat   euler_to_rot(double roll_deg, double pitch_deg, double yaw_deg);
cv::Vec3d rotationMatrixToEulerAngles(const cv::Mat& R);
