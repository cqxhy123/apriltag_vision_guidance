#include "calibration.h"
#include "test_framework.h"

#include <cstdio>
#include <fstream>
#include <string>

namespace {

std::string tmpCalPath(const char* name)
{
    return std::string("_agv_test_") + name + ".yml";
}

} // namespace

TEST(calibration_metadata_roundtrip)
{
    const std::string p = tmpCalPath("cal_meta");

    cv::Mat K = (cv::Mat_<double>(3, 3) << 600.0, 0.0, 320.0,
                                          0.0, 610.0, 240.0,
                                          0.0, 0.0, 1.0);
    cv::Mat D = (cv::Mat_<double>(1, 5) << 0.1, -0.05, 0.0, 0.0, 0.01);
    CHECK(save_calibration(p, K, D, 0.33, 9, 6, 0.029f, 15, 640, 480));

    cv::Mat K2, D2;
    int w = 0, h = 0;
    CHECK(load_calibration(p, K2, D2, &w, &h));
    CHECK(w == 640 && h == 480);
    CHECK(K2.type() == CV_64F && K2.rows == 3 && K2.cols == 3);
    CHECK_NEAR(K2.at<double>(0, 0), 600.0, 1e-9);
    CHECK_NEAR(K2.at<double>(1, 1), 610.0, 1e-9);
    CHECK_NEAR(K2.at<double>(0, 2), 320.0, 1e-9);
    CHECK_NEAR(D2.at<double>(0, 0), 0.1, 1e-9);
    std::remove(p.c_str());
}

TEST(calibration_legacy_file_no_resolution)
{
    // 旧格式文件无 image_width/height → out 参数保持 0，仍能读入内参。
    const std::string p = tmpCalPath("cal_legacy");
    {
        cv::Mat K = (cv::Mat_<double>(3, 3) << 500.0, 0.0, 300.0,
                                              0.0, 500.0, 200.0,
                                              0.0, 0.0, 1.0);
        cv::Mat D = cv::Mat::zeros(1, 5, CV_64F);
        CHECK(save_calibration(p, K, D, 0.5, 9, 6, 0.029f, 10));   // 不传分辨率
    }
    cv::Mat K, D;
    int w = -1, h = -1;
    CHECK(load_calibration(p, K, D, &w, &h));
    CHECK(w == 0 && h == 0);
    CHECK_NEAR(K.at<double>(0, 0), 500.0, 1e-9);
    std::remove(p.c_str());
}

TEST(calibration_failed_save_preserves_previous_file)
{
    const std::string p = tmpCalPath("cal_preserve");
    cv::Mat K = (cv::Mat_<double>(3, 3) << 600.0, 0.0, 320.0,
                                          0.0, 610.0, 240.0,
                                          0.0, 0.0, 1.0);
    cv::Mat D = cv::Mat::zeros(1, 5, CV_64F);
    CHECK(save_calibration(p, K, D, 0.3, 9, 6, 0.029f, 10));
    cv::Mat invalidK = cv::Mat::zeros(2, 2, CV_64F);
    CHECK(!save_calibration(p, invalidK, D, 0.3, 9, 6, 0.029f, 10));
    cv::Mat loadedK, loadedD;
    CHECK(load_calibration(p, loadedK, loadedD));
    CHECK_NEAR(loadedK.at<double>(0, 0), 600.0, 1e-9);
    std::remove(p.c_str());
}

TEST(calibration_corrupt_file_is_rejected)
{
    const std::string p = tmpCalPath("cal_corrupt");
    { std::ofstream out(p); out << "not a calibration file\n"; }
    cv::Mat K, D;
    int w = -1, h = -1;
    CHECK(!load_calibration(p, K, D, &w, &h));
    CHECK(K.empty() && D.empty());
    CHECK(w == 0 && h == 0);
    std::remove(p.c_str());
}

TEST(scale_camera_matrix_rescales_principal_and_focal)
{
    cv::Mat K = (cv::Mat_<double>(3, 3) << 600.0, 0.0, 320.0,
                                          0.0, 610.0, 240.0,
                                          0.0, 0.0, 1.0);
    cv::Mat S = scale_camera_matrix(K, 2.0, 1.5);
    CHECK_NEAR(S.at<double>(0, 0), 1200.0, 1e-9);   // fx * 2
    CHECK_NEAR(S.at<double>(0, 2), 640.0, 1e-9);    // cx * 2
    CHECK_NEAR(S.at<double>(1, 1), 915.0, 1e-9);    // fy * 1.5
    CHECK_NEAR(S.at<double>(1, 2), 360.0, 1e-9);    // cy * 1.5
    CHECK_NEAR(S.at<double>(2, 2), 1.0, 1e-9);      // 未缩放部分不动
    CHECK(K.at<double>(0, 0) == 600.0);             // 不修改入参
}

TEST(scale_camera_matrix_handles_int_input)
{
    // 入参非 CV_64F（例如来自 findChessboardCorners 的 CV_32F）也应产出 CV_64F。
    cv::Mat K32 = (cv::Mat_<float>(3, 3) << 500.0f, 0.f, 300.f,
                                           0.f, 500.f, 200.f,
                                           0.f, 0.f, 1.f);
    cv::Mat S = scale_camera_matrix(K32, 1.0, 1.0);
    CHECK(S.type() == CV_64F);
    CHECK_NEAR(S.at<double>(0, 2), 300.0, 1e-6);
}
