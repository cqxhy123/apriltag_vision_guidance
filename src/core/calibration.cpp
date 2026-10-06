#include "calibration.h"
#include <atomic>
#include <filesystem>
#ifdef _WIN32
#include <windows.h>
#endif

using namespace cv;
using namespace std;

bool load_calibration(const string& path, Mat& K, Mat& D,
    int* out_w, int* out_h)
{
    K.release(); D.release();
    if (out_w) *out_w = 0;
    if (out_h) *out_h = 0;
    try {
        FileStorage fs(path, FileStorage::READ);
        if (!fs.isOpened()) return false;
        Mat rawK, rawD;
        fs["camera_matrix"] >> rawK;
        fs["dist_coeffs"] >> rawD;
        if (rawK.rows != 3 || rawK.cols != 3 || rawK.channels() != 1
            || rawD.empty() || rawD.channels() != 1) return false;
        rawK.convertTo(K, CV_64F);
        rawD.convertTo(D, CV_64F);
        if (!checkRange(K) || !checkRange(D)
            || K.at<double>(0, 0) <= 0.0 || K.at<double>(1, 1) <= 0.0) {
            K.release(); D.release();
            return false;
        }
        if (out_w) fs["image_width"] >> *out_w;
        if (out_h) fs["image_height"] >> *out_h;
        return true;
    } catch (const cv::Exception&) {
        K.release(); D.release();
        return false;
    }
}

bool save_calibration(const string& path, const Mat& K, const Mat& D,
    double rms, int bw, int bh, float sq, int n,
    int img_w, int img_h)
{
    static std::atomic<unsigned long> serial{0};
#ifdef _WIN32
    const string temp = path + ".tmp." + to_string(GetCurrentProcessId())
        + "." + to_string(serial.fetch_add(1)) + ".yml";
#else
    const string temp = path + ".tmp." + to_string(serial.fetch_add(1)) + ".yml";
#endif
    try {
        FileStorage fs(temp, FileStorage::WRITE | FileStorage::FORMAT_YAML);
        if (!fs.isOpened()) return false;
        fs << "camera_matrix" << K << "dist_coeffs" << D
           << "reprojection_error" << rms << "board_cols" << bw
           << "board_rows" << bh << "square_size" << sq << "image_count" << n;
        if (img_w > 0 && img_h > 0)
            fs << "image_width" << img_w << "image_height" << img_h;
        fs.release();
        Mat savedK, savedD;
        if (!load_calibration(temp, savedK, savedD)) {
            std::error_code ec;
            std::filesystem::remove(temp, ec);
            return false;
        }
#ifdef _WIN32
        const bool replaced = MoveFileExA(temp.c_str(), path.c_str(),
            MOVEFILE_REPLACE_EXISTING | MOVEFILE_WRITE_THROUGH) != 0;
#else
        std::error_code ec;
        std::filesystem::rename(temp, path, ec);
        const bool replaced = !ec;
#endif
        if (!replaced) {
            std::error_code ec;
            std::filesystem::remove(temp, ec);
        }
        return replaced;
    } catch (const cv::Exception&) {
        std::error_code ec;
        std::filesystem::remove(temp, ec);
        return false;
    }
}

Mat scale_camera_matrix(const Mat& K, double sx, double sy)
{
    Mat out = K.clone();
    if (out.type() != CV_64F) out.convertTo(out, CV_64F);
    if (out.rows < 3 || out.cols < 3) return out;
    out.at<double>(0, 0) *= sx;   // fx
    out.at<double>(0, 2) *= sx;   // cx
    out.at<double>(1, 1) *= sy;   // fy
    out.at<double>(1, 2) *= sy;   // cy
    return out;
}
