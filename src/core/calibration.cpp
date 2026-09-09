#include "calibration.h"

using namespace cv;
using namespace std;

bool load_calibration(const string& path, Mat& K, Mat& D,
    int* out_w, int* out_h)
{
    FileStorage fs(path, FileStorage::READ);
    if (!fs.isOpened()) return false;
    fs["camera_matrix"] >> K;
    fs["dist_coeffs"] >> D;
    if (out_w) { int v = 0; fs["image_width"] >> v; *out_w = v; }
    if (out_h) { int v = 0; fs["image_height"] >> v; *out_h = v; }
    return !K.empty();
}

bool save_calibration(const string& path, const Mat& K, const Mat& D,
    double rms, int bw, int bh, float sq, int n,
    int img_w, int img_h)
{
    FileStorage fs(path, FileStorage::WRITE);
    if (!fs.isOpened()) return false;
    fs << "camera_matrix" << K << "dist_coeffs" << D
       << "reprojection_error" << rms << "board_cols" << bw
       << "board_rows" << bh << "square_size" << sq << "image_count" << n;
    if (img_w > 0 && img_h > 0)
        fs << "image_width" << img_w << "image_height" << img_h;
    return true;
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
