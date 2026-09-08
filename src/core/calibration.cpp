#include "calibration.h"

using namespace cv;
using namespace std;

bool load_calibration(const string& path, Mat& K, Mat& D)
{
    FileStorage fs(path, FileStorage::READ);
    if (!fs.isOpened()) return false;
    fs["camera_matrix"] >> K;
    fs["dist_coeffs"] >> D;
    return !K.empty();
}

bool save_calibration(const string& path, const Mat& K, const Mat& D,
    double rms, int bw, int bh, float sq, int n)
{
    FileStorage fs(path, FileStorage::WRITE);
    if (!fs.isOpened()) return false;
    fs << "camera_matrix" << K << "dist_coeffs" << D
       << "reprojection_error" << rms << "board_cols" << bw
       << "board_rows" << bh << "square_size" << sq << "image_count" << n;
    return true;
}
