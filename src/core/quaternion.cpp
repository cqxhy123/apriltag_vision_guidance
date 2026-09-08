#include "quaternion.h"

using namespace cv;
using namespace std;

Vec4d mat_to_quat(const Mat& R)
{
    CV_Assert(R.rows == 3 && R.cols == 3);
    double m00 = R.at<double>(0, 0), m01 = R.at<double>(0, 1), m02 = R.at<double>(0, 2);
    double m10 = R.at<double>(1, 0), m11 = R.at<double>(1, 1), m12 = R.at<double>(1, 2);
    double m20 = R.at<double>(2, 0), m21 = R.at<double>(2, 1), m22 = R.at<double>(2, 2);

    double trace = m00 + m11 + m22;
    double qw, qx, qy, qz;

    if (trace > 0) {
        double s = sqrt(trace + 1.0) * 2.0;
        qw = 0.25 * s;
        qx = (m21 - m12) / s;
        qy = (m02 - m20) / s;
        qz = (m10 - m01) / s;
    } else if (m00 > m11 && m00 > m22) {
        double s = sqrt(1.0 + m00 - m11 - m22) * 2.0;
        qw = (m21 - m12) / s;
        qx = 0.25 * s;
        qy = (m01 + m10) / s;
        qz = (m02 + m20) / s;
    } else if (m11 > m22) {
        double s = sqrt(1.0 + m11 - m00 - m22) * 2.0;
        qw = (m02 - m20) / s;
        qx = (m01 + m10) / s;
        qy = 0.25 * s;
        qz = (m12 + m21) / s;
    } else {
        double s = sqrt(1.0 + m22 - m00 - m11) * 2.0;
        qw = (m10 - m01) / s;
        qx = (m02 + m20) / s;
        qy = (m12 + m21) / s;
        qz = 0.25 * s;
    }
    return Vec4d(qw, qx, qy, qz);
}

Mat quat_to_mat(const Vec4d& q)
{
    double qw = q[0], qx = q[1], qy = q[2], qz = q[3];
    double n = sqrt(qw * qw + qx * qx + qy * qy + qz * qz);
    qw /= n; qx /= n; qy /= n; qz /= n;

    Mat R(3, 3, CV_64F);
    R.at<double>(0, 0) = 1 - 2 * qy * qy - 2 * qz * qz;
    R.at<double>(0, 1) = 2 * qx * qy - 2 * qz * qw;
    R.at<double>(0, 2) = 2 * qx * qz + 2 * qy * qw;
    R.at<double>(1, 0) = 2 * qx * qy + 2 * qz * qw;
    R.at<double>(1, 1) = 1 - 2 * qx * qx - 2 * qz * qz;
    R.at<double>(1, 2) = 2 * qy * qz - 2 * qx * qw;
    R.at<double>(2, 0) = 2 * qx * qz - 2 * qy * qw;
    R.at<double>(2, 1) = 2 * qy * qz + 2 * qx * qw;
    R.at<double>(2, 2) = 1 - 2 * qx * qx - 2 * qy * qy;
    return R;
}

Vec4d quat_slerp(const Vec4d& q1, const Vec4d& q2, double t)
{
    double cos_omega = q1[0]*q2[0] + q1[1]*q2[1] + q1[2]*q2[2] + q1[3]*q2[3];
    Vec4d qq2 = q2;
    if (cos_omega < 0) {
        cos_omega = -cos_omega;
        qq2 = -q2;
    }
    if (cos_omega > 1.0) cos_omega = 1.0;
    if (cos_omega < -1.0) cos_omega = -1.0;
    double omega = acos(cos_omega);
    double sin_omega = sin(omega);
    if (sin_omega < 1e-6)
        return (1 - t) * q1 + t * qq2;
    double s1 = sin((1.0 - t) * omega) / sin_omega;
    double s2 = sin(t * omega) / sin_omega;
    return s1 * q1 + s2 * qq2;
}

Vec4d quat_weighted_average(const vector<Vec4d>& quats, const vector<double>& weights)
{
    int n = (int)quats.size();
    if (n == 0) return Vec4d(1, 0, 0, 0);
    if (n == 1) return quats[0];

    vector<Vec4d> qs = quats;
    for (int i = 1; i < n; i++) {
        double dot = qs[i][0]*qs[0][0] + qs[i][1]*qs[0][1]
                   + qs[i][2]*qs[0][2] + qs[i][3]*qs[0][3];
        if (dot < 0) qs[i] = -qs[i];
    }

    Mat M = Mat::zeros(4, 4, CV_64F);
    for (int i = 0; i < n; i++) {
        double w = weights[i];
        double q0 = qs[i][0], q1 = qs[i][1], q2 = qs[i][2], q3 = qs[i][3];
        M.at<double>(0,0) += w * q0 * q0;
        M.at<double>(0,1) += w * q0 * q1;  M.at<double>(1,1) += w * q1 * q1;
        M.at<double>(0,2) += w * q0 * q2;  M.at<double>(1,2) += w * q1 * q2;  M.at<double>(2,2) += w * q2 * q2;
        M.at<double>(0,3) += w * q0 * q3;  M.at<double>(1,3) += w * q1 * q3;  M.at<double>(2,3) += w * q2 * q3;  M.at<double>(3,3) += w * q3 * q3;
    }
    M.at<double>(1,0) = M.at<double>(0,1);
    M.at<double>(2,0) = M.at<double>(0,2);  M.at<double>(2,1) = M.at<double>(1,2);
    M.at<double>(3,0) = M.at<double>(0,3);  M.at<double>(3,1) = M.at<double>(1,3);  M.at<double>(3,2) = M.at<double>(2,3);

    Mat evals, evecs;
    eigen(M, evals, evecs);

    Vec4d q_avg(
        evecs.at<double>(0, 0),
        evecs.at<double>(0, 1),
        evecs.at<double>(0, 2),
        evecs.at<double>(0, 3)
    );

    if (q_avg[0] < 0) q_avg = -q_avg;

    double nrm = sqrt(q_avg.dot(q_avg));
    if (nrm > 1e-12) q_avg /= nrm;
    else q_avg = Vec4d(1, 0, 0, 0);

    return q_avg;
}

Mat build_4x4_transform(const Mat& R, const Mat& t)
{
    Mat T = Mat::eye(4, 4, CV_64F);
    R.copyTo(T(Rect(0, 0, 3, 3)));
    T.at<double>(0, 3) = t.at<double>(0, 0);
    T.at<double>(1, 3) = t.at<double>(1, 0);
    T.at<double>(2, 3) = t.at<double>(2, 0);
    return T;
}

void decompose_4x4(const Mat& T, Mat& R, Mat& t)
{
    if (T.empty() || T.rows < 4 || T.cols < 4 || T.channels() != 1)
    {
        CV_Error(Error::StsBadArg, "decompose_4x4: T must be a non-empty single-channel 4x4 matrix");
    }

    Mat T64;
    if (T.type() != CV_64F)
    {
        T.convertTo(T64, CV_64F);
    }
    else
    {
        T64 = T;
    }

    R = T64(Rect(0, 0, 3, 3)).clone();
    t = T64(Range(0, 3), Range(3, 4)).clone();
}

Mat inv_4x4(const Mat& T)
{
    if (T.empty() || T.rows < 4 || T.cols < 4 || T.channels() != 1)
    {
        CV_Error(Error::StsBadArg, "inv_4x4: T must be a non-empty single-channel 4x4 matrix");
    }

    Mat T64;
    if (T.type() != CV_64F)
    {
        T.convertTo(T64, CV_64F);
    }
    else
    {
        T64 = T;
    }

    Mat R = T64(Rect(0, 0, 3, 3)).clone();
    Mat t = T64(Range(0, 3), Range(3, 4)).clone();

    Mat Rt = R.t();
    Mat inv_t = -Rt * t;

    Mat Tinv = Mat::eye(4, 4, CV_64F);
    Rt.copyTo(Tinv(Rect(0, 0, 3, 3)));
    Tinv.at<double>(0, 3) = inv_t.at<double>(0, 0);
    Tinv.at<double>(1, 3) = inv_t.at<double>(1, 0);
    Tinv.at<double>(2, 3) = inv_t.at<double>(2, 0);
    return Tinv;
}

Mat euler_to_rot(double roll_deg, double pitch_deg, double yaw_deg)
{
    double rx = roll_deg * CV_PI / 180.0;
    double ry = pitch_deg * CV_PI / 180.0;
    double rz = yaw_deg * CV_PI / 180.0;

    Mat Rx = Mat::eye(3, 3, CV_64F);
    Rx.at<double>(1, 1) = cos(rx);  Rx.at<double>(1, 2) = -sin(rx);
    Rx.at<double>(2, 1) = sin(rx);  Rx.at<double>(2, 2) = cos(rx);

    Mat Ry = Mat::eye(3, 3, CV_64F);
    Ry.at<double>(0, 0) = cos(ry);  Ry.at<double>(0, 2) = sin(ry);
    Ry.at<double>(2, 0) = -sin(ry); Ry.at<double>(2, 2) = cos(ry);

    Mat Rz = Mat::eye(3, 3, CV_64F);
    Rz.at<double>(0, 0) = cos(rz);  Rz.at<double>(0, 1) = -sin(rz);
    Rz.at<double>(1, 0) = sin(rz);  Rz.at<double>(1, 1) = cos(rz);

    return Rz * Ry * Rx;
}

Vec3d rotationMatrixToEulerAngles(const Mat& R)
{
    double r00 = R.at<double>(0, 0), r01 = R.at<double>(0, 1), r02 = R.at<double>(0, 2);
    double r10 = R.at<double>(1, 0), r11 = R.at<double>(1, 1), r12 = R.at<double>(1, 2);
    double r20 = R.at<double>(2, 0), r21 = R.at<double>(2, 1), r22 = R.at<double>(2, 2);

    double sy = sqrt(r00 * r00 + r10 * r10);
    bool singular = sy < 1e-6;

    double x, y, z;
    if (!singular) {
        x = atan2(r21, r22);
        y = atan2(-r20, sy);
        z = atan2(r10, r00);
    } else {
        x = atan2(-r12, r11);
        y = atan2(-r20, sy);
        z = 0;
    }
    return Vec3d(x, y, z);
}
