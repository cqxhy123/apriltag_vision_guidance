#include "visualization.h"
#include "quaternion.h"

using namespace cv;
using namespace std;

// ============================================================================
// draw_axes / draw_platform_center
// ============================================================================

void draw_axes(Mat& frame, const Vec3d& rvec, const Vec3d& tvec,
    const Mat& K, const Mat& dist, double axis_len, int thickness)
{
    float L = (float)axis_len;
    float pts_buf[4][3] = { {0,0,0}, {L,0,0}, {0,L,0}, {0,0,-L} };
    Mat pts(4, 3, CV_32F, pts_buf);
    vector<Point2f> proj;
    projectPoints(pts, rvec, tvec, K, dist, proj);
    if (proj.size() < 4) return;
    Point o((int)proj[0].x, (int)proj[0].y);
    arrowedLine(frame, o, Point((int)proj[1].x, (int)proj[1].y), Scalar(0,0,255), thickness);
    arrowedLine(frame, o, Point((int)proj[2].x, (int)proj[2].y), Scalar(0,255,0), thickness);
    arrowedLine(frame, o, Point((int)proj[3].x, (int)proj[3].y), Scalar(255,0,0), thickness);
}

void draw_platform_center(Mat& frame, const FusedPose& fused,
    const Mat& K, const Mat& dist, double axis_len)
{
    if (!fused.valid) return;
    Mat R, t;
    decompose_4x4(fused.T_pltf_in_cam, R, t);
    Mat rvec;
    Rodrigues(R, rvec);

    float L = (float)axis_len;
    // Platform frame: X=right, Y=up, Z=toward camera (outward from wall)
    float pts_buf[4][3] = { {0,0,0}, {L,0,0}, {0,L,0}, {0,0,L} };
    Mat pts(4, 3, CV_32F, pts_buf);
    vector<Point2f> proj;
    projectPoints(pts, rvec, t, K, dist, proj);
    if (proj.size() < 4) return;

    Point o((int)proj[0].x, (int)proj[0].y);
    circle(frame, o, 8, Scalar(0, 255, 255), -1);
    circle(frame, o, 10, Scalar(0, 255, 255), 2);
    arrowedLine(frame, o, Point((int)proj[1].x, (int)proj[1].y), Scalar(0,0,255), 3);
    arrowedLine(frame, o, Point((int)proj[2].x, (int)proj[2].y), Scalar(0,255,0), 3);
    arrowedLine(frame, o, Point((int)proj[3].x, (int)proj[3].y), Scalar(255,0,0), 3);
    putText(frame, "P_X", proj[1], FONT_HERSHEY_SIMPLEX, 0.6, Scalar(0,0,255), 2);
    putText(frame, "P_Y", proj[2], FONT_HERSHEY_SIMPLEX, 0.6, Scalar(0,255,0), 2);
    putText(frame, "P_Z", proj[3], FONT_HERSHEY_SIMPLEX, 0.6, Scalar(255,0,0), 2);
}

// ============================================================================
// (draw_hud / plot_quality removed — no callers)
// ============================================================================

