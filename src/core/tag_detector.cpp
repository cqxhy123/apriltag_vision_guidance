#include "tag_detector.h"
#include "quaternion.h"
#include "visualization.h"

using namespace cv;
using namespace std;

void refine_tag_corners(cv::InputArray _gray, apriltag_detection_t* det)
{
    cv::Mat gray = _gray.getMat();

    // Clamp corners to image interior: cornerSubPix 3x3 window needs 1px margin
    float xmin = 1.0f, ymin = 1.0f;
    float xmax = (float)(gray.cols - 2), ymax = (float)(gray.rows - 2);
    if (xmax < xmin || ymax < ymin) return; // image too small

    std::vector<cv::Point2f> corners(4);
    for (int j = 0; j < 4; j++) {
        float x = (float)det->p[j][0];
        float y = (float)det->p[j][1];
        if (x < xmin || x > xmax || y < ymin || y > ymax) return; // skip this tag
        corners[j] = cv::Point2f(x, y);
    }

    cv::cornerSubPix(gray, corners, cv::Size(3, 3), cv::Size(-1, -1),
                     cv::TermCriteria(cv::TermCriteria::EPS + cv::TermCriteria::COUNT, 10, 0.01));
    for (int j = 0; j < 4; j++) {
        det->p[j][0] = corners[j].x;
        det->p[j][1] = corners[j].y;
    }
}

static inline double tri_area(double ax, double ay, double bx, double by, double cx, double cy)
{
    return 0.5 * fabs(ax * (by - cy) + bx * (cy - ay) + cx * (ay - by));
}

double compute_tag_area(const apriltag_detection_t* det)
{
    double a1 = tri_area(det->p[0][0], det->p[0][1],
                         det->p[1][0], det->p[1][1],
                         det->p[2][0], det->p[2][1]);
    double a2 = tri_area(det->p[0][0], det->p[0][1],
                         det->p[2][0], det->p[2][1],
                         det->p[3][0], det->p[3][1]);
    return a1 + a2;
}

bool estimate_tag_pose_epnp(
    const apriltag_detection_t* det,
    double tag_size,
    const Mat& K,
    const Mat& dist,
    Mat& T_tag_in_cam,
    Vec3d& rvec_out,
    Vec3d& tvec_out,
    Mat* R_out)
{
    float half = (float)(tag_size * 0.5);
    float obj_buf[4][3] = {
        {-half, -half, 0}, { half, -half, 0},
        { half,  half, 0}, {-half,  half, 0}
    };
    Mat obj_pts(4, 3, CV_32F, obj_buf);

    vector<Point2f> img_pts;
    img_pts.reserve(4);
    for (int j = 0; j < 4; j++)
        img_pts.emplace_back((float)det->p[j][0], (float)det->p[j][1]);

    Mat rvec, tvec;
    bool ok = solvePnP(obj_pts, img_pts, K, dist, rvec, tvec, false, SOLVEPNP_IPPE);
    if (!ok) return false;

    rvec_out = Vec3d(rvec.at<double>(0), rvec.at<double>(1), rvec.at<double>(2));
    tvec_out = Vec3d(tvec.at<double>(0), tvec.at<double>(1), tvec.at<double>(2));

    Mat R;
    Rodrigues(rvec, R);
    if (R_out) *R_out = R;
    Mat t_mat = (Mat_<double>(3, 1) << tvec_out[0], tvec_out[1], tvec_out[2]);
    T_tag_in_cam = build_4x4_transform(R, t_mat);
    return true;
}

double compute_reprojection_error(const apriltag_detection_t* det,
    const Mat& K, const Mat& dist, const Vec3d& rvec, const Vec3d& tvec,
    double tag_size)
{
    vector<Point2f> proj;
    float half = (float)(tag_size * 0.5);
    float obj_buf[4][3] = {
        {-half, -half, 0}, { half, -half, 0},
        { half,  half, 0}, {-half,  half, 0}
    };
    Mat obj_pts(4, 3, CV_32F, obj_buf);
    projectPoints(obj_pts, rvec, tvec, K, dist, proj);
    double err2 = 0;
    for (int j = 0; j < 4; j++) {
        double dx = proj[j].x - det->p[j][0];
        double dy = proj[j].y - det->p[j][1];
        err2 += dx * dx + dy * dy;
    }
    return sqrt(err2 / 4.0);
}

// ────────────────────────────────────────────────────────────────────────────
// Extracted from DetectionWorker::processNextFrame()
// ────────────────────────────────────────────────────────────────────────────

vector<TagPose> estimate_and_annotate_tags(
    zarray_t* detections,
    const Mat& gray,
    Mat& displayFrame,
    const map<int, TagConfig>& tagConfigs,
    const Mat& K,
    const Mat& D,
    double maxRpe,
    vector<TagReject>* rejects)
{
    vector<TagPose> poses;
    int nd = zarray_size(detections);

    auto fill_corners = [](const apriltag_detection_t* d, float out[8]) {
        for (int j = 0; j < 4; j++) {
            out[2*j]   = (float)d->p[j][0];
            out[2*j+1] = (float)d->p[j][1];
        }
    };

    for (int i = 0; i < nd; i++) {
        apriltag_detection_t* det;
        zarray_get(detections, i, &det);

        // 精化放最前：未知/被拒标签也要记进日志，角点需与接受标签同一口径（亚像素）。
        refine_tag_corners(gray, det);
        double area = compute_tag_area(det);

        auto it = tagConfigs.find(det->id);
        if (it == tagConfigs.end()) {
            // Unknown tag: draw gray border
            for (int j = 0; j < 4; j++)
                line(displayFrame, Point((int)det->p[j][0], (int)det->p[j][1]),
                     Point((int)det->p[(j+1)%4][0], (int)det->p[(j+1)%4][1]),
                     Scalar(128,128,128), 1);
            if (rejects) {
                TagReject r;
                r.id = det->id; r.area_px = area; r.reason = 1; r.has_pose = false;
                fill_corners(det, r.corners);
                rejects->push_back(r);
            }
            continue;
        }
        const TagConfig& cfg = it->second;

        TagPose tp;
        tp.id = det->id;
        tp.area_px = area;
        fill_corners(det, tp.corners);
        if (!estimate_tag_pose_epnp(det, cfg.tag_size, K, D,
                tp.T_tag_in_cam, tp.rvec, tp.tvec, &tp.R_tag_in_cam))
            continue;

        double rpe = compute_reprojection_error(det, K, D, tp.rvec, tp.tvec, cfg.tag_size);
        tp.rpe = rpe;
        if (rpe > maxRpe) {
            // High RPE: red border + RPE label
            for (int j = 0; j < 4; j++)
                line(displayFrame, Point((int)det->p[j][0], (int)det->p[j][1]),
                     Point((int)det->p[(j+1)%4][0], (int)det->p[(j+1)%4][1]),
                     Scalar(0, 0, 180), 2);
            putText(displayFrame, cv::format("RPE:%.1f", rpe),
                Point((int)det->c[0]-25, (int)det->c[1]+5),
                FONT_HERSHEY_SIMPLEX, 0.35, Scalar(0, 0, 200), 1);
            if (rejects) {
                TagReject r;
                r.id = det->id; r.area_px = area; r.rpe = rpe; r.reason = 2;
                r.has_pose = true;
                r.tvec = tp.tvec;
                r.q = mat_to_quat(tp.R_tag_in_cam);
                fill_corners(det, r.corners);
                rejects->push_back(r);
            }
            continue;
        }

        tp.T_pltf_in_cam = tp.T_tag_in_cam * cfg.T_platform_in_tag;
        poses.push_back(tp);

        // Valid tag: green border + center + ID + area + axes + distance
        for (int j = 0; j < 4; j++)
            line(displayFrame, Point((int)det->p[j][0], (int)det->p[j][1]),
                 Point((int)det->p[(j+1)%4][0], (int)det->p[(j+1)%4][1]),
                 Scalar(0,255,0), 2);
        circle(displayFrame, Point((int)det->c[0], (int)det->c[1]), 4, Scalar(0,0,255), -1);
        putText(displayFrame, "ID:" + to_string(det->id) + "(" + to_string((int)area) + "px)",
            Point((int)det->c[0]-30, (int)det->c[1]-12),
            FONT_HERSHEY_SIMPLEX, 0.4, Scalar(255,0,0), 1);
        draw_axes(displayFrame, tp.rvec, tp.tvec, K, D, cfg.tag_size * 0.4, 1);

        double di = norm(tp.tvec);
        putText(displayFrame, cv::format("d:%.2fm", di),
            Point((int)det->c[0]-40, (int)det->c[1]+20),
            FONT_HERSHEY_SIMPLEX, 0.4, Scalar(0,255,255), 1);
    }

    return poses;
}
