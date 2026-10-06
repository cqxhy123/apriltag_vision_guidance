#include "types.h"
#include "quaternion.h"
#include "fusion.h"
#include "fusion_pipeline.h"
#include "test_framework.h"

#include <opencv2/calib3d.hpp>
#include <cmath>
#include <map>
#include <vector>

using namespace cv;

namespace {

Mat makeK(double f = 800.0, double cx = 640.0, double cy = 360.0)
{
    return (Mat_<double>(3, 3) << f, 0, cx, 0, f, cy, 0, 0, 1);
}

// 平台系放一个 tag：位置 (x,y,0)、无旋转。T_platform_in_tag（平台→tag）= 平移(−x,−y,0)。
TagConfig makeCfg(int id, double size, double x, double y)
{
    TagConfig c;
    c.id = id; c.tag_size = size; c.x = x; c.y = y; c.z = 0;
    c.roll = c.pitch = c.yaw = 0;
    Mat R = Mat::eye(3, 3, CV_64F);
    Mat t = (Mat_<double>(3, 1) << -x, -y, 0.0);
    c.T_platform_in_tag = build_4x4_transform(R, t);
    return c;
}

// tag 系 4 角点 → 平台系（与 fusion.cpp 的 tag_corners_platform 同法）
std::vector<Point3f> platformCorners(const TagConfig& c)
{
    double h = c.tag_size * 0.5;
    double xy[4][2] = {{-h,-h},{h,-h},{h,h},{-h,h}};
    Mat T_tag_in_platform = inv_4x4(c.T_platform_in_tag);
    std::vector<Point3f> out;
    for (int j = 0; j < 4; j++) {
        Mat v = (Mat_<double>(4, 1) << xy[j][0], xy[j][1], 0.0, 1.0);
        Mat w = T_tag_in_platform * v;
        out.emplace_back((float)w.at<double>(0), (float)w.at<double>(1), (float)w.at<double>(2));
    }
    return out;
}

// 用已知平台位姿投影各 tag，填成 TagPose（联合解只用 id/area/corners）。
// shift_first_px：若 >-1e8，把**第一个** tag 的 4 角点整体在 x 上平移该像素（造离群）。
std::vector<TagPose> projectTags(const std::vector<TagConfig>& cfgs, const Mat& R, const Mat& t,
                                 const Mat& K, const Mat& D, double shift_first_px = -1e9)
{
    std::vector<TagPose> poses;
    for (size_t i = 0; i < cfgs.size(); i++) {
        auto obj = platformCorners(cfgs[i]);
        std::vector<Point2f> img;
        projectPoints(obj, R, t, K, D, img);
        TagPose tp; tp.id = cfgs[i].id; tp.area_px = 1000.0; tp.rpe = 0.0;
        for (int j = 0; j < 4; j++) {
            tp.corners[2 * j]   = img[j].x + (float)((i == 0 && shift_first_px > -1e8) ? shift_first_px : 0.0);
            tp.corners[2 * j + 1] = img[j].y;
        }
        poses.push_back(tp);
    }
    return poses;
}

double rot_diff_deg(const Mat& R1, const Mat& R2)
{
    Mat R = R1 * R2.t();
    double tr = R.at<double>(0,0) + R.at<double>(1,1) + R.at<double>(2,2);
    double c = (tr - 1.0) * 0.5;
    c = std::min(1.0, std::max(-1.0, c));
    return std::acos(c) * 180.0 / CV_PI;
}

} // namespace

// 合成共面标签 + 已知位姿 → 联合解应恢复出平移与旋转。
TEST(fuse_joint_recovers_known_pose)
{
    std::vector<TagConfig> cfgs = {
        makeCfg(1, 0.08, -0.14, 0.0),
        makeCfg(2, 0.08,  0.14, 0.0),
        makeCfg(3, 0.08,  0.00, 0.14),
    };
    std::map<int, TagConfig> cm;
    for (auto& c : cfgs) cm[c.id] = c;

    Mat K = makeK(), D = Mat::zeros(5, 1, CV_64F);
    Mat R; Rodrigues(Vec3d(0, 0.26, 0), R);   // ~15° 绕 y
    Mat t = (Mat_<double>(3, 1) << 0.05, -0.03, 1.5);
    auto poses = projectTags(cfgs, R, t, K, D);

    FilterConfig fc;
    FusedPose r = fuse_poses_joint(poses, cm, K, D, Vec4d(1, 0, 0, 0), false, fc);
    CHECK(r.valid);
    CHECK(r.tag_count == 3);
    CHECK_NEAR(r.T_pltf_in_cam.at<double>(0, 3), 0.05, 1e-2);
    CHECK_NEAR(r.T_pltf_in_cam.at<double>(1, 3), -0.03, 1e-2);
    CHECK_NEAR(r.T_pltf_in_cam.at<double>(2, 3), 1.5, 1e-2);

    Mat Rr, tr_;
    decompose_4x4(r.T_pltf_in_cam, Rr, tr_);
    CHECK(rot_diff_deg(Rr, R) < 1.0);
}

// 单标签：联合解应返回 invalid（调用方回退逐标签路径）。
TEST(fuse_joint_single_tag_is_invalid)
{
    std::vector<TagConfig> cfgs = { makeCfg(1, 0.08, 0.0, 0.0) };
    std::map<int, TagConfig> cm;
    for (auto& c : cfgs) cm[c.id] = c;
    Mat K = makeK(), D = Mat::zeros(5, 1, CV_64F);
    Mat R = Mat::eye(3, 3, CV_64F);
    Mat t = (Mat_<double>(3, 1) << 0.0, 0.0, 1.5);
    auto poses = projectTags(cfgs, R, t, K, D);

    FilterConfig fc;
    FusedPose r = fuse_poses_joint(poses, cm, K, D, Vec4d(1, 0, 0, 0), false, fc);
    CHECK(!r.valid);
    CHECK(!r.quality_reject);   // 单标签=「解不出」，可回退；不是质量拒绝
}

// 两个候选解都与上帧姿态夹角超限 → 质量拒绝（valid=false 且 quality_reject=true），
// 使调用方**不回退**旧融合，异常量测不会重新进管线。
TEST(fuse_joint_rotation_gate_is_quality_reject)
{
    std::vector<TagConfig> cfgs = {
        makeCfg(1, 0.08, -0.14,  0.00),
        makeCfg(2, 0.08,  0.14,  0.00),
        makeCfg(3, 0.08,  0.00,  0.14),
    };
    std::map<int, TagConfig> cm;
    for (auto& c : cfgs) cm[c.id] = c;

    Mat K = makeK(), D = Mat::zeros(5, 1, CV_64F);
    Mat R; Rodrigues(Vec3d(0, 0.26, 0), R);          // 真值 ~15° 绕 y
    Mat t = (Mat_<double>(3, 1) << 0.0, 0.0, 1.5);
    auto poses = projectTags(cfgs, R, t, K, D);

    FilterConfig fc;
    fc.r_jump_max_deg = 0.0;                          // 任何非零夹角都超限
    FusedPose r = fuse_poses_joint(poses, cm, K, D,
                                   Vec4d(1, 0, 0, 0) /*单位阵，与真值差 15°*/, true, fc);
    CHECK(!r.valid);
    CHECK(r.quality_reject);
}

// 一个标签角点被整体平移（离群）→ 应被残差 MAD 剔除并重解，位姿仍恢复。
// 用 5 个标签（4 外角 + 中心）：≥5 个样本时 MAD 才能把离群与内点分开
// （3~4 个标签时拟合被离群带偏、残差趋于接近，鲁棒门分辨不出 —— 已知限制）。
TEST(fuse_joint_rejects_outlier_tag)
{
    std::vector<TagConfig> cfgs = {
        makeCfg(1, 0.08, -0.14,  0.00),
        makeCfg(2, 0.08,  0.14,  0.00),
        makeCfg(3, 0.08,  0.00,  0.14),
        makeCfg(4, 0.08,  0.00, -0.14),
        makeCfg(5, 0.08,  0.00,  0.00),
    };
    std::map<int, TagConfig> cm;
    for (auto& c : cfgs) cm[c.id] = c;

    Mat K = makeK(), D = Mat::zeros(5, 1, CV_64F);
    Mat R; Rodrigues(Vec3d(0.1, 0.0, 0.0), R);
    Mat t = (Mat_<double>(3, 1) << 0.0, 0.0, 1.4);
    auto poses = projectTags(cfgs, R, t, K, D, /*shift_first_px=*/40.0);   // tag 1 造歪

    FilterConfig fc;
    FusedPose r = fuse_poses_joint(poses, cm, K, D, Vec4d(1, 0, 0, 0), false, fc);
    CHECK(r.valid);
    CHECK(r.tag_count == 4);                       // 离群标签被剔（5 → 4）
    bool rejected1 = false;
    for (int id : r.rejected_ids) if (id == 1) rejected1 = true;
    CHECK(rejected1);
    CHECK_NEAR(r.T_pltf_in_cam.at<double>(2, 3), 1.4, 2e-2);   // 重解后仍恢复
}

// 有上帧姿态（时序）时不应把好解挑坏：给一个接近真值的 prev_q，仍恢复。
TEST(fuse_joint_temporal_prev_keeps_good_solution)
{
    std::vector<TagConfig> cfgs = {
        makeCfg(1, 0.08, -0.14, 0.0),
        makeCfg(2, 0.08,  0.14, 0.0),
    };
    std::map<int, TagConfig> cm;
    for (auto& c : cfgs) cm[c.id] = c;

    Mat K = makeK(), D = Mat::zeros(5, 1, CV_64F);
    Mat R; Rodrigues(Vec3d(0, 0.20, 0), R);
    Mat t = (Mat_<double>(3, 1) << 0.0, 0.0, 1.6);
    auto poses = projectTags(cfgs, R, t, K, D);

    Vec4d prev_q = mat_to_quat(R);   // 上帧≈真值
    FilterConfig fc;
    FusedPose r = fuse_poses_joint(poses, cm, K, D, prev_q, true, fc);
    CHECK(r.valid);
    Mat Rr, tr_;
    decompose_4x4(r.T_pltf_in_cam, Rr, tr_);
    CHECK(rot_diff_deg(Rr, R) < 1.0);
    CHECK_NEAR(r.T_pltf_in_cam.at<double>(2, 3), 1.6, 1e-2);
}
