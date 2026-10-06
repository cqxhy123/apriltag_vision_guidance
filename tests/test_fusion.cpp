#include "types.h"
#include "quaternion.h"
#include "fusion.h"
#include "fusion_pipeline.h"
#include "test_framework.h"

#include <opencv2/calib3d.hpp>
#include <cmath>
#include <vector>

using namespace cv;

namespace {

// A tag pose with identity rotation and its origin at (x,y,z) in the camera
// frame (platform-frame tag config is irrelevant to the fusion math).
TagPose makePose(double x, double y, double z, double area)
{
    TagPose p;
    p.id = 0;
    p.area_px = area;
    p.rpe = 0.0;
    Mat R = Mat::eye(3, 3, CV_64F);
    Mat t = (Mat_<double>(3, 1) << x, y, z);
    p.T_pltf_in_cam = build_4x4_transform(R, t);
    p.T_tag_in_cam = p.T_pltf_in_cam.clone();
    return p;
}

} // namespace

TEST(fuse_poses_empty_is_invalid)
{
    FusedPose r = fuse_poses({});
    CHECK(!r.valid);
    CHECK(r.tag_count == 0);
}

TEST(fuse_poses_single_tag)
{
    FusedPose r = fuse_poses({ makePose(0, 0, 2.0, 100.0) });
    CHECK(r.valid);
    CHECK(r.tag_count == 1);
    CHECK_NEAR(r.total_area, 100.0, 1e-9);
    CHECK_NEAR(r.distance, 2.0, 1e-9);
}

TEST(fuse_poses_area_weighted_mean)
{
    // Translation is area-weighted over the inlier set.
    FusedPose r = fuse_poses({
        makePose(0.0, 0.0, 2.0, 300.0),   // weight 0.75
        makePose(2.0, 0.0, 2.0, 100.0),   // weight 0.25
    });
    CHECK(r.valid);
    CHECK(r.tag_count == 2);
    CHECK_NEAR(r.total_area, 400.0, 1e-9);
    CHECK_NEAR(r.distance, 2.0, 1e-9);
    CHECK_NEAR(r.T_pltf_in_cam.at<double>(0, 3), 0.5, 1e-9); // 0.75*0 + 0.25*2
    CHECK_NEAR(r.T_pltf_in_cam.at<double>(1, 3), 0.0, 1e-9);
    CHECK_NEAR(r.T_pltf_in_cam.at<double>(2, 3), 2.0, 1e-9);
}

TEST(fuse_poses_rejects_far_outlier)
{
    // Two tags near z=1.0, one far outlier at z=4.0 -> outlier must be dropped.
    FusedPose r = fuse_poses({
        makePose(0.0, 0.0, 1.00, 100.0),
        makePose(0.0, 0.0, 1.05, 100.0),
        makePose(0.0, 0.0, 4.00, 100.0),
    });
    CHECK(r.valid);
    CHECK(r.tag_count == 2);                       // outlier rejected
    CHECK_NEAR(r.total_area, 200.0, 1e-9);
    CHECK_NEAR(r.distance, 1.025, 1e-9);           // (1.00 + 1.05)/2
}

TEST(fuse_poses_no_rejection_below_three_tags)
{
    // MAD outlier rejection only activates with >= 3 tags; two far-apart tags
    // are both kept.
    FusedPose r = fuse_poses({
        makePose(0.0, 0.0, 1.0, 100.0),
        makePose(0.0, 0.0, 9.0, 100.0),
    });
    CHECK(r.valid);
    CHECK(r.tag_count == 2);
    CHECK_NEAR(r.distance, 5.0, 1e-9);
}

TEST(fusion_pipeline_first_frame_initializes)
{
    FilterConfig fc;
    fc.alpha_min = 0.5; fc.alpha_max = 0.5;
    fc.ref_area = 1.0;   // any positive area -> confidence 1.0
    fc.reset_n = 1000;   // keep warmup logic out of these tests
    fc.warmup_n = 3;

    FusionPipeline pipe(fc);
    FusedPose r1 = pipe.process({ makePose(0, 0, 1.0, 100.0) }, 0.05);
    CHECK(r1.valid);
    CHECK(!r1.predicted);
    CHECK_NEAR(r1.distance, 1.0, 1e-9);   // init returns raw input untouched
}

TEST(fusion_pipeline_ewma_converges)
{
    FilterConfig fc;
    fc.alpha_min = 0.5; fc.alpha_max = 0.5;
    fc.ref_area = 1.0;
    fc.reset_n = 1000;
    fc.warmup_n = 3;
    fc.gate_enabled = false;   // 本测试用大幅跳变验 EWMA，门会把它当异常位姿

    FusionPipeline pipe(fc);
    (void)pipe.process({ makePose(0, 0, 1.0, 100.0) }, 0.05);   // init at 1.0
    FusedPose r2 = pipe.process({ makePose(0, 0, 3.0, 100.0) }, 0.05);
    CHECK_NEAR(r2.distance, 2.0, 1e-9);   // 0.5*3 + 0.5*1
    FusedPose r3 = pipe.process({ makePose(0, 0, 3.0, 100.0) }, 0.05);
    CHECK_NEAR(r3.distance, 2.5, 1e-9);   // 0.5*3 + 0.5*2
    CHECK(r3.distance < 3.0);
    CHECK(!r3.predicted);
}

TEST(fusion_pipeline_predicts_through_short_dropout_then_gives_up)
{
    FilterConfig fc;
    fc.alpha_min = 0.5; fc.alpha_max = 0.5;
    fc.ref_area = 1.0;
    fc.reset_n = 1000;
    fc.warmup_n = 3;
    fc.gate_enabled = false;   // 本测试用大幅跳变验外推，门会把它当异常位姿

    FusionPipeline pipe(fc);
    (void)pipe.process({ makePose(0, 0, 1.0, 100.0) }, 0.05);   // init at 1.0
    (void)pipe.process({ makePose(0, 0, 3.0, 100.0) }, 0.05);   // -> 2.0
    (void)pipe.process({ makePose(0, 0, 3.0, 100.0) }, 0.05);   // -> 2.5 (t_prev)

    // Empty input (no tags detected) -> EWMA extrapolates forward.
    FusedPose l1 = pipe.process({}, 0.05);
    CHECK(l1.predicted);
    CHECK(l1.valid);
    CHECK(l1.distance >= 2.5 - 1e-9);     // extrapolated from t_prev = 2.5

    // The predictor gives up after MAX_PREDICT_FRAMES = 5 consecutive drops:
    // 4 more predictions, then the 6th invalid frame reports invalid.
    FusedPose l;
    for (int i = 0; i < 4; i++) {
        l = pipe.process({}, 0.05);
        CHECK(l.predicted);
    }
    FusedPose gone = pipe.process({}, 0.05);
    CHECK(!gone.valid);
    CHECK(!gone.predicted);
}

// 速度是**平台相对相机**的平动速度，板坐标系（m/s）：由「相机在板系的位置」
// p = −Rᵀt 的**负导数**在相邻有效量测间按累计真实 Δt 差分而来。本测试 R=单位阵，
// 故速度即 ṫ（板在相机系中的速度）。
TEST(fusion_pipeline_velocity_board_frame_mps)
{
    FilterConfig fc;
    fc.alpha_min = 0.5; fc.alpha_max = 0.5;
    fc.vel_alpha = 1.0;   // 不平滑 → 即原始差分
    fc.ref_area = 1.0;
    fc.reset_n = 1000;
    fc.warmup_n = 3;

    FusionPipeline pipe(fc);
    FusedPose r1 = pipe.process({ makePose(0, 0, 1.0, 100.0) }, 0.05);   // init
    CHECK_NEAR(r1.vel_board_mps[2], 0.0, 1e-12);   // 首帧无差分

    // z: 1.0 → 1.1 ⇒ 板相对相机沿相机 z 前进 +0.1，Δt = 0.05 ⇒ +2.0 m/s
    FusedPose r2 = pipe.process({ makePose(0, 0, 1.1, 100.0) }, 0.05);
    CHECK_NEAR(r2.vel_board_mps[2], 2.0, 1e-9);
    CHECK_NEAR(r2.vel_board_mps[0], 0.0, 1e-9);
    CHECK_NEAR(r2.vel_board_mps[1], 0.0, 1e-9);
}

// 纯转动：相机绕自身转、板在板系中静止 ⇒ 板系差分必须给出零平动速度。
// 这正是旧「相机系对 t 分量差分」会漏掉的转动耦合项（那种做法此时 t 在变、会误报）。
TEST(fusion_pipeline_pure_rotation_no_false_translation)
{
    FilterConfig fc;
    fc.alpha_min = 0.5; fc.alpha_max = 0.5;
    fc.vel_alpha = 1.0;
    fc.ref_area = 1.0;
    fc.reset_n = 1000;
    fc.warmup_n = 3;

    // 板系中相机位置固定 p_true；由 t = −R·p_true 构造位姿，使两帧 p 相同但姿态不同
    // （t 因此不同 —— 旧相机系差分就会误报速度）。
    Vec3d p_true(0.1, -0.2, -1.5);
    auto pose_at = [&](double angle) {
        Mat R; Rodrigues(Vec3d(0, 0, angle), R);
        Mat p = (Mat_<double>(3, 1) << p_true[0], p_true[1], p_true[2]);
        Mat t = -R * p;
        TagPose tp;
        tp.id = 0; tp.area_px = 100.0; tp.rpe = 0.0;
        tp.T_pltf_in_cam = build_4x4_transform(R, t);
        tp.T_tag_in_cam = tp.T_pltf_in_cam.clone();
        return tp;
    };

    FusionPipeline pipe(fc);
    (void)pipe.process({ pose_at(0.0) }, 0.05);
    FusedPose r = pipe.process({ pose_at(0.5) }, 0.05);   // 绕光轴转 ~28.6°
    CHECK(norm(r.vel_board_mps) < 1e-9);
}

// 跨丢失期：速度按**累计真实时间**差分，重捕首帧不能出现尖峰（旧实现按帧数归一）。
TEST(fusion_pipeline_reacquire_velocity_uses_real_dt)
{
    FilterConfig fc;
    fc.alpha_min = 0.5; fc.alpha_max = 0.5;
    fc.vel_alpha = 1.0;
    fc.ref_area = 1.0;
    fc.reset_n = 1000;
    fc.warmup_n = 3;

    FusionPipeline pipe(fc);
    (void)pipe.process({ makePose(0, 0, 1.0, 100.0) }, 0.05);   // init
    (void)pipe.process({ makePose(0, 0, 1.1, 100.0) }, 0.05);   // +0.1/0.05 = +2 m/s

    for (int i = 0; i < 3; ++i) (void)pipe.process({}, 0.05);   // 丢 3 帧

    // 重捕：z 到 1.5 ⇒ 板相对相机前进 0.4。距上一有效量测共 (1+3)*0.05 = 0.2 s。
    // ⇒ v = 0.4/0.2 = +2 m/s（与匀速一致，无尖峰）。
    FusedPose r = pipe.process({ makePose(0, 0, 1.5, 100.0) }, 0.05);
    CHECK(r.valid);
    CHECK(!r.predicted);
    CHECK_NEAR(r.vel_board_mps[2], 2.0, 1e-9);
}

// 创新门：异常跳变（误检/串标签）在滤波与速度更新**之前**被拒，不污染 t_prev/速度；
// 被拒帧走外推（predicted=1 且 gated=1）。
TEST(fusion_pipeline_gate_rejects_outlier_jump)
{
    FilterConfig fc;
    fc.alpha_min = 1.0; fc.alpha_max = 1.0;   // 不平滑：t_prev 即上一量测
    fc.vel_alpha = 1.0;
    fc.ref_area = 1.0;
    fc.reset_n = 1000;
    fc.warmup_n = 3;
    fc.gate_enabled = true;
    fc.gate_slack_m = 0.5; fc.gate_k = 3.0;

    FusionPipeline pipe(fc);
    (void)pipe.process({ makePose(0, 0, 1.0, 100.0) }, 0.05);   // init, t_prev=1.0

    // 2.0 m 跳变：预测 1.0，创新 2.0 > 0.5 ⇒ 拒。返回外推帧，位置不跳。
    FusedPose r = pipe.process({ makePose(0, 0, 3.0, 100.0) }, 0.05);
    CHECK(r.valid);
    CHECK(r.predicted);
    CHECK(r.gated);
    CHECK_NEAR(r.distance, 1.0, 1e-9);   // t_prev 未被污染
}

// 创新门对速度自适应：恒定快速运动（每帧 +0.1 m）不会被误拒。
TEST(fusion_pipeline_gate_passes_legit_fast_motion)
{
    FilterConfig fc;
    fc.alpha_min = 1.0; fc.alpha_max = 1.0;
    fc.vel_alpha = 1.0;
    fc.ref_area = 1.0;
    fc.reset_n = 1000;
    fc.warmup_n = 3;
    fc.gate_enabled = true;

    FusionPipeline pipe(fc);
    (void)pipe.process({ makePose(0, 0, 1.0, 100.0) }, 0.05);   // init
    FusedPose r2 = pipe.process({ makePose(0, 0, 1.1, 100.0) }, 0.05);
    CHECK(!r2.gated);
    CHECK_NEAR(r2.distance, 1.1, 1e-9);
    // 第三帧继续 +0.1：预测 = 1.1 + 2.0×0.05 = 1.2，创新 0 ⇒ 通过。
    FusedPose r3 = pipe.process({ makePose(0, 0, 1.2, 100.0) }, 0.05);
    CHECK(!r3.gated);
    CHECK(!r3.predicted);
    CHECK_NEAR(r3.distance, 1.2, 1e-9);
}

// 重捕准入：长丢失后需连续 reacquire_n 帧通过才恢复（reacquiring 递减到假）。
TEST(fusion_pipeline_reacquire_admission)
{
    FilterConfig fc;
    fc.alpha_min = 1.0; fc.alpha_max = 1.0;
    fc.vel_alpha = 1.0;
    fc.ref_area = 1.0;
    fc.reset_n = 2;        // 丢 2 帧即算长丢失
    fc.warmup_n = 1;
    fc.gate_enabled = true;
    fc.reacquire_n = 3;

    FusionPipeline pipe(fc);
    (void)pipe.process({ makePose(0, 0, 1.0, 100.0) }, 0.05);   // init
    (void)pipe.process({ makePose(0, 0, 1.1, 100.0) }, 0.05);   // v=+2 m/s
    (void)pipe.process({}, 0.05);   // 丢 1
    (void)pipe.process({}, 0.05);   // 丢 2 → lost_count = 2 ≥ reset_n

    FusedPose r1 = pipe.process({ makePose(0, 0, 1.3, 100.0) }, 0.05);   // 准入第 1 帧
    CHECK(r1.valid);
    CHECK(r1.reacquiring);
    FusedPose r2 = pipe.process({ makePose(0, 0, 1.4, 100.0) }, 0.05);
    CHECK(r2.reacquiring);
    FusedPose r3 = pipe.process({ makePose(0, 0, 1.5, 100.0) }, 0.05);
    CHECK(!r3.reacquiring);   // 连续 3 帧通过 ⇒ 准入完成
}

// 位置创新门改在**板系**比较：相机纯转动（p = −Rᵀt 不变）不应误触。
TEST(fusion_gate_board_frame_ignores_pure_rotation)
{
    FilterConfig fc;
    fc.alpha_min = 1.0; fc.alpha_max = 1.0;
    fc.vel_alpha = 1.0;
    fc.ref_area = 1.0;
    fc.reset_n = 1000;
    fc.warmup_n = 3;
    fc.gate_enabled = true;
    fc.gate_slack_m = 0.1;   // 小余量：相机系门此时会因 t 变化(~0.11) 误拒

    Vec3d p_true(0.1, -0.2, -1.5);   // 相机在板系的位置（固定）
    auto pose_at = [&](double ang) {
        Mat R; Rodrigues(Vec3d(0, 0, ang), R);
        Mat p = (Mat_<double>(3, 1) << p_true[0], p_true[1], p_true[2]);
        Mat t = -R * p;              // t = −R·p_true ⇒ p = −Rᵀt = p_true
        TagPose tp; tp.id = 0; tp.area_px = 1000.0; tp.rpe = 0.0;
        tp.T_pltf_in_cam = build_4x4_transform(R, t);
        tp.T_tag_in_cam = tp.T_pltf_in_cam.clone();
        return tp;
    };

    FusionPipeline pipe(fc);
    (void)pipe.process({ pose_at(0.0) }, 0.05);
    FusedPose r = pipe.process({ pose_at(0.5) }, 0.05);
    CHECK(!r.predicted);   // 板系比较下创新≈0，不被门拒
    CHECK(!r.gated);
}

// 长丢失后重捕：即便板已移动 > slack，也**重初始化**采信本帧（不被门永久锁死）。
TEST(fusion_gate_long_loss_reseeds)
{
    FilterConfig fc;
    fc.alpha_min = 0.5; fc.alpha_max = 0.5;
    fc.vel_alpha = 1.0;
    fc.ref_area = 1.0;
    fc.reset_n = 2;
    fc.warmup_n = 1;
    fc.reacquire_n = 3;
    fc.gate_enabled = true;
    fc.gate_slack_m = 0.5;

    FusionPipeline pipe(fc);
    (void)pipe.process({ makePose(0, 0, 1.0, 100.0) }, 0.05);
    (void)pipe.process({ makePose(0, 0, 1.1, 100.0) }, 0.05);
    (void)pipe.process({}, 0.05);   // 丢 1
    (void)pipe.process({}, 0.05);   // 丢 2 → lost_count = 2 ≥ reset_n

    // 重捕：板跳到 3.0（远超上一次 1.1 + slack）；相机系+冻结速度的门此时会永久拒。
    FusedPose r = pipe.process({ makePose(0, 0, 3.0, 100.0) }, 0.05);
    CHECK(r.valid);
    CHECK(!r.predicted);
    CHECK(r.reacquiring);                 // 仍在准入期
    CHECK_NEAR(r.distance, 3.0, 1e-9);    // 重初始化，采信本帧
}

// 准入期内掉一帧：外推帧必须**继承** reacquiring（不能绕过），且准入计数重计。
TEST(fusion_reacquire_dropout_keeps_gate)
{
    FilterConfig fc;
    fc.alpha_min = 1.0; fc.alpha_max = 1.0;
    fc.vel_alpha = 1.0;
    fc.ref_area = 1.0;
    fc.reset_n = 2;
    fc.warmup_n = 1;
    fc.reacquire_n = 3;
    fc.gate_enabled = false;   // 本测试只验准入继承/重计，关掉门

    FusionPipeline pipe(fc);
    (void)pipe.process({ makePose(0, 0, 1.0, 100.0) }, 0.05);
    (void)pipe.process({ makePose(0, 0, 1.1, 100.0) }, 0.05);
    (void)pipe.process({}, 0.05);
    (void)pipe.process({}, 0.05);

    FusedPose r1 = pipe.process({ makePose(0, 0, 1.3, 100.0) }, 0.05);
    CHECK(r1.reacquiring);

    FusedPose loss = pipe.process({}, 0.05);   // 准入期内掉一帧
    CHECK(loss.predicted);
    CHECK(loss.reacquiring);                   // 外推帧继承 → 制导不会放行

    FusedPose r2 = pipe.process({ makePose(0, 0, 1.4, 100.0) }, 0.05);
    CHECK(r2.reacquiring);                     // 计数已重计（未满 n）
}

// 联合解质量拒绝的标记要能透传到滤波输出（供 detection_worker 记 REJ_QUALITY）。
TEST(fusion_quality_reject_propagates)
{
    FilterConfig fc;
    fc.alpha_min = 1.0; fc.alpha_max = 1.0;
    fc.ref_area = 1.0;
    fc.reset_n = 1000;
    fc.warmup_n = 3;

    FusionPipeline pipe(fc);
    (void)pipe.process({ makePose(0, 0, 1.0, 100.0) }, 0.05);   // init

    FusedPose raw;                 // 模拟 fuse_poses_joint 的质量拒绝输出
    raw.valid = false;
    raw.quality_reject = true;
    FusedPose r = pipe.applyFilter(raw, 0.05);
    CHECK(r.quality_reject);       // 经外推/无效路径后仍带标记
}

TEST(fusion_prediction_uses_elapsed_time_and_expires) {
    FilterConfig fc; fc.alpha_min = fc.alpha_max = 1.0;
    fc.vel_alpha = 1.0; fc.gate_enabled = false; fc.reset_n = 100;
    FusionPipeline pipe(fc);
    (void)pipe.process({makePose(0, 0, 1.0, 100)}, 0.05);
    (void)pipe.process({makePose(0, 0, 1.1, 100)}, 0.1); // 1 m/s
    FusedPose a = pipe.process({}, 0.02);
    FusedPose b = pipe.process({}, 0.08);
    CHECK(a.predicted && b.predicted);
    CHECK_NEAR(a.distance, 1.12, 1e-9);
    CHECK_NEAR(b.distance, 1.2, 1e-9);
    FusedPose expired = pipe.process({}, 0.16); // total 260 ms, only 3 drops
    CHECK(!expired.valid && !expired.predicted);
}
