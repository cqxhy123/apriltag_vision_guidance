#include "types.h"
#include "quaternion.h"
#include "fusion.h"
#include "fusion_pipeline.h"
#include "test_framework.h"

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
    FusedPose r1 = pipe.process({ makePose(0, 0, 1.0, 100.0) });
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

    FusionPipeline pipe(fc);
    (void)pipe.process({ makePose(0, 0, 1.0, 100.0) });   // init at 1.0
    FusedPose r2 = pipe.process({ makePose(0, 0, 3.0, 100.0) });
    CHECK_NEAR(r2.distance, 2.0, 1e-9);   // 0.5*3 + 0.5*1
    FusedPose r3 = pipe.process({ makePose(0, 0, 3.0, 100.0) });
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

    FusionPipeline pipe(fc);
    (void)pipe.process({ makePose(0, 0, 1.0, 100.0) });   // init at 1.0
    (void)pipe.process({ makePose(0, 0, 3.0, 100.0) });   // -> 2.0
    (void)pipe.process({ makePose(0, 0, 3.0, 100.0) });   // -> 2.5 (t_prev)

    // Empty input (no tags detected) -> EWMA extrapolates forward.
    FusedPose l1 = pipe.process({});
    CHECK(l1.predicted);
    CHECK(l1.valid);
    CHECK(l1.distance >= 2.5 - 1e-9);     // extrapolated from t_prev = 2.5

    // The predictor gives up after MAX_PREDICT_FRAMES = 5 consecutive drops:
    // 4 more predictions, then the 6th invalid frame reports invalid.
    FusedPose l;
    for (int i = 0; i < 4; i++) {
        l = pipe.process({});
        CHECK(l.predicted);
    }
    FusedPose gone = pipe.process({});
    CHECK(!gone.valid);
    CHECK(!gone.predicted);
}

// 融合速度的单位是 **m/帧**（相机系），不是 m/s —— 制导侧要除以帧间隔才是
// 速度。这里用 vel_alpha=1.0 关掉平滑，直接验证原始差分与单位。
TEST(fusion_pipeline_velocity_is_per_frame_not_per_second)
{
    FilterConfig fc;
    fc.alpha_min = 0.5; fc.alpha_max = 0.5;
    fc.vel_alpha = 1.0;   // 不平滑 → vel_sm 即原始每帧差分
    fc.ref_area = 1.0;
    fc.reset_n = 1000;
    fc.warmup_n = 3;

    FusionPipeline pipe(fc);
    FusedPose r1 = pipe.process({ makePose(0, 0, 1.0, 100.0) });   // init
    CHECK_NEAR(r1.vel_cam_per_frame[2], 0.0, 1e-12);   // 首帧无差分

    FusedPose r2 = pipe.process({ makePose(0, 0, 1.1, 100.0) });
    CHECK_NEAR(r2.vel_cam_per_frame[2], 0.1, 1e-9);    // 0.1 m / 帧
}

// t_raw_prev 只在有效帧更新，所以跨丢标的差分必须按实际间隔帧数归一，
// 否则重捕首帧的速度会被高估约 (丢失帧数+1) 倍 —— 喂进制导 D 项是一记冲击。
TEST(fusion_pipeline_reacquire_velocity_not_spiked)
{
    FilterConfig fc;
    fc.alpha_min = 0.5; fc.alpha_max = 0.5;
    fc.vel_alpha = 1.0;
    fc.ref_area = 1.0;
    fc.reset_n = 1000;   // 不触发暖启动，确保测的是差分归一而非位置 alpha 渐升
    fc.warmup_n = 3;

    FusionPipeline pipe(fc);
    (void)pipe.process({ makePose(0, 0, 1.0, 100.0) });   // init, t_raw_prev = 1.0
    (void)pipe.process({ makePose(0, 0, 1.1, 100.0) });   // 每帧 +0.1

    for (int i = 0; i < 3; ++i) (void)pipe.process({});   // 丢 3 帧（预测窗口内）

    // 重捕：位置又前进了 0.4 = 4 帧 × 0.1。不归一会得到 0.4（4 倍尖峰）。
    FusedPose r = pipe.process({ makePose(0, 0, 1.5, 100.0) });
    CHECK(r.valid);
    CHECK(!r.predicted);
    CHECK_NEAR(r.vel_cam_per_frame[2], 0.1, 1e-9);
}
