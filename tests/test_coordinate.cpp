#include "coordinate.h"
#include "quaternion.h"
#include "test_framework.h"

#include <opencv2/core.hpp>
#include <cmath>

namespace {

// 标称姿态：机头正对板心、机体水平、相机正朝板面。
// 板系 X=右 Y=上 Z=指向相机；相机系 X=右 Y=下 Z=前。
// 故 板系X→相机X、板系Y→相机−Y、板系Z→相机−Z，即 diag(1,−1,−1)（det=+1）。
cv::Mat nominalR()
{
    return (cv::Mat_<double>(3, 3) <<
        1, 0,  0,
        0, -1, 0,
        0, 0, -1);
}

// 绕板系 Y 轴（世界"上"轴）的旋转 —— 用来构造纯航向变化。
cv::Mat rotY(double deg)
{
    const double r = deg * CV_PI / 180.0;
    return (cv::Mat_<double>(3, 3) <<
         std::cos(r), 0, std::sin(r),
        0,           1, 0,
        -std::sin(r), 0, std::cos(r));
}

// 绕相机 Z 轴（光学轴 = 机体前向）的旋转 —— 用来构造纯横滚。
cv::Mat rotZ(double deg)
{
    const double r = deg * CV_PI / 180.0;
    return (cv::Mat_<double>(3, 3) <<
         std::cos(r), -std::sin(r), 0,
        std::sin(r),  std::cos(r), 0,
        0,            0,           1);
}

// v_B = M · v_C 的置换矩阵：逐列取相机基向量置换后的结果。
cv::Mat cameraToBodyMatrix()
{
    cv::Mat M(3, 3, CV_64F);
    for (int j = 0; j < 3; j++) {
        cv::Vec3d e(0.0, 0.0, 0.0);
        e[j] = 1.0;
        cv::Vec3d b = camera_to_body_frd(e);
        for (int i = 0; i < 3; i++) M.at<double>(i, j) = b[i];
    }
    return M;
}

} // namespace

// ─── 轴置换 ─────────────────────────────────────────────────────────────

TEST(camera_to_body_frd_permutation)
{
    // 相机 (X右, Y下, Z前) → 机体 FRD (X前, Y右, Z下) = (Z, X, Y)
    cv::Vec3d body = camera_to_body_frd(cv::Vec3d(1.0, 2.0, 3.0));
    CHECK_NEAR(body(0), 3.0, 1e-12);   // 前 ← 相机 Z
    CHECK_NEAR(body(1), 1.0, 1e-12);   // 右 ← 相机 X
    CHECK_NEAR(body(2), 2.0, 1e-12);   // 下 ← 相机 Y
}

// ─── 航向角 ─────────────────────────────────────────────────────────────

TEST(board_yaw_nominal_is_zero)
{
    // 机头正对板心 ⇒ 航向 0
    CHECK_NEAR(board_relative_yaw_deg(nominalR()), 0.0, 1e-9);
}

TEST(board_yaw_follows_pure_yaw_rotation)
{
    // R = R_nom · Rot_y(δ) 表示机体绕世界竖直轴转 δ。
    // 期望：算出的航向正好就是 δ（正 = 机头偏向板系 +X，即从相机侧看的右）。
    const cv::Mat Rnom = nominalR();
    for (double d : {-30.0, -7.5, 0.0, 7.5, 30.0, 90.0}) {
        double yaw = board_relative_yaw_deg(Rnom * rotY(d));
        CHECK_NEAR(yaw, d, 1e-6);
    }
}

// 这条是这套几何的核心断言：**纯横滚不改变航向，却会让 euler_deg[2] 变化**。
// 相机 Z 就是光学轴 = 机体前向，绕它转是横滚；rotationMatrixToEulerAngles 的
// ZYX 第三个角正是绕 Z 的转角，所以它是"横滚"而非"偏航"。旧代码把 euler_deg[2]
// 喂进偏航通道就是踩了这个坑。
TEST(board_yaw_ignores_pure_roll_which_moves_euler_z)
{
    const cv::Mat Rnom = nominalR();
    const double roll = 20.0;

    cv::Mat R = rotZ(roll) * Rnom;   // 绕机体前向滚 20°

    // 航向不受绕前向轴的转动影响
    CHECK_NEAR(board_relative_yaw_deg(R), 0.0, 1e-9);

    // 而相机系欧拉的第三个角恰好跟着横滚走 —— 正是被误当航向用的那个
    cv::Vec3d eu = rotationMatrixToEulerAngles(R);
    CHECK_NEAR(eu[2] * 180.0 / CV_PI, roll, 1e-6);
}

// 反向对照：纯航向变化几乎不动 euler_deg[2]，却在 board_relative_yaw_deg 上
// 完整呈现。两个量的响应是正交的，谁是谁一目了然。
TEST(board_yaw_moves_but_euler_z_does_not)
{
    cv::Mat R = nominalR() * rotY(15.0);

    CHECK_NEAR(board_relative_yaw_deg(R), 15.0, 1e-6);

    cv::Vec3d eu = rotationMatrixToEulerAngles(R);
    CHECK_NEAR(eu[2] * 180.0 / CV_PI, 0.0, 1e-9);
}

TEST(board_yaw_wraps_across_180)
{
    // 跨 ±180° 必须连续，不能甩飞（用 atan2 的好处）
    CHECK_NEAR(board_relative_yaw_deg(nominalR() * rotY(179.0)), 179.0, 1e-6);
    CHECK_NEAR(board_relative_yaw_deg(nominalR() * rotY(-179.0)), -179.0, 1e-6);
}

// 锁死 PC 与 FC 双方共同依赖的那条换算：PC 下发的 px/py/pz 是"板心在机体系"，
// FC 侧要还原"机体在板系"必须用 **−R_bw · p**（右乘、带负号，见 vision_protocol.h）。
// 这条几何一旦两边理解不一致，定点位置环就会往反方向推。
TEST(board_frame_position_roundtrip)
{
    const cv::Mat M    = cameraToBodyMatrix();   // v_B = M·v_C
    const cv::Mat R_pc = nominalR();             // 板→相机（标称：机头对板、水平）
    const cv::Mat R_bw = (M * R_pc).t();         // 机体→板  R_PB = (M·R_PC)ᵀ

    // 相机系里板心在正前方 1.5m ⇒ 机体系 (1.5, 0, 0) —— 就是 PoseFeedback 的 px
    cv::Vec3d t_b = camera_to_body_frd(cv::Vec3d(0.0, 0.0, 1.5));
    CHECK_NEAR(t_b[0], 1.5, 1e-12);
    CHECK_NEAR(t_b[1], 0.0, 1e-12);
    CHECK_NEAR(t_b[2], 0.0, 1e-12);

    // FC 侧换算：机体在板系的坐标 = −R_bw · p_board_in_body
    cv::Mat p = R_bw * (cv::Mat_<double>(3, 1) << t_b[0], t_b[1], t_b[2]);
    CHECK_NEAR(-p.at<double>(0), 0.0, 1e-12);
    CHECK_NEAR(-p.at<double>(1), 0.0, 1e-12);
    CHECK_NEAR(-p.at<double>(2), 1.5, 1e-12);   // 板系 +Z：由板面指向机体

    // 同一位姿下航向为 0，与 board_relative_yaw_deg 自洽
    CHECK_NEAR(board_relative_yaw_deg(R_pc), 0.0, 1e-9);

    // 反过来若误用转置（R_bwᵀ）或漏掉负号，结果就不是 (0,0,1.5) —— 这里显式
    // 断言一下错误形式确实不同，免得日后有人"顺手简化"成转置。
    cv::Mat wrong = R_bw.t() * (cv::Mat_<double>(3, 1) << t_b[0], t_b[1], t_b[2]);
    CHECK_NEAR(-wrong.at<double>(1), -1.5, 1e-12);   // 跑到板系 −Y 去了，不是 +Z
}
