#pragma once

#include <opencv2/core.hpp>
#include <cmath>

// ============================================================================
// Coordinate transform helpers
// ============================================================================
//
// ┌─────────────────┐     ┌──────────────────┐     ┌─────────────────┐
// │  Platform frame  │     │   Camera frame    │     │  Body FRD frame  │
// │  (wall/tags)     │     │   (OpenCV)        │     │  (STM32)        │
// ├─────────────────┤     ├──────────────────┤     ├─────────────────┤
// │  X → right       │     │  X → right        │     │  X → forward     │
// │  Y → up          │     │  Y → down         │     │  Y → right       │
// │  Z → toward cam  │     │  Z → forward      │     │  Z → down        │
// ├─────────────────┤     ├──────────────────┤     ├─────────────────┤
// │  tag_config.txt  │     │  solvePnP output   │     │  G/N protocol    │
// │  物理布局         │     │  OpenCV 产物       │     │  STM32飞控       │
// └─────────────────┘     └──────────────────┘     └─────────────────┘
//
//         solvePnP                       axis remap
//   T_pltf_in_cam (4×4)            (cam Z,Y,X) → (body X,Y,Z)
//   platform ──────────→ camera ───────────────────────→ body FRD
//
// Camera mounting assumption (walls in front, camera on aircraft bottom):
//   Camera points forward, mounted upright.
//   body_forward = cam_forward, body_right = cam_right, body_down = cam_down.
//   i.e. body (X,Y,Z) = camera (Z, X, Y).

// ============================================================================
// camera_to_body_frd — permute camera-frame vector to body-FRD vector
// ============================================================================
//  Input:  camera (X=right, Y=down, Z=forward)
//  Output: body   (X=forward, Y=right, Z=down)
//
//  Mapping:
//    body.forward = camera.forward  (body X ← camera Z)
//    body.right   = camera.right    (body Y ← camera X)
//    body.down    = camera.down     (body Z ← camera Y)
inline cv::Vec3d camera_to_body_frd(const cv::Vec3d& cam)
{
    return cv::Vec3d(cam(2), cam(0), cam(1));  // (Z, X, Y)
}

// ============================================================================
// board_relative_yaw_deg — 机体相对标签板的航向角 (°)
// ============================================================================
// 输入 R_pltf_in_cam（T_pltf_in_cam 的旋转部分，板系→相机系）。
// 取相机前向轴 (0,0,1) 变换回板系：n = Rᵀ·(0,0,1)，再由 n 求航向。
// 板系 X=右、Y=上、Z=垂直板面指向相机（见 config/tag_config.txt）。
//   机头正对板心 ⇒ n = (0, 0, −1) ⇒ yaw = 0
//   机头偏向板系 +X（从相机侧的"右"）⇒ n[0] > 0 ⇒ yaw > 0
//
// 为什么不用 rotationMatrixToEulerAngles 的第三个角：那是 ZYX 分解中绕**相机 Z**
// 的转角，而相机 Z = 前向（光学轴）—— 绕它转是**横滚**，不是偏航。相机系与机体
// FRD 的轴对应是 相机X=机体Y、相机Y=机体Z、相机Z=机体X，故相机系 ZYX 的三个角
// 依次是 俯仰/偏航/横滚；第三个角喂进偏航通道是错的。
//
// 只用机头指向、不含绕机头自转，这正是航向角该有的性质。
inline double board_relative_yaw_deg(const cv::Mat& R_pltf_in_cam)
{
    cv::Mat Rt = R_pltf_in_cam.t();                       // 相机→板
    cv::Mat fwd = (cv::Mat_<double>(3, 1) << 0.0, 0.0, 1.0);
    cv::Mat n = Rt * fwd;                                 // 相机前向轴 in 板系, 3×1
    return std::atan2(n.at<double>(0), -n.at<double>(2)) * 180.0 / CV_PI;
}
