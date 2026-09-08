#pragma once

#include <opencv2/core.hpp>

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

