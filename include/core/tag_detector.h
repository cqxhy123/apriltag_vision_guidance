#pragma once

#include "types.h"
#include <map>

extern "C" {
#include "apriltag.h"
#include "tag36h11.h"
}

double compute_tag_area(const apriltag_detection_t* det);

/// Refine tag corners to sub-pixel accuracy using the grayscale image.
/// Modifies det->p[][] in place. No-op if fewer than 4 corners.
void refine_tag_corners(cv::InputArray gray, apriltag_detection_t* det);

bool estimate_tag_pose_epnp(
    const apriltag_detection_t* det,
    double tag_size,
    const cv::Mat& K,
    const cv::Mat& dist,
    cv::Mat& T_tag_in_cam,
    cv::Vec3d& rvec_out,
    cv::Vec3d& tvec_out,
    cv::Mat* R_out = nullptr);

double compute_reprojection_error(
    const apriltag_detection_t* det,
    const cv::Mat& K,
    const cv::Mat& dist,
    const cv::Vec3d& rvec,
    const cv::Vec3d& tvec,
    double tag_size);

/// Process all AprilTag detections: refine corners, estimate poses, check RPE,
/// annotate the display frame, and return valid TagPose results.
/// Extracted from DetectionWorker for testability and separation of concerns.
/// @param detections  zarray from apriltag_detector_detect (coords already in full-frame)
/// @param gray        Full-frame grayscale image (for corner refinement)
/// @param displayFrame BGR frame to annotate in-place (borders, IDs, axes, distances)
/// @param tagConfigs  Known tag layout (ID → config)
/// @param K, D        Camera intrinsics
/// @param maxRpe      Reprojection error threshold (pixels); tags above this are rejected
/// @param rejects     Optional out-param: unknown-ID / RPE-rejected tags (for logging only)
/// @return            Valid TagPose results (RPE within threshold, pose solved)
std::vector<TagPose> estimate_and_annotate_tags(
    zarray_t* detections,
    const cv::Mat& gray,
    cv::Mat& displayFrame,
    const std::map<int, TagConfig>& tagConfigs,
    const cv::Mat& K,
    const cv::Mat& D,
    double maxRpe,
    std::vector<TagReject>* rejects = nullptr);
