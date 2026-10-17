#pragma once
#include "vision_protocol.h"
#include "types.h"
#include "coordinate.h"
#include "quaternion.h"

// 测量与制导准入分开：不因最低制导标签数而隐藏真实观测。
inline VisionPacket make_vision_measurement(const FusedPose& f) {
    VisionPacket p;
    if (f.predicted) p.status |= VS_PREDICTED;
    if (f.reacquiring) p.status |= VS_REACQUIRING;
    if (f.gated) p.status |= VS_GATED;
    if (f.quality_reject) p.status |= VS_QUALITY_REJECT;
    if (!f.valid || !f.has_raw || f.predicted || f.gated || f.quality_reject) return p;
    for(double v:f.raw_t.val) if(!std::isfinite(v)) return p;
    double norm=0;
    for(double v:f.raw_q.val) { if(!std::isfinite(v)) return p; norm+=v*v; }
    if(norm<1e-12 || !std::isfinite(norm)) return p;
    const cv::Mat R=quat_to_mat(f.raw_q/std::sqrt(norm));
    const cv::Mat W=(cv::Mat_<double>(3,3)<<0,0,-1, 1,0,0, 0,-1,0);
    const cv::Mat M=(cv::Mat_<double>(3,3)<<0,0,1, 1,0,0, 0,1,0);
    cv::Vec3d t=camera_to_body_frd(f.raw_t);
    cv::Vec4d q=mat_to_quat(W*R.t()*M.t());
    for(int i=0;i<3;++i) p.position[i]=float(t[i]);
    for(int i=0;i<4;++i) p.attitude[i]=float(q[i]);
    p.status |= VS_POSITION|VS_ATTITUDE;
    if(f.velocity_valid) {
        // 已有速度是“板相对相机”在P系，取反后转W才是光心运动速度。
        p.velocity[0]=float(f.vel_board_mps[2]);
        p.velocity[1]=float(-f.vel_board_mps[0]);
        p.velocity[2]=float(f.vel_board_mps[1]);
        p.status |= VS_VELOCITY;
    }
    sanitize_vision_packet(p);
    return p;
}
