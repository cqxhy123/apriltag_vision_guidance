#include "fusion.h"

using namespace cv;
using namespace std;

FusedPose fuse_poses(const vector<TagPose>& poses)
{
    FusedPose result;
    result.valid = false;
    result.tag_count = 0;
    result.total_area = 0.0;
    if (poses.empty()) return result;

    vector<Vec4d>  quats;
    vector<Vec3d>  trans;
    vector<double> areas;

    for (const auto& p : poses) {
        Mat R, t;
        decompose_4x4(p.T_pltf_in_cam, R, t);
        Mat R_inv = R.t();
        quats.push_back(mat_to_quat(R_inv));
        trans.push_back(Vec3d(t.at<double>(0), t.at<double>(1), t.at<double>(2)));
        areas.push_back(p.area_px);
    }

    // ====================================================================
    // Robust outlier rejection (median + MAD on translation norms)
    // Only activates when >= 3 tags to avoid over-filtering
    // ====================================================================
    vector<size_t> inliers;
    if (trans.size() >= 3) {
        vector<double> norms;
        for (size_t i = 0; i < trans.size(); i++)
            norms.push_back(norm(trans[i]));

        // Median of norms
        vector<double> norms_sorted = norms;
        sort(norms_sorted.begin(), norms_sorted.end());
        double med_norm = norms_sorted[norms_sorted.size() / 2];

        // MAD (median absolute deviation)
        vector<double> abs_devs;
        for (double d : norms)
            abs_devs.push_back(fabs(d - med_norm));
        sort(abs_devs.begin(), abs_devs.end());
        double mad = abs_devs[abs_devs.size() / 2];
        double mad_scaled = 1.4826 * mad; // scale to ~stddev for normal dist

        // Adaptive threshold: 15% of median distance + 3*MAD scaled
        double thresh = max(med_norm * 0.15, med_norm * 0.2 + mad_scaled * 3.0);

        for (size_t i = 0; i < trans.size(); i++) {
            if (fabs(norms[i] - med_norm) <= thresh)
                inliers.push_back(i);
        }

        // Fallback: if rejection removed too many, keep all
        if (inliers.size() < 2) {
            inliers.clear();
            for (size_t i = 0; i < trans.size(); i++)
                inliers.push_back(i);
        }
    } else {
        for (size_t i = 0; i < trans.size(); i++)
            inliers.push_back(i);
    }

    double total_area = 0.0;
    for (size_t idx : inliers) total_area += areas[idx];
    result.total_area = total_area;
    result.tag_count = (int)inliers.size();

    if (total_area <= 0.0) {
        result.valid = false;
        return result;
    }

    Vec3d t_fused(0, 0, 0);
    for (size_t idx : inliers) {
        double w = areas[idx] / total_area;
        t_fused += w * trans[idx];
    }

    vector<Vec4d>  inlier_quats;
    vector<double> inlier_areas;
    for (size_t idx : inliers) {
        inlier_quats.push_back(quats[idx]);
        inlier_areas.push_back(areas[idx] / total_area);
    }
    Vec4d q_avg = quat_weighted_average(inlier_quats, inlier_areas);

    Vec4d q_pltf(q_avg[0], -q_avg[1], -q_avg[2], -q_avg[3]);
    Mat R_fused = quat_to_mat(q_pltf);
    Mat t_mat = (Mat_<double>(3, 1) << t_fused[0], t_fused[1], t_fused[2]);
    result.T_pltf_in_cam = build_4x4_transform(R_fused, t_mat);
    result.distance = t_fused[2];  // camera Z = perpendicular distance to wall
    result.valid = true;
    return result;
}

static const int MAX_PREDICT_FRAMES = 5;

FusedPose EwmaFilter::apply(const FusedPose& cur)
{
    if (!cur.valid) {
        lost_count++;
        // Motion prediction during short dropouts
        if (initialized && predict_count < MAX_PREDICT_FRAMES) {
            predict_count++;
            Vec3d t_pred = t_prev + t_delta * (double)predict_count;
            Mat Rf = quat_to_mat(q_prev);
            Mat tf = (Mat_<double>(3,1) << t_pred[0], t_pred[1], t_pred[2]);
            FusedPose out;
            out.T_pltf_in_cam = build_4x4_transform(Rf, tf);
            out.distance = t_pred[2];
            out.total_area = 0.0;
            out.tag_count = 0;
            out.valid = true;
            out.predicted = true;
            out.vel_cam_per_frame = vel_sm;   // 外推期间速度冻结，如实上报
            return out;
        }
        return cur;
    }

    predict_count = 0;
    // t_raw_prev 只在有效帧更新（见文件末尾），所以跨丢标的差分必须按实际间隔
    // 帧数归一，否则重捕首帧的速度会被高估约 (丢失帧数+1) 倍 —— 喂进制导 D 项
    // 就是一记冲击。这里在 lost_count 被清零前先把它取出来。
    const int elapsed_frames = lost_count + 1;

    if (!initialized) {
        Mat Rc, tc;
        decompose_4x4(cur.T_pltf_in_cam, Rc, tc);
        t_prev     = Vec3d(tc.at<double>(0), tc.at<double>(1), tc.at<double>(2));
        t_raw_prev = t_prev;
        q_prev     = mat_to_quat(Rc);
        t_delta    = Vec3d(0, 0, 0);
        vel_sm     = Vec3d(0, 0, 0);
        initialized = true;
        lost_count  = 0;
        return cur;
    }

    if (lost_count >= fc.reset_n)
        warmup = fc.warmup_n;
    lost_count = 0;

    double conf = cur.total_area / fc.ref_area;
    if (conf > 1.0) conf = 1.0;
    double alpha = fc.alpha_min + (fc.alpha_max - fc.alpha_min) * conf;

    if (warmup > 0) {
        double ramp = (double)(fc.warmup_n - warmup + 1) / fc.warmup_n;
        alpha *= ramp;
        warmup--;
    }

    Mat Rc, tc;
    decompose_4x4(cur.T_pltf_in_cam, Rc, tc);
    Vec3d t_cur(tc.at<double>(0), tc.at<double>(1), tc.at<double>(2));
    Vec4d q_cur = mat_to_quat(Rc);

    Vec3d t_sm = alpha * t_cur + (1.0 - alpha) * t_prev;
    Vec4d q_sm = quat_slerp(q_prev, q_cur, alpha);

    // Velocity: difference RAW positions first, then smooth separately.
    // Doing it this way avoids the double-lag caused by differencing
    // two already-smoothed positions (which acts as an implicit 2nd low-pass).
    const double alpha_vel = fc.vel_alpha;
    Vec3d vel_inst = (t_cur - t_raw_prev) / (double)elapsed_frames;  // 相机系, m/帧
    vel_sm  = alpha_vel * vel_inst + (1.0 - alpha_vel) * vel_sm;
    t_delta = vel_sm;                           // 丢失外推的每帧位移增量

    t_prev     = t_sm;
    t_raw_prev = t_cur;
    q_prev     = q_sm;

    Mat Rf = quat_to_mat(q_sm);
    Mat tf = (Mat_<double>(3,1) << t_sm[0], t_sm[1], t_sm[2]);
    FusedPose out;
    out.T_pltf_in_cam = build_4x4_transform(Rf, tf);
    out.distance = t_sm[2]; // perpendicular wall distance
    out.total_area = cur.total_area;
    out.tag_count = cur.tag_count;
    out.valid = true;
    out.predicted = false;
    out.vel_cam_per_frame = vel_sm;
    return out;
}
