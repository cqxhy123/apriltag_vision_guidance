#include "fusion.h"

#include <opencv2/calib3d.hpp>
#include <algorithm>
#include <cmath>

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

    // 滤波前（IPPE+融合）位姿，供日志记录：raw_t/raw_q 即本函数输出。
    result.raw_t = t_fused;
    result.raw_q = q_pltf;
    result.has_raw = true;

    // 被 MAD 剔除的标签 id（供日志标 status=3）。<3 标签时 inliers 含全部 ⇒ 空。
    if (trans.size() >= 3) {
        for (size_t i = 0; i < poses.size(); i++) {
            if (std::find(inliers.begin(), inliers.end(), i) == inliers.end())
                result.rejected_ids.push_back(poses[i].id);
        }
    }
    return result;
}

static const int MAX_PREDICT_FRAMES = 5;
static const double MAX_PREDICT_SECONDS = 0.25;

FusedPose EwmaFilter::apply(const FusedPose& cur, double dt_s)
{
    if (dt_s <= 0.0) dt_s = 1e-3;   // 防 0 除（调用方已钳位，这里兜底）
    dt_accum += dt_s;               // 每帧都累加，跨丢失期自动增长

    // ── 解出本帧量测；有效则先过创新门 ────────────────────────────────────
    bool accept = cur.valid;
    Mat Rc, tc;
    Vec3d t_cur(0, 0, 0), p_board(0, 0, 0);
    Vec4d q_cur(1, 0, 0, 0);

    if (accept) {
        decompose_4x4(cur.T_pltf_in_cam, Rc, tc);
        t_cur = Vec3d(tc.at<double>(0), tc.at<double>(1), tc.at<double>(2));
        q_cur = mat_to_quat(Rc);
        // 「相机在板系中的位置」p = −Rᵀt（R,t 把平台→相机）。
        Mat Rct = Rc.t();
        Mat pc = -Rct * tc;
        p_board = Vec3d(pc.at<double>(0), pc.at<double>(1), pc.at<double>(2));

        if (!initialized) {
            t_prev       = t_cur;
            q_prev       = q_cur;
            p_board_prev = p_board;
            vel_board_sm = Vec3d(0, 0, 0);
            vel_cam_sm   = Vec3d(0, 0, 0);
            predict_elapsed_s = 0.0;
            initialized  = true;
            lost_count   = 0;
            dt_accum     = 0.0;
            reacquire_count = fc.reacquire_n;   // 首次锁定即刻可用，不设准入
            return cur;
        }

        // ── 长丢失后重捕：**重新初始化**滤波状态（不做跨丢失差分/创新门）──────
        // 否则 vel 若≈0，阈值退化为常数 slack；板已移动 >slack 时创新门会**永久
        // 拒绝**重捕（拒了就不更新任何状态，vel 仍 0）。重捕准入（reacquiring）随后
        // 会挡制导 n 帧，所以这里整体采信本帧量测是安全的。
        if (lost_count >= fc.reset_n) {
            t_prev = t_cur; q_prev = q_cur; p_board_prev = p_board;
            vel_board_sm = Vec3d(0, 0, 0); vel_cam_sm = Vec3d(0, 0, 0); predict_elapsed_s = 0.0;
            warmup = fc.warmup_n;
            lost_count = 0; dt_accum = 0.0; predict_count = 0;
            reacquire_count = 1;                 // 本帧 = 准入第 1 帧
            FusedPose out = cur;                // 直接采用本体量测（raw_* 已在 cur）
            out.reacquiring = (reacquire_count < fc.reacquire_n);
            out.warmup = warmup;
            out.lost_count = 0;
            return out;
        }

        // ── 跨帧位置创新门（第一批 C）：在**板系**比较 ───────────────────────
        // 板系是固定参考系：相机纯转动不动 p，不会像相机系那样被转动误触。
        // 预测 p = 上一位置 + (dp/dt)·Δt，而 dp/dt = −vel_board（p = 相机在板系位置，
        // vel_board = 平台相对相机速度 = −dp/dt）。
        if (fc.gate_enabled) {
            const double dt_gap = (dt_accum > 1e-6) ? dt_accum : dt_s;
            const Vec3d  pred   = p_board_prev - vel_board_sm * dt_gap;
            const double innov  = norm(p_board - pred);
            const double thresh = fc.gate_slack_m + fc.gate_k * norm(vel_board_sm) * dt_gap;
            if (innov > thresh) accept = false;   // 不更新位置/速度/基准
        }
    }

    // ── 丢失 或 被门拒：走短时外推（≤ MAX_PREDICT_FRAMES）────────────────
    if (!accept) {
        lost_count++;
        predict_elapsed_s += dt_s;
        // 准入期内掉一帧就不算「连续通过」：重计准入（已完全准入则不动）。
        if (reacquire_count < fc.reacquire_n) reacquire_count = 0;
        const bool reacq = (reacquire_count < fc.reacquire_n);
        if (initialized && predict_count < MAX_PREDICT_FRAMES &&
            predict_elapsed_s <= MAX_PREDICT_SECONDS + 1e-9) {
            predict_count++;
            Vec3d t_pred = t_prev + vel_cam_sm * predict_elapsed_s;
            Mat Rf = quat_to_mat(q_prev);
            Mat tf = (Mat_<double>(3,1) << t_pred[0], t_pred[1], t_pred[2]);
            FusedPose out;
            out.T_pltf_in_cam = build_4x4_transform(Rf, tf);
            out.distance = t_pred[2];
            out.total_area = 0.0;
            out.tag_count = 0;
            out.valid = true;
            out.predicted = true;
            out.vel_board_mps = vel_board_sm;   // 外推期间速度冻结，如实上报
            out.gated = cur.valid;              // 本帧量测是「有效但被门拒」
            out.warmup = warmup;
            out.lost_count = lost_count;
            out.reacquiring = reacq;            // 外推帧**继承**准入状态（不能绕过）
            out.quality_reject = cur.quality_reject;   // 联合质量拒绝原因透传到输出（日志用）
            // 被拒的**原始量测**照记进日志（供复盘"测得什么、为何被拒"）。
            out.has_raw = cur.has_raw;
            out.raw_t   = cur.raw_t;
            out.raw_q   = cur.raw_q;
            return out;
        }
        if (!cur.valid) { FusedPose o = cur; o.reacquiring = reacq; return o; }   // 真丢失
        // 被门拒且外推也用尽：报无效 —— 绝不能把被拒的量测当有效返回。
        FusedPose inv;
        inv.valid = false;
        inv.gated = true;
        inv.warmup = warmup;
        inv.lost_count = lost_count;
        inv.reacquiring = reacq;
        inv.quality_reject = cur.quality_reject;
        inv.has_raw = cur.has_raw;
        inv.raw_t   = cur.raw_t;
        inv.raw_q   = cur.raw_q;
        return inv;
    }

    // ── 正常接受 ─────────────────────────────────────────────────────────
    predict_count = 0;
    predict_elapsed_s = 0.0;

    // 速度用**相邻有效量测间的累计真实时间**差分：dt_accum 只在有效帧清零。
    const double dt_gap = (dt_accum > 1e-6) ? dt_accum : dt_s;
    dt_accum = 0.0;

    // 长丢失后的重捕已在上面 re-seed 分支处理；此处只剩短丢失/正常帧。
    lost_count = 0;
    reacquire_count++;

    double conf = cur.total_area / fc.ref_area;
    if (conf > 1.0) conf = 1.0;
    double alpha = fc.alpha_min + (fc.alpha_max - fc.alpha_min) * conf;

    if (warmup > 0) {
        double ramp = (double)(fc.warmup_n - warmup + 1) / fc.warmup_n;
        alpha *= ramp;
        warmup--;
    }

    Vec3d t_sm = alpha * t_cur + (1.0 - alpha) * t_prev;
    Vec4d q_sm = quat_slerp(q_prev, q_cur, alpha);

    // 板系差分得平动速度（m/s）。p = −Rᵀt 是「**相机**在板系的位置」，故
    // 「**平台相对相机**的速度」= −dp/dt，即 (p_prev − p_cur)/Δt。
    // 对**原始**位置差分（当前量测 vs 上一有效量测），再单独平滑 —— 避免对已
    // 平滑位置差分造成双重滞后。
    Vec3d vel_inst = (p_board_prev - p_board) / dt_gap;
    const double alpha_vel = fc.vel_alpha;
    vel_board_sm = alpha_vel * vel_inst + (1.0 - alpha_vel) * vel_board_sm;
    p_board_prev = p_board;

    // 外推速度转到最后有效相机姿态；丢失分支按真实累计时间推进，250ms 后停止。
    Mat vcm = Rc * (Mat_<double>(3,1) << vel_board_sm[0], vel_board_sm[1], vel_board_sm[2]);
    vel_cam_sm = Vec3d(vcm.at<double>(0), vcm.at<double>(1), vcm.at<double>(2));

    t_prev = t_sm;
    q_prev = q_sm;

    Mat Rf = quat_to_mat(q_sm);
    Mat tf = (Mat_<double>(3,1) << t_sm[0], t_sm[1], t_sm[2]);
    FusedPose out;
    out.T_pltf_in_cam = build_4x4_transform(Rf, tf);
    out.distance = t_sm[2]; // 板中心沿相机光轴的深度，不是到板面的垂直距离
    out.total_area = cur.total_area;
    out.tag_count = cur.tag_count;
    out.valid = true;
    out.predicted = false;
    out.vel_board_mps = vel_board_sm;
    out.velocity_valid = true;
    // 滤波前位姿（本轮真实量测）与被 MAD 剔除的标签，供逐帧日志记录。
    out.raw_t = t_cur;
    out.raw_q = q_cur;
    out.has_raw = true;
    out.rejected_ids = cur.rejected_ids;
    out.warmup = warmup;       // 递减后的剩余渐升帧数
    out.lost_count = 0;
    // 重捕准入：长丢失后需连续 reacquire_n 帧通过创新门才恢复制导。
    out.reacquiring = (reacquire_count < fc.reacquire_n);
    return out;
}

// ────────────────────────────────────────────────────────────────────────────
// 联合角点 PnP（第二批）
// ────────────────────────────────────────────────────────────────────────────

namespace {

// 两旋转矩阵的夹角 (°)：R = R1·R2ᵀ，由 trace 反算。
double rotation_angle_deg(const Mat& R1, const Mat& R2)
{
    Mat R = R1 * R2.t();
    double tr = R.at<double>(0, 0) + R.at<double>(1, 1) + R.at<double>(2, 2);
    double c = (tr - 1.0) * 0.5;
    c = std::min(1.0, std::max(-1.0, c));
    return std::acos(c) * 180.0 / CV_PI;
}

// 某标签的平台系 4 角点：tag 系角点 (∓h,∓h,0) 经 **T_tag_in_platform**（tag→平台，
// = T_platform_in_tag 的逆）变换。顺序与 AprilTag det->p / TagPose::corners 一致。
std::vector<Point3f> tag_corners_platform(const TagConfig& cfg)
{
    const float h = (float)(cfg.tag_size * 0.5);
    const float tag_xy[4][2] = {{-h,-h},{h,-h},{h,h},{-h,h}};
    Mat T_tag_in_platform = inv_4x4(cfg.T_platform_in_tag);
    std::vector<Point3f> out;
    out.reserve(4);
    for (int j = 0; j < 4; j++) {
        Mat v = (Mat_<double>(4, 1) << tag_xy[j][0], tag_xy[j][1], 0.0, 1.0);
        Mat w = T_tag_in_platform * v;
        out.emplace_back((float)w.at<double>(0), (float)w.at<double>(1), (float)w.at<double>(2));
    }
    return out;
}

// 用平台位姿 (R,t) 投影平台系 4 角点，与实测角点比，返回 RMS 残差 (px)。
double reproj_rms(const Mat& R, const Mat& t, const std::vector<Point3f>& obj,
                  const float corners[8], const Mat& K, const Mat& D)
{
    std::vector<Point2f> img;
    projectPoints(obj, R, t, K, D, img);   // rvec 可为 3x3 旋转矩阵
    double s = 0.0;
    for (int j = 0; j < 4 && j < (int)img.size(); j++) {
        double dx = img[j].x - corners[2 * j];
        double dy = img[j].y - corners[2 * j + 1];
        s += dx * dx + dy * dy;
    }
    return std::sqrt(s / 4.0);
}

} // namespace

FusedPose fuse_poses_joint(const std::vector<TagPose>& poses,
                           const std::map<int, TagConfig>& tagConfigs,
                           const Mat& K, const Mat& D,
                           const Vec4d& prev_q, bool have_prev,
                           const FilterConfig& fc)
{
    FusedPose result;
    result.valid = false;

    // 只保留已知标签（未知标签无 T_platform_in_tag，不参与联合解）。
    struct Item { const TagPose* tp; std::vector<Point3f> obj; };
    std::vector<Item> items;
    for (const auto& tp : poses) {
        auto it = tagConfigs.find(tp.id);
        if (it == tagConfigs.end()) continue;
        Item item{ &tp, tag_corners_platform(it->second) };
        if (item.obj.size() == 4) items.push_back(std::move(item));
    }
    if (items.size() < 2) return result;   // 单标签：交给调用方回退

    std::vector<int> inliers;
    inliers.reserve(items.size());
    for (size_t i = 0; i < items.size(); i++) inliers.push_back((int)i);

    Mat best_R, best_t;
    bool solved = false;

    for (int iter = 0; iter < 3; iter++) {
        std::vector<Point3f> objAll;
        std::vector<Point2f> imgAll;
        for (int idx : inliers) {
            const Item& it = items[(size_t)idx];
            for (int j = 0; j < 4; j++) {
                objAll.push_back(it.obj[j]);
                imgAll.emplace_back(it.tp->corners[2 * j], it.tp->corners[2 * j + 1]);
            }
        }
        if (objAll.size() < 8) return result;   // <2 标签

        std::vector<Mat> rvecs, tvecs;
        std::vector<double> reprojErrs;
        int n = solvePnPGeneric(objAll, imgAll, K, D, rvecs, tvecs, false,
                                SOLVEPNP_IPPE, noArray(), noArray(), reprojErrs);
        if (n <= 0) return result;

        Mat Rprev;
        if (have_prev) Rprev = quat_to_mat(prev_q);

        struct Cand { Mat R, t; double err, ang; };
        std::vector<Cand> cands;
        for (size_t c = 0; c < rvecs.size(); c++) {
            Cand cd;
            Rodrigues(rvecs[c], cd.R);
            cd.t = tvecs[c];
            cd.err = (c < reprojErrs.size()) ? reprojErrs[c] : 0.0;
            cd.ang = have_prev ? rotation_angle_deg(cd.R, Rprev) : 0.0;
            cands.push_back(cd);
        }

        // 选解：重投影误差最小；误差接近（≤eps）时取与上帧 R 最近。
        int sel = 0;
        for (size_t c = 1; c < cands.size(); c++)
            if (cands[c].err < cands[sel].err) sel = (int)c;
        if (have_prev) {
            int bestTemporal = sel; double bestAng = cands[sel].ang;
            for (size_t c = 0; c < cands.size(); c++)
                if (std::fabs(cands[c].err - cands[sel].err) <= fc.joint_solve_eps_px &&
                    cands[c].ang < bestAng) { bestAng = cands[c].ang; bestTemporal = (int)c; }
            sel = bestTemporal;
        }

        // 旋转一致性门：选定解与上帧夹角超阈 → 在**几何可比**（误差≤eps）的候选里另选
        // **夹角也合格**者；若无合格者 → 本帧**质量拒绝**（量测存在但不可信）——交给调用方
        // 按丢失处理，**不得回退**旧融合，否则正是这个异常量测会重新进管线。
        if (have_prev && cands[sel].ang > fc.r_jump_max_deg) {
            int alt = -1; double altAng = 1e9;
            for (size_t c = 0; c < cands.size(); c++) {
                if (std::fabs(cands[c].err - cands[sel].err) <= fc.joint_solve_eps_px &&
                    cands[c].ang <= fc.r_jump_max_deg && cands[c].ang < altAng) {
                    altAng = cands[c].ang; alt = (int)c;
                }
            }
            if (alt < 0) {
                // 质量拒绝：仍把**被拒的候选位姿**记进 raw_*，供日志复盘"测得什么、为何拒"。
                const Cand& c = cands[sel];
                result.raw_t = Vec3d(c.t.at<double>(0), c.t.at<double>(1), c.t.at<double>(2));
                result.raw_q = mat_to_quat(c.R);
                result.has_raw = true;
                result.quality_reject = true;
                return result;
            }
            sel = alt;
        }
        best_R = cands[sel].R;
        best_t = cands[sel].t;
        solved = true;

        // 残差剔离群：<3 标签无交叉校验，直接收敛。
        if (inliers.size() < 3 || iter == 2) break;

        std::vector<double> res;
        res.reserve(inliers.size());
        for (int idx : inliers)
            res.push_back(reproj_rms(best_R, best_t, items[(size_t)idx].obj,
                                     items[(size_t)idx].tp->corners, K, D));

        std::vector<double> sorted = res;
        std::sort(sorted.begin(), sorted.end());
        double med = sorted[sorted.size() / 2];
        std::vector<double> dev;
        dev.reserve(res.size());
        for (double r : res) dev.push_back(std::fabs(r - med));
        std::sort(dev.begin(), dev.end());
        double mad = 1.4826 * dev[dev.size() / 2];
        // 标准鲁棒门：残差 > med + 3σ̂ 判离群（σ̂ = 1.4826·MAD）。
        // med*2 那类更松的门在只有 3~4 个标签时会让离群标签漏网（拟合被它带偏后
        // 各标签残差趋于接近，MAD 分辨不出）。地板 1px 防中线附近过剔。
        double thresh = std::max(med + 3.0 * mad, 1.0);

        std::vector<int> keep, dropped;
        for (size_t k = 0; k < res.size(); k++) {
            if (res[k] <= thresh) keep.push_back(inliers[k]);
            else                  dropped.push_back(inliers[k]);
        }
        if (dropped.empty() || keep.size() < 2) break;   // 无可剔 → 收敛
        for (int idx : dropped) result.rejected_ids.push_back(items[(size_t)idx].tp->id);
        inliers.swap(keep);
    }

    if (!solved || inliers.size() < 2) {
        // 曾解出过又剔到 <2：属质量拒绝（别回退，否则被剔的离群会重新进管线）；
        // 从未解出（单标签/求解失败）：属"解不出"，交调用方回退。
        if (solved) {
            result.quality_reject = true;
            result.raw_t = Vec3d(best_t.at<double>(0), best_t.at<double>(1), best_t.at<double>(2));
            result.raw_q = mat_to_quat(best_R);
            result.has_raw = true;
        }
        return result;
    }

    result.T_pltf_in_cam = build_4x4_transform(best_R, best_t);
    result.distance = best_t.at<double>(2);
    result.tag_count = (int)inliers.size();
    double area = 0.0;
    for (int idx : inliers) area += items[(size_t)idx].tp->area_px;
    result.total_area = area;
    // 滤波前（本轮融合）位姿：与 fuse_poses 一致地填上，供逐帧日志记录。
    // 尤其重要——时序滤波首帧直接返回本结构体（不写 raw_*），不填则首帧 raw 会留空。
    result.raw_t = Vec3d(best_t.at<double>(0), best_t.at<double>(1), best_t.at<double>(2));
    result.raw_q = mat_to_quat(best_R);
    result.has_raw = true;
    result.valid = true;
    return result;
}
