/**
 * @file pnp_solver.cpp
 * @brief 无状态单目装甲板 PnP 位姿解算器实现（零 ROS 依赖）
 *
 * 设计要点：
 *  1. 使用 cv::SOLVEPNP_IPPE 获取共面四点在平面透视下的双候选解（规避 OpenCV IPPE_SQUARE 对 Y 轴向上的硬编码假设）；
 *  2. 分别对相机前方 (tz > 0.05 m) 的候选解调用 solvePnPRefineLM 做非线性最小二乘精修；
 *  3. 优先选取正面朝向相机 (R_zz > 0) 且用 projectPoints 显式重算像素 RMS 最小的解，防止镜像翻面。
 */

#include "pose_core/pnp_solver.hpp"

#include <opencv2/calib3d.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace pose_core {

ArmorPnPSolver::ArmorPnPSolver(const ArmorGeometrySpec& spec)
    : spec_(spec) {}

double ArmorPnPSolver::computeReprojectionRMS(
    const std::array<cv::Point2f, 4>& observed,
    const std::array<cv::Point2f, 4>& projected) {
    double sum_sq = 0.0;
    for (size_t i = 0; i < 4; ++i) {
        const double dx = static_cast<double>(observed[i].x) - static_cast<double>(projected[i].x);
        const double dy = static_cast<double>(observed[i].y) - static_cast<double>(projected[i].y);
        sum_sq += dx * dx + dy * dy;
    }
    return std::sqrt(sum_sq / 4.0);
}

ArmorPoseResult ArmorPnPSolver::solve(
    const ArmorObservation& obs,
    const CameraModel& camera) const {
    ArmorPoseResult res;
    res.color = obs.color;
    res.observed_corners = obs.corners;
    if (!camera.isValid()) {
        return res;
    }

    // 根据像素宽高比判断是否大装甲板（或显式指定）
    const double avg_w = 0.5 * (cv::norm(obs.corners[1] - obs.corners[0]) + cv::norm(obs.corners[2] - obs.corners[3]));
    const double avg_h = 0.5 * (cv::norm(obs.corners[3] - obs.corners[0]) + cv::norm(obs.corners[2] - obs.corners[1]));
    if (avg_w < 1.0 || avg_h < 1.0) {
        return res;
    }
    const bool is_large = obs.force_large || ((avg_w / avg_h) > spec_.auto_large_ratio_thresh);
    res.is_large = is_large;

    const double half_w = 0.5 * (is_large ? spec_.large_width_m : spec_.small_width_m);
    const double half_h = 0.5 * (is_large ? spec_.large_height_m : spec_.small_height_m);

    // 物体系 O：原点在装甲板中心，X向右、Y向下、Z沿板面垂直远离相机（右手系）
    // 严格对应第 0:TL, 1:TR, 2:BR, 3:BL 语义编号
    const std::vector<cv::Point3f> obj_pts = {
        {static_cast<float>(-half_w), static_cast<float>(-half_h), 0.0f},
        {static_cast<float>( half_w), static_cast<float>(-half_h), 0.0f},
        {static_cast<float>( half_w), static_cast<float>( half_h), 0.0f},
        {static_cast<float>(-half_w), static_cast<float>( half_h), 0.0f}
    };
    const std::vector<cv::Point2f> img_pts(obs.corners.begin(), obs.corners.end());

    std::vector<cv::Mat> rvecs, tvecs;
    const int n_sols = cv::solvePnPGeneric(
        obj_pts,
        img_pts,
        camera.camera_matrix,
        camera.dist_coeffs,
        rvecs,
        tvecs,
        false,
        cv::SOLVEPNP_IPPE);

    if (n_sols <= 0 || rvecs.empty() || tvecs.empty()) {
        return res;
    }

    int best_idx = -1;
    double best_rms = std::numeric_limits<double>::max();
    cv::Mat best_rvec, best_tvec;
    std::array<cv::Point2f, 4> best_proj{};

    for (int pass = 0; pass < 2 && best_idx < 0; ++pass) {
        for (int i = 0; i < static_cast<int>(rvecs.size()); ++i) {
            cv::Mat rv = rvecs[i].clone();
            cv::Mat tv = tvecs[i].clone();
            rv.convertTo(rv, CV_64F);
            tv.convertTo(tv, CV_64F);
            if (tv.at<double>(2, 0) <= 0.05) {
                continue;  // 剔除位于相机后方的非法镜像解
            }
            cv::solvePnPRefineLM(obj_pts, img_pts, camera.camera_matrix, camera.dist_coeffs, rv, tv);
            if (tv.at<double>(2, 0) <= 0.05) {
                continue;
            }
            if (pass == 0) {
                cv::Mat rot_mat;
                cv::Rodrigues(rv, rot_mat);
                if (rot_mat.at<double>(2, 2) <= 0.0) {
                    continue;  // 板面正面朝向相机时，Z_O 与 Z_C 点积应大于 0
                }
            }

            std::vector<cv::Point2f> proj_pts;
            cv::projectPoints(obj_pts, rv, tv, camera.camera_matrix, camera.dist_coeffs, proj_pts);
            std::array<cv::Point2f, 4> proj_arr{};
            for (size_t k = 0; k < 4; ++k) {
                proj_arr[k] = proj_pts[k];
            }
            const double rms = computeReprojectionRMS(res.observed_corners, proj_arr);
            if (rms < best_rms) {
                best_rms = rms;
                best_idx = i;
                best_rvec = rv;
                best_tvec = tv;
                best_proj = proj_arr;
            }
        }
    }

    if (best_idx < 0) {
        return res;
    }

    res.reprojected_corners = best_proj;
    res.rvec = cv::Vec3d(best_rvec.at<double>(0, 0), best_rvec.at<double>(1, 0), best_rvec.at<double>(2, 0));
    res.tvec = cv::Vec3d(best_tvec.at<double>(0, 0), best_tvec.at<double>(1, 0), best_tvec.at<double>(2, 0));
    res.z_depth_m = res.tvec[2];
    res.euclidean_dist_m = cv::norm(res.tvec);
    res.reprojection_rms = best_rms;
    res.valid = true;
    return res;
}

std::vector<ArmorPoseResult> ArmorPnPSolver::solveBatch(
    const std::vector<ArmorObservation>& observations,
    const CameraModel& camera) const {
    std::vector<ArmorPoseResult> out;
    out.reserve(observations.size());
    for (const auto& obs : observations) {
        ArmorPoseResult r = solve(obs, camera);
        if (r.valid) {
            out.push_back(std::move(r));
        }
    }
    return out;
}

}  // namespace pose_core
