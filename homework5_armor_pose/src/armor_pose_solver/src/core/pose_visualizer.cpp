/**
 * @file pose_visualizer.cpp
 * @brief PnP 位姿调试可视化（绘制红圈实测点、蓝点重投影点及物体三维坐标轴）
 */

#include "pose_core/pose_visualizer.hpp"

#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cstdio>

namespace pose_core {

cv::Mat drawPoseDebug(
    const cv::Mat& raw_img,
    const std::vector<ArmorPoseResult>& poses,
    const CameraModel& camera,
    double axis_length_m) {
    if (raw_img.empty()) {
        return {};
    }

    cv::Mat vis = raw_img.clone();
    for (size_t i = 0; i < poses.size(); ++i) {
        const auto& p = poses[i];
        if (!p.valid) {
            continue;
        }

        // 蓝色连线与实心小圆：重投影点（检验内参与PnP几何一致性）
        for (int k = 0; k < 4; ++k) {
            cv::line(vis, p.reprojected_corners[k], p.reprojected_corners[(k + 1) % 4],
                     cv::Scalar(255, 160, 0), 2, cv::LINE_AA);
            cv::circle(vis, p.reprojected_corners[k], 5, cv::Scalar(255, 90, 0), -1, cv::LINE_AA);
        }

        // 红色圆圈：实测检测点（对比重投影偏差）
        for (int k = 0; k < 4; ++k) {
            cv::circle(vis, p.observed_corners[k], 4, cv::Scalar(0, 0, 255), 2, cv::LINE_AA);
            const cv::Point txt_pt(
                static_cast<int>(std::round(p.observed_corners[k].x)) + 6,
                static_cast<int>(std::round(p.observed_corners[k].y)) - 4);
            cv::putText(vis, std::to_string(k), txt_pt, cv::FONT_HERSHEY_SIMPLEX, 0.45,
                        cv::Scalar(0, 255, 255), 1, cv::LINE_AA);
        }

        if (camera.isValid()) {
            const cv::Vec3d r_vec(p.rvec);
            const cv::Vec3d t_vec(p.tvec);
            cv::drawFrameAxes(vis, camera.camera_matrix, camera.dist_coeffs,
                              r_vec, t_vec, static_cast<float>(axis_length_m), 2);
        }

        char buf[160];
        std::snprintf(
            buf,
            sizeof(buf),
            "#%zu %s | Z=%.3fm d=%.3fm | t=(%.3f,%.3f,%.3f) | RMS=%.2fpx",
            i,
            (p.color == 0 ? "RED" : "BLUE"),
            p.z_depth_m,
            p.euclidean_dist_m,
            p.tvec[0],
            p.tvec[1],
            p.tvec[2],
            p.reprojection_rms);
        const int y_pos = std::max(22, static_cast<int>(std::round(p.observed_corners[0].y)) - 14);
        const int x_pos = std::clamp(static_cast<int>(std::round(p.observed_corners[0].x)), 8, std::max(8, vis.cols - 480));
        cv::putText(vis, buf, cv::Point(x_pos, y_pos), cv::FONT_HERSHEY_SIMPLEX, 0.50,
                    cv::Scalar(0, 0, 0), 3, cv::LINE_AA);
        cv::putText(vis, buf, cv::Point(x_pos, y_pos), cv::FONT_HERSHEY_SIMPLEX, 0.50,
                    cv::Scalar(120, 255, 120), 1, cv::LINE_AA);
    }

    char legend[128];
    std::snprintf(legend, sizeof(legend), "poses=%zu | RED=obs, BLUE=reproj | axes: X(R) Y(G) Z(B)", poses.size());
    cv::putText(vis, legend, cv::Point(10, 24), cv::FONT_HERSHEY_SIMPLEX, 0.55, cv::Scalar(0, 0, 0), 3, cv::LINE_AA);
    cv::putText(vis, legend, cv::Point(10, 24), cv::FONT_HERSHEY_SIMPLEX, 0.55, cv::Scalar(255, 255, 255), 1, cv::LINE_AA);
    return vis;
}

}  // namespace pose_core
