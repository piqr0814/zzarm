#ifndef POSE_CORE_POSE_VISUALIZER_HPP
#define POSE_CORE_POSE_VISUALIZER_HPP

#include <vector>

#include <opencv2/core.hpp>

#include "pose_core/camera_model.hpp"
#include "pose_core/types.hpp"

namespace pose_core {

/// 在原图独立副本上绘制红点（观测角点）、蓝点（重投影角点）、3D 坐标轴与距离读数
cv::Mat drawPoseDebug(
    const cv::Mat& raw_img,
    const std::vector<ArmorPoseResult>& poses,
    const CameraModel& camera,
    double axis_length_m = 0.05);

}  // namespace pose_core

#endif  // POSE_CORE_POSE_VISUALIZER_HPP
