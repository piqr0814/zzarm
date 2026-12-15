#ifndef POSE_CORE_PNP_SOLVER_HPP
#define POSE_CORE_PNP_SOLVER_HPP

#include <vector>

#include "pose_core/camera_model.hpp"
#include "pose_core/types.hpp"

namespace pose_core {

/// 无状态单目装甲板 PnP 解算器（纯 C++ + OpenCV，零 ROS 依赖）
class ArmorPnPSolver {
public:
    explicit ArmorPnPSolver(const ArmorGeometrySpec& spec = ArmorGeometrySpec{});

    /// 单块装甲板单帧求解（无状态，不依赖历史帧）
    ArmorPoseResult solve(
        const ArmorObservation& obs,
        const CameraModel& camera) const;

    /// 批量求解一帧内的所有装甲板
    std::vector<ArmorPoseResult> solveBatch(
        const std::vector<ArmorObservation>& observations,
        const CameraModel& camera) const;

    const ArmorGeometrySpec& spec() const noexcept { return spec_; }

private:
    ArmorGeometrySpec spec_;

    static double computeReprojectionRMS(
        const std::array<cv::Point2f, 4>& observed,
        const std::array<cv::Point2f, 4>& projected);
};

}  // namespace pose_core

#endif  // POSE_CORE_PNP_SOLVER_HPP
