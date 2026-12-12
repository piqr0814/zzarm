#ifndef ARMOR_CORE_VISUALIZER_HPP
#define ARMOR_CORE_VISUALIZER_HPP

#include <string>

#include <opencv2/core.hpp>

#include "armor_core/types.hpp"

namespace armor_core {

/// 在原图独立副本上绘制颜色标签、四边与 0~3 关键点编号（绝不修改 raw_img）
cv::Mat drawDetections(
    const cv::Mat& raw_img,
    const DetectionResult& result,
    const std::string& mode_label);

}  // namespace armor_core

#endif  // ARMOR_CORE_VISUALIZER_HPP
