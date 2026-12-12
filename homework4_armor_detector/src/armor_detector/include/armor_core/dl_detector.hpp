#ifndef ARMOR_CORE_DL_DETECTOR_HPP
#define ARMOR_CORE_DL_DETECTOR_HPP

#include <memory>
#include <string>

#include <opencv2/core.hpp>

#include "armor_core/config.hpp"
#include "armor_core/types.hpp"

namespace armor_core {

/// 无状态深度学习装甲板检测器（ONNX Runtime C++）
class DeepLearningDetector {
public:
    explicit DeepLearningDetector(const DeepLearningParams& params);
    ~DeepLearningDetector();

    DeepLearningDetector(const DeepLearningDetector&) = delete;
    DeepLearningDetector& operator=(const DeepLearningDetector&) = delete;

    DetectionResult detect(const cv::Mat& raw_img) const;

    /// 规范化 4 点顺序为 0:左上 1:右上 2:右下 3:左下（常规直立工况几何语义校验）
    static void canonicalizeCorners(std::array<cv::Point2f, 4>& corners);

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace armor_core

#endif  // ARMOR_CORE_DL_DETECTOR_HPP
