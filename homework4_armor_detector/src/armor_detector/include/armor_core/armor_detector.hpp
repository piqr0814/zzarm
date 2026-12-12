#ifndef ARMOR_CORE_ARMOR_DETECTOR_HPP
#define ARMOR_CORE_ARMOR_DETECTOR_HPP

#include <memory>

#include <opencv2/core.hpp>

#include "armor_core/config.hpp"
#include "armor_core/dl_detector.hpp"
#include "armor_core/traditional_detector.hpp"
#include "armor_core/types.hpp"

namespace armor_core {

/// 无状态装甲板检测统一门面，支持传统、深度学习、混合三种模式
class ArmorDetector {
public:
    explicit ArmorDetector(const DetectorConfig& config);

    /// 无状态检测入口：输入 const cv::Mat& 原图，不修改原图，不缓存帧间状态
    DetectionResult detect(const cv::Mat& raw_img) const;

    const DetectorConfig& config() const noexcept { return config_; }

private:
    DetectorConfig config_;
    TraditionalDetector traditional_detector_;
    std::unique_ptr<DeepLearningDetector> dl_detector_;
};

}  // namespace armor_core

#endif  // ARMOR_CORE_ARMOR_DETECTOR_HPP
