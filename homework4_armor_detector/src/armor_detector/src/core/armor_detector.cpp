#include "armor_core/armor_detector.hpp"

#include <chrono>

namespace armor_core {

ArmorDetector::ArmorDetector(const DetectorConfig& config)
    : config_(config), traditional_detector_(config.traditional) {
    if (config_.mode == DetectMode::DEEP_LEARNING || config_.mode == DetectMode::HYBRID) {
        dl_detector_ = std::make_unique<DeepLearningDetector>(config_.dl);
    }
}

DetectionResult ArmorDetector::detect(const cv::Mat& raw_img) const {
    const auto t0 = std::chrono::steady_clock::now();
    DetectionResult result;

    if (raw_img.empty()) {
        return result;
    }

    if (config_.mode == DetectMode::TRADITIONAL) {
        result = traditional_detector_.detect(raw_img);
    } else if (config_.mode == DetectMode::DEEP_LEARNING) {
        result = dl_detector_->detect(raw_img);
    } else {
        // 混合模式：学习模型全局定位 + 局部 ROI 内传统精定点（失败则安全回退至学习四点）
        result = dl_detector_->detect(raw_img);
        int refined_count = 0;
        for (auto& armor : result.armors) {
            if (traditional_detector_.refineCornersInROI(raw_img, config_.hybrid, armor)) {
                armor.refined_by_traditional = true;
                armor.source = "hybrid_refined";
                ++refined_count;
            } else {
                armor.refined_by_traditional = false;
                armor.source = "hybrid_fallback";
            }
        }
        result.stages.push_back({"hybrid_roi_refined", refined_count});
    }

    const auto t1 = std::chrono::steady_clock::now();
    result.elapsed_ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
    return result;
}

}  // namespace armor_core
