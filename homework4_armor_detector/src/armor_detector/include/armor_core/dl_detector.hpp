/**
 * @file dl_detector.hpp
 * @brief 无状态深度学习装甲板检测器接口定义（ONNX Runtime C++，零 ROS 依赖）
 */

#ifndef ARMOR_CORE_DL_DETECTOR_HPP
#define ARMOR_CORE_DL_DETECTOR_HPP

#include <memory>
#include <string>

#include <opencv2/core.hpp>

#include "armor_core/config.hpp"
#include "armor_core/types.hpp"

namespace armor_core {

/// 无状态深度学习装甲板检测器（线程安全只读推理，内部暂存使用线程局部缓冲）
class DeepLearningDetector {
public:
    explicit DeepLearningDetector(const DeepLearningParams& params);
    ~DeepLearningDetector();

    DeepLearningDetector(const DeepLearningDetector&) = delete;
    DeepLearningDetector& operator=(const DeepLearningDetector&) = delete;

    /// 执行检测：正常图直接单次推理；若无检出且启用 enable_180_fallback，则自动旋转 180° 补检倒置装甲板
    DetectionResult detect(const cv::Mat& raw_img) const;

    /// 规范化 4 点顺序为 0:左上 1:右上 2:右下 3:左下（常规直立工况几何语义校验）
    static void canonicalizeCorners(std::array<cv::Point2f, 4>& corners);

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;

    /// 对单张输入图像执行一次完整 Letterbox -> ONNX 推理 -> 解码 -> NMS 流程
    DetectionResult detectSinglePass(const cv::Mat& img, const char* source_tag) const;
};

}  // namespace armor_core

#endif  // ARMOR_CORE_DL_DETECTOR_HPP
