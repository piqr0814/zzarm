#ifndef ARMOR_CORE_TRADITIONAL_DETECTOR_HPP
#define ARMOR_CORE_TRADITIONAL_DETECTOR_HPP

#include <vector>

#include <opencv2/core.hpp>

#include "armor_core/config.hpp"
#include "armor_core/types.hpp"

namespace armor_core {

/// 提取出的单根灯条基元结构
struct LightBar {
    int id = -1;
    cv::Point2f center;
    cv::Point2f top;
    cv::Point2f bottom;
    float length = 0.0f;
    float width = 0.0f;
    float tilt_deg = 0.0f;  // 与竖直向上方向的夹角（0~90度）
    ArmorColor color = ArmorColor::RED;
    float color_diff = 0.0f;  // R - B 均值
};

/// 无状态传统规则装甲板检测器（仅依赖 OpenCV）
class TraditionalDetector {
public:
    explicit TraditionalDetector(const TraditionalParams& params);

    /// 对完整图像执行五级级联检测：分割 -> 灯条筛选 -> 配对 -> 内部图案检验 -> 冲突消解
    DetectionResult detect(const cv::Mat& raw_img) const;

    /// 在混合模式下，对深度学习预测出的单个装甲板进行局部 ROI 传统精定点
    /// 若成功返回 true 并更新 armor.corners；失败返回 false 并保持原坐标不变
    bool refineCornersInROI(
        const cv::Mat& raw_img,
        const HybridParams& hybrid_cfg,
        ArmorObject& armor) const;

private:
    TraditionalParams params_;

    /// 从二值图中提取并通过几何与颜色筛选灯条基元
    std::vector<LightBar> extractLightBars(
        const cv::Mat& bgr_img,
        const cv::Mat& gray_img,
        double threshold,
        double min_len,
        bool use_subpixel,
        int* out_raw_contour_count = nullptr) const;

    /// 评估灯条间内部数字图案证据是否成立
    bool checkInnerPattern(
        const cv::Mat& gray_img,
        const LightBar& left,
        const LightBar& right,
        float* out_score = nullptr) const;
};

}  // namespace armor_core

#endif  // ARMOR_CORE_TRADITIONAL_DETECTOR_HPP
