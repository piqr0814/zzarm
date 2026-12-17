/**
 * @file config.hpp
 * @brief armor_core 检测器配置结构体定义与 YAML 参数加载接口（零 ROS 依赖）
 */

#ifndef ARMOR_CORE_CONFIG_HPP
#define ARMOR_CORE_CONFIG_HPP

#include <string>

#include "armor_core/types.hpp"

namespace armor_core {

/// 传统规则检测与局部精定点参数
struct TraditionalParams {
    double binary_threshold = 150.0;
    bool enable_morph = false;
    int morph_kernel_size = 3;

    // 单灯条基元筛选约束
    int min_contour_points = 5;
    double min_light_length = 8.0;
    double min_light_width = 1.0;
    double min_light_ratio = 1.5;
    double max_light_ratio = 15.0;
    double max_light_tilt_deg = 35.0;
    double color_diff_threshold = 20.0;
    int color_sample_pad = 2;

    // 鲁棒性增强开关：主轴直线拟合 / 抗过曝去白芯光晕判色 / 沿主轴灰度梯度端点细化
    bool enable_pca_axis = true;
    bool enable_halo_color = true;
    bool enable_subpixel_endpoint = true;
    double gradient_threshold_ratio = 0.45;

    // 双灯条几何配对约束
    double max_len_ratio = 1.8;
    double max_angle_diff_deg = 20.0;
    double max_y_diff_ratio = 0.65;
    double min_armor_ratio = 1.1;
    double max_armor_ratio = 4.6;
    double max_armor_tilt_deg = 25.0;
    double max_rect_error_deg = 25.0;

    // 内部数字图案独立证据（用于排除无图案的场地灯柱与双光斑干扰）
    bool enable_pattern_check = true;
    bool enable_pattern_stretch = true;  ///< 暗室低曝光下对内部数字贴纸做对比度拉伸
    double pattern_min_p95 = 90.0;
    double pattern_min_contrast = 45.0;
    double pattern_min_fg_ratio = 0.12;
    double pattern_max_fg_ratio = 0.78;
    double pattern_min_grad = 60.0;
    double pattern_max_mean_gray = 210.0;
};

/// 深度学习 ONNX 推理参数
struct DeepLearningParams {
    std::string model_path;
    double conf_threshold = 0.45;
    double nms_threshold = 0.45;
    int num_threads = 4;
    int pad_value = 114;
    bool filter_purple = true;
    bool enable_180_fallback = true;     ///< 原图无目标时自动旋转 180° 补检倒置装甲板
    double border_clamp_margin_px = 10.0; ///< 画面边缘角点外扩容差像素，避免贴边目标误丢弃
};

/// 混合模式（深度学习定位 + 局部 ROI 传统精定点）参数
struct HybridParams {
    double roi_expand_x = 0.35;
    double roi_expand_y = 0.55;
    double roi_binary_threshold = 120.0;
    double max_refine_shift_ratio = 0.35;
    double max_refine_shift_px = 12.0;
    double min_roi_light_length = 5.0;
    bool enable_halo_color_verify = true; ///< 精修时用物理光晕红蓝差交叉纠偏模型逆光误判色
};

/// 总配置结构
struct DetectorConfig {
    DetectMode mode = DetectMode::HYBRID;
    TraditionalParams traditional;
    DeepLearningParams dl;
    HybridParams hybrid;

    static DetectMode parseMode(const std::string& mode_str);
    static DetectorConfig loadFromYaml(const std::string& yaml_path, const std::string& mode_override = "");
};

}  // namespace armor_core

#endif  // ARMOR_CORE_CONFIG_HPP
