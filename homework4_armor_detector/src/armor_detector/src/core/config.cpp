/**
 * @file config.cpp
 * @brief YAML 检测参数解析实现，支持相对模型路径自动向配置父目录解析
 */

#include "armor_core/config.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cctype>
#include <filesystem>
#include <stdexcept>

namespace armor_core {

namespace {

template <typename T>
void readOptional(const YAML::Node& node, const char* key, T& target) {
    if (node && node[key]) {
        target = node[key].as<T>();
    }
}

std::string toLower(std::string s) {
    std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) {
        return static_cast<char>(std::tolower(c));
    });
    return s;
}

}  // namespace

DetectMode DetectorConfig::parseMode(const std::string& mode_str) {
    const std::string lower = toLower(mode_str);
    if (lower == "traditional" || lower == "trad") {
        return DetectMode::TRADITIONAL;
    }
    if (lower == "deep_learning" || lower == "dl" || lower == "yolo") {
        return DetectMode::DEEP_LEARNING;
    }
    if (lower == "hybrid") {
        return DetectMode::HYBRID;
    }
    throw std::invalid_argument("Unsupported detection mode: " + mode_str);
}

DetectorConfig DetectorConfig::loadFromYaml(
    const std::string& yaml_path,
    const std::string& mode_override) {
    YAML::Node root = YAML::LoadFile(yaml_path);
    DetectorConfig cfg;

    if (root["mode"]) {
        cfg.mode = parseMode(root["mode"].as<std::string>());
    }
    if (!mode_override.empty()) {
        cfg.mode = parseMode(mode_override);
    }

    if (const YAML::Node t = root["traditional"]) {
        readOptional(t, "binary_threshold", cfg.traditional.binary_threshold);
        readOptional(t, "enable_morph", cfg.traditional.enable_morph);
        readOptional(t, "morph_kernel_size", cfg.traditional.morph_kernel_size);

        readOptional(t, "min_contour_points", cfg.traditional.min_contour_points);
        readOptional(t, "min_light_length", cfg.traditional.min_light_length);
        readOptional(t, "min_light_width", cfg.traditional.min_light_width);
        readOptional(t, "min_light_ratio", cfg.traditional.min_light_ratio);
        readOptional(t, "max_light_ratio", cfg.traditional.max_light_ratio);
        readOptional(t, "max_light_tilt_deg", cfg.traditional.max_light_tilt_deg);
        readOptional(t, "color_diff_threshold", cfg.traditional.color_diff_threshold);
        readOptional(t, "color_sample_pad", cfg.traditional.color_sample_pad);

        readOptional(t, "enable_pca_axis", cfg.traditional.enable_pca_axis);
        readOptional(t, "enable_halo_color", cfg.traditional.enable_halo_color);
        readOptional(t, "enable_subpixel_endpoint", cfg.traditional.enable_subpixel_endpoint);
        readOptional(t, "gradient_threshold_ratio", cfg.traditional.gradient_threshold_ratio);

        readOptional(t, "max_len_ratio", cfg.traditional.max_len_ratio);
        readOptional(t, "max_angle_diff_deg", cfg.traditional.max_angle_diff_deg);
        readOptional(t, "max_y_diff_ratio", cfg.traditional.max_y_diff_ratio);
        readOptional(t, "min_armor_ratio", cfg.traditional.min_armor_ratio);
        readOptional(t, "max_armor_ratio", cfg.traditional.max_armor_ratio);
        readOptional(t, "max_armor_tilt_deg", cfg.traditional.max_armor_tilt_deg);
        readOptional(t, "max_rect_error_deg", cfg.traditional.max_rect_error_deg);

        readOptional(t, "enable_pattern_check", cfg.traditional.enable_pattern_check);
        readOptional(t, "enable_pattern_stretch", cfg.traditional.enable_pattern_stretch);
        readOptional(t, "pattern_min_p95", cfg.traditional.pattern_min_p95);
        readOptional(t, "pattern_min_contrast", cfg.traditional.pattern_min_contrast);
        readOptional(t, "pattern_min_fg_ratio", cfg.traditional.pattern_min_fg_ratio);
        readOptional(t, "pattern_max_fg_ratio", cfg.traditional.pattern_max_fg_ratio);
        readOptional(t, "pattern_min_grad", cfg.traditional.pattern_min_grad);
        readOptional(t, "pattern_max_mean_gray", cfg.traditional.pattern_max_mean_gray);
    }

    if (const YAML::Node dl = root["deep_learning"]) {
        readOptional(dl, "model_path", cfg.dl.model_path);
        readOptional(dl, "conf_threshold", cfg.dl.conf_threshold);
        readOptional(dl, "nms_threshold", cfg.dl.nms_threshold);
        readOptional(dl, "num_threads", cfg.dl.num_threads);
        readOptional(dl, "pad_value", cfg.dl.pad_value);
        readOptional(dl, "filter_purple", cfg.dl.filter_purple);
        readOptional(dl, "enable_180_fallback", cfg.dl.enable_180_fallback);
        readOptional(dl, "border_clamp_margin_px", cfg.dl.border_clamp_margin_px);

        if (!cfg.dl.model_path.empty()) {
            std::filesystem::path mp(cfg.dl.model_path);
            if (mp.is_relative()) {
                const auto base_dir = std::filesystem::path(yaml_path).parent_path();
                const auto candidate1 = base_dir / mp;
                const auto candidate2 = base_dir.parent_path() / mp;
                if (std::filesystem::exists(candidate1)) {
                    cfg.dl.model_path = std::filesystem::weakly_canonical(candidate1).string();
                } else if (std::filesystem::exists(candidate2)) {
                    cfg.dl.model_path = std::filesystem::weakly_canonical(candidate2).string();
                }
            }
        }
    }

    if (const YAML::Node h = root["hybrid"]) {
        readOptional(h, "roi_expand_x", cfg.hybrid.roi_expand_x);
        readOptional(h, "roi_expand_y", cfg.hybrid.roi_expand_y);
        readOptional(h, "roi_binary_threshold", cfg.hybrid.roi_binary_threshold);
        readOptional(h, "max_refine_shift_ratio", cfg.hybrid.max_refine_shift_ratio);
        readOptional(h, "max_refine_shift_px", cfg.hybrid.max_refine_shift_px);
        readOptional(h, "min_roi_light_length", cfg.hybrid.min_roi_light_length);
        readOptional(h, "enable_halo_color_verify", cfg.hybrid.enable_halo_color_verify);
    }

    return cfg;
}

}  // namespace armor_core
