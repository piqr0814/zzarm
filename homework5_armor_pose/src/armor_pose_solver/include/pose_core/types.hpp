#ifndef POSE_CORE_TYPES_HPP
#define POSE_CORE_TYPES_HPP

#include <array>
#include <cstdint>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

namespace pose_core {

/// 装甲板物理规格（单位：米）
struct ArmorGeometrySpec {
    double small_width_m = 0.135;   // 小装甲板两灯条中心距
    double small_height_m = 0.055;  // 小装甲板灯条高度
    double large_width_m = 0.230;   // 大装甲板两灯条中心距
    double large_height_m = 0.055;  // 大装甲板灯条高度
    double auto_large_ratio_thresh = 3.2;  // 像素宽/高比超过该值按大装甲板处理
};

/// 单块装甲板二维观测输入（与第三讲输出契约对齐）
struct ArmorObservation {
    uint8_t color = 0;  // 0=RED, 1=BLUE
    std::array<cv::Point2f, 4> corners{};  // 0:TL, 1:TR, 2:BR, 3:BL
    bool force_large = false;
};

/// 单块装甲板 PnP 位姿解算输出（相机光学系 C）
struct ArmorPoseResult {
    bool valid = false;
    uint8_t color = 0;
    bool is_large = false;
    cv::Vec3d rvec{0.0, 0.0, 0.0};  // 旋转向量（rad）
    cv::Vec3d tvec{0.0, 0.0, 0.0};  // 平移向量（m）：[X_c, Y_c, Z_c]
    double z_depth_m = 0.0;         // 光轴深度 Z_c（m）
    double euclidean_dist_m = 0.0;  // 光心到装甲板中心欧氏距离 d（m）
    double reprojection_rms = 0.0;  // 4 点重投影 RMS（px）
    std::array<cv::Point2f, 4> observed_corners{};
    std::array<cv::Point2f, 4> reprojected_corners{};
};

}  // namespace pose_core

#endif  // POSE_CORE_TYPES_HPP
