#ifndef POSE_CORE_CAMERA_MODEL_HPP
#define POSE_CORE_CAMERA_MODEL_HPP

#include <string>

#include <opencv2/core.hpp>

namespace pose_core {

/// 相机内参与畸变模型，对应标准 OpenCV camera.yml
struct CameraModel {
    int image_width = 0;
    int image_height = 0;
    cv::Mat camera_matrix;  // 3x3 CV_64F
    cv::Mat dist_coeffs;    // 1x5 or 5x1 CV_64F

    // 标定记录元信息（可选）
    int board_cols = 9;
    int board_rows = 6;
    double square_size_m = 0.025;
    double calib_rms = 0.0;
    double holdout_rms = 0.0;

    bool isValid() const;
    static CameraModel loadFromYaml(const std::string& yaml_path);
    void saveToYaml(const std::string& yaml_path) const;
};

}  // namespace pose_core

#endif  // POSE_CORE_CAMERA_MODEL_HPP
