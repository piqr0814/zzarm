/**
 * @file camera_model.cpp
 * @brief OpenCV camera.yml 标定参数加载与保存实现（统一强制转换为 CV_64F 精度）
 */

#include "pose_core/camera_model.hpp"

#include <stdexcept>

namespace pose_core {

bool CameraModel::isValid() const {
    return image_width > 0 && image_height > 0 &&
           !camera_matrix.empty() && camera_matrix.rows == 3 && camera_matrix.cols == 3 &&
           !dist_coeffs.empty();
}

CameraModel CameraModel::loadFromYaml(const std::string& yaml_path) {
    cv::FileStorage fs(yaml_path, cv::FileStorage::READ);
    if (!fs.isOpened()) {
        throw std::runtime_error("Failed to open camera calibration YAML: " + yaml_path);
    }

    CameraModel model;
    fs["image_width"] >> model.image_width;
    fs["image_height"] >> model.image_height;
    fs["camera_matrix"] >> model.camera_matrix;
    fs["distortion_coefficients"] >> model.dist_coeffs;
    if (model.dist_coeffs.empty()) {
        fs["dist_coeffs"] >> model.dist_coeffs;
    }

    if (!fs["board_cols"].empty()) fs["board_cols"] >> model.board_cols;
    if (!fs["board_rows"].empty()) fs["board_rows"] >> model.board_rows;
    if (!fs["square_size_m"].empty()) fs["square_size_m"] >> model.square_size_m;
    if (!fs["calib_rms"].empty()) fs["calib_rms"] >> model.calib_rms;
    if (!fs["holdout_rms"].empty()) fs["holdout_rms"] >> model.holdout_rms;

    if (!model.camera_matrix.empty()) {
        model.camera_matrix.convertTo(model.camera_matrix, CV_64F);
    }
    if (!model.dist_coeffs.empty()) {
        model.dist_coeffs.convertTo(model.dist_coeffs, CV_64F);
    }

    if (!model.isValid()) {
        throw std::runtime_error("Invalid camera calibration parameters in: " + yaml_path);
    }
    return model;
}

void CameraModel::saveToYaml(const std::string& yaml_path) const {
    if (!isValid()) {
        throw std::invalid_argument("Cannot save invalid CameraModel");
    }
    cv::FileStorage fs(yaml_path, cv::FileStorage::WRITE);
    if (!fs.isOpened()) {
        throw std::runtime_error("Failed to write camera calibration YAML: " + yaml_path);
    }
    fs << "image_width" << image_width;
    fs << "image_height" << image_height;
    fs << "camera_matrix" << camera_matrix;
    fs << "distortion_coefficients" << dist_coeffs;
    fs << "board_cols" << board_cols;
    fs << "board_rows" << board_rows;
    fs << "square_size_m" << square_size_m;
    fs << "calib_rms" << calib_rms;
    fs << "holdout_rms" << holdout_rms;
}

}  // namespace pose_core
