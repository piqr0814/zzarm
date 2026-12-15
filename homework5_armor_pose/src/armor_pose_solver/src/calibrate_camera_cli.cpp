#include "pose_core/camera_model.hpp"

#include <opencv2/calib3d.hpp>
#include <opencv2/highgui.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <string>
#include <vector>

namespace fs = std::filesystem;

namespace {

std::vector<fs::path> collectImages(const std::string& dir_path) {
    std::vector<fs::path> out;
    if (dir_path.empty() || !fs::exists(dir_path)) {
        return out;
    }
    for (const auto& entry : fs::directory_iterator(dir_path)) {
        if (!entry.is_regular_file()) continue;
        std::string ext = entry.path().extension().string();
        std::transform(ext.begin(), ext.end(), ext.begin(), [](unsigned char c) {
            return static_cast<char>(std::tolower(c));
        });
        if (ext == ".png" || ext == ".jpg" || ext == ".jpeg" || ext == ".bmp") {
            out.push_back(entry.path());
        }
    }
    std::sort(out.begin(), out.end());
    return out;
}

bool detectChessboard(const cv::Mat& gray, cv::Size board_size, std::vector<cv::Point2f>& corners) {
    bool found = cv::findChessboardCornersSB(
        gray, board_size, corners,
        cv::CALIB_CB_EXHAUSTIVE | cv::CALIB_CB_ACCURACY);
    if (!found) {
        found = cv::findChessboardCorners(
            gray, board_size, corners,
            cv::CALIB_CB_ADAPTIVE_THRESH | cv::CALIB_CB_NORMALIZE_IMAGE);
        if (found) {
            cv::cornerSubPix(
                gray, corners, cv::Size(11, 11), cv::Size(-1, -1),
                cv::TermCriteria(cv::TermCriteria::EPS + cv::TermCriteria::MAX_ITER, 40, 1e-4));
        }
    }
    return found;
}

double computeImageRMS(
    const std::vector<cv::Point3f>& obj_pts,
    const std::vector<cv::Point2f>& img_pts,
    const cv::Mat& rvec,
    const cv::Mat& tvec,
    const cv::Mat& K,
    const cv::Mat& D,
    std::vector<cv::Point2f>& out_proj) {
    cv::projectPoints(obj_pts, rvec, tvec, K, D, out_proj);
    double sum_sq = 0.0;
    for (size_t i = 0; i < img_pts.size(); ++i) {
        const double dx = static_cast<double>(img_pts[i].x) - static_cast<double>(out_proj[i].x);
        const double dy = static_cast<double>(img_pts[i].y) - static_cast<double>(out_proj[i].y);
        sum_sq += dx * dx + dy * dy;
    }
    return std::sqrt(sum_sq / static_cast<double>(img_pts.size()));
}

void saveDebugCorners(
    const cv::Mat& color_img,
    const std::vector<cv::Point2f>& obs,
    const std::vector<cv::Point2f>& proj,
    double rms,
    const fs::path& out_path) {
    cv::Mat vis = color_img.clone();
    for (size_t i = 0; i < obs.size(); ++i) {
        cv::circle(vis, proj[i], 4, cv::Scalar(255, 100, 0), -1, cv::LINE_AA);  // 蓝：重投影
        cv::circle(vis, obs[i], 5, cv::Scalar(0, 0, 255), 1, cv::LINE_AA);      // 红：实测角点
    }
    char text[128];
    std::snprintf(text, sizeof(text), "RMS=%.3f px | RED=obs, BLUE=reproj", rms);
    cv::putText(vis, text, cv::Point(14, 30), cv::FONT_HERSHEY_SIMPLEX, 0.7, cv::Scalar(0, 255, 0), 2, cv::LINE_AA);
    cv::imwrite(out_path.string(), vis);
}

void printUsage(const char* prog) {
    std::cerr << "Usage: " << prog
              << " --calib-dir <dir> --out-yaml <camera.yml> "
              << "[--holdout-dir <dir>] [--cols 9] [--rows 6] [--square-mm 25.0] [--out-debug-dir <dir>]\n";
}

}  // namespace

int main(int argc, char** argv) {
    std::string calib_dir;
    std::string holdout_dir;
    std::string out_yaml;
    std::string out_debug_dir;
    int cols = 9;
    int rows = 6;
    double square_mm = 25.0;

    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--calib-dir" && i + 1 < argc) calib_dir = argv[++i];
        else if (arg == "--holdout-dir" && i + 1 < argc) holdout_dir = argv[++i];
        else if (arg == "--out-yaml" && i + 1 < argc) out_yaml = argv[++i];
        else if (arg == "--out-debug-dir" && i + 1 < argc) out_debug_dir = argv[++i];
        else if (arg == "--cols" && i + 1 < argc) cols = std::stoi(argv[++i]);
        else if (arg == "--rows" && i + 1 < argc) rows = std::stoi(argv[++i]);
        else if (arg == "--square-mm" && i + 1 < argc) square_mm = std::stod(argv[++i]);
        else if (arg == "--help" || arg == "-h") { printUsage(argv[0]); return 0; }
        else { std::cerr << "Unknown arg: " << arg << "\n"; printUsage(argv[0]); return 2; }
    }

    if (calib_dir.empty() || out_yaml.empty()) {
        printUsage(argv[0]);
        return 2;
    }

    const auto calib_files = collectImages(calib_dir);
    if (calib_files.size() < 5) {
        std::cerr << "[ERROR] Need at least 5 calibration images in " << calib_dir
                  << ", found " << calib_files.size() << "\n";
        return 1;
    }

    const cv::Size board_size(cols, rows);
    const double square_m = square_mm / 1000.0;
    std::vector<cv::Point3f> board_obj;
    board_obj.reserve(static_cast<size_t>(cols * rows));
    for (int r = 0; r < rows; ++r) {
        for (int c = 0; c < cols; ++c) {
            board_obj.emplace_back(static_cast<float>(c * square_m), static_cast<float>(r * square_m), 0.0f);
        }
    }

    std::vector<std::vector<cv::Point3f>> obj_points_list;
    std::vector<std::vector<cv::Point2f>> img_points_list;
    std::vector<fs::path> used_calib_files;
    cv::Size image_size;

    for (const auto& p : calib_files) {
        const cv::Mat img = cv::imread(p.string(), cv::IMREAD_COLOR);
        if (img.empty()) continue;
        if (image_size.width == 0) image_size = img.size();
        else if (img.size() != image_size) {
            std::cerr << "[WARN] Skipping " << p.filename() << " due to mismatched resolution\n";
            continue;
        }
        cv::Mat gray;
        cv::cvtColor(img, gray, cv::COLOR_BGR2GRAY);
        std::vector<cv::Point2f> corners;
        if (detectChessboard(gray, board_size, corners)) {
            obj_points_list.push_back(board_obj);
            img_points_list.push_back(corners);
            used_calib_files.push_back(p);
        } else {
            std::cerr << "[WARN] Chessboard not detected in calib image: " << p.filename() << "\n";
        }
    }

    if (used_calib_files.size() < 5) {
        std::cerr << "[ERROR] Only " << used_calib_files.size() << " valid calibration images detected.\n";
        return 1;
    }

    cv::Mat K = cv::Mat::eye(3, 3, CV_64F);
    cv::Mat D = cv::Mat::zeros(5, 1, CV_64F);
    std::vector<cv::Mat> rvecs, tvecs;
    const double overall_rms = cv::calibrateCamera(obj_points_list, img_points_list, image_size, K, D, rvecs, tvecs);

    if (!out_debug_dir.empty()) {
        fs::create_directories(out_debug_dir);
    }

    std::cout << std::fixed << std::setprecision(4);
    std::cout << "=== Camera Calibration Summary ===\n"
              << "Resolution   : " << image_size.width << " x " << image_size.height << "\n"
              << "Board        : " << cols << " x " << rows << " inner corners, " << square_mm << " mm\n"
              << "Calib images : " << used_calib_files.size() << " / " << calib_files.size() << "\n"
              << "Calib RMS    : " << overall_rms << " px\n"
              << "Camera Matrix:\n" << K << "\n"
              << "Dist Coeffs  : " << D.t() << "\n";

    std::cout << "--- Per-Image Calibration Set RMS ---\n";
    for (size_t i = 0; i < used_calib_files.size(); ++i) {
        std::vector<cv::Point2f> proj;
        const double rms_i = computeImageRMS(board_obj, img_points_list[i], rvecs[i], tvecs[i], K, D, proj);
        std::cout << "  [calib] " << std::left << std::setw(28) << used_calib_files[i].filename().string()
                  << " RMS = " << rms_i << " px\n";
        if (!out_debug_dir.empty()) {
            const cv::Mat raw = cv::imread(used_calib_files[i].string());
            saveDebugCorners(raw, img_points_list[i], proj, rms_i, fs::path(out_debug_dir) / ("calib_" + used_calib_files[i].filename().string()));
        }
    }

    double holdout_mean_rms = 0.0;
    if (!holdout_dir.empty()) {
        const auto holdout_files = collectImages(holdout_dir);
        std::cout << "--- Holdout Set Evaluation (" << holdout_files.size() << " files) ---\n";
        int valid_holdout = 0;
        for (const auto& p : holdout_files) {
            const cv::Mat img = cv::imread(p.string(), cv::IMREAD_COLOR);
            if (img.empty() || img.size() != image_size) continue;
            cv::Mat gray;
            cv::cvtColor(img, gray, cv::COLOR_BGR2GRAY);
            std::vector<cv::Point2f> corners;
            if (!detectChessboard(gray, board_size, corners)) {
                std::cerr << "[WARN] Chessboard not detected in holdout image: " << p.filename() << "\n";
                continue;
            }
            cv::Mat rvec, tvec;
            if (!cv::solvePnP(board_obj, corners, K, D, rvec, tvec)) {
                continue;
            }
            std::vector<cv::Point2f> proj;
            const double rms_h = computeImageRMS(board_obj, corners, rvec, tvec, K, D, proj);
            holdout_mean_rms += rms_h;
            ++valid_holdout;
            std::cout << "  [holdout] " << std::left << std::setw(26) << p.filename().string()
                      << " RMS = " << rms_h << " px\n";
            if (!out_debug_dir.empty()) {
                saveDebugCorners(img, corners, proj, rms_h, fs::path(out_debug_dir) / ("holdout_" + p.filename().string()));
            }
        }
        if (valid_holdout > 0) {
            holdout_mean_rms /= static_cast<double>(valid_holdout);
            std::cout << "Holdout Mean RMS (" << valid_holdout << " images): " << holdout_mean_rms << " px\n";
        }
    }

    pose_core::CameraModel model;
    model.image_width = image_size.width;
    model.image_height = image_size.height;
    model.camera_matrix = K;
    model.dist_coeffs = D;
    model.board_cols = cols;
    model.board_rows = rows;
    model.square_size_m = square_m;
    model.calib_rms = overall_rms;
    model.holdout_rms = holdout_mean_rms;

    if (fs::path(out_yaml).has_parent_path()) {
        fs::create_directories(fs::path(out_yaml).parent_path());
    }
    model.saveToYaml(out_yaml);
    std::cout << "Saved camera calibration to: " << out_yaml << "\n";
    return 0;
}
