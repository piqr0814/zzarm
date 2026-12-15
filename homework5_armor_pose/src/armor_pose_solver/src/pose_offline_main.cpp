#include "pose_core/camera_model.hpp"
#include "pose_core/pnp_solver.hpp"
#include "pose_core/pose_visualizer.hpp"

#include <opencv2/imgcodecs.hpp>
#include <yaml-cpp/yaml.h>

#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

namespace {

void printUsage(const char* prog) {
    std::cerr << "Usage: " << prog
              << " --camera-yaml <camera.yml> --detections-json <json> "
              << "[--image <img_path>] [--pose-config <pose_params.yaml>] "
              << "[--out-image <png>] [--out-json <json>]\n";
}

pose_core::ArmorGeometrySpec loadSpec(const std::string& path) {
    pose_core::ArmorGeometrySpec spec;
    if (path.empty()) return spec;
    const YAML::Node root = YAML::LoadFile(path);
    if (const YAML::Node g = root["armor_geometry"]) {
        if (g["small_width_m"]) spec.small_width_m = g["small_width_m"].as<double>();
        if (g["small_height_m"]) spec.small_height_m = g["small_height_m"].as<double>();
        if (g["large_width_m"]) spec.large_width_m = g["large_width_m"].as<double>();
        if (g["large_height_m"]) spec.large_height_m = g["large_height_m"].as<double>();
        if (g["auto_large_ratio_thresh"]) spec.auto_large_ratio_thresh = g["auto_large_ratio_thresh"].as<double>();
    }
    return spec;
}

/// yaml-cpp 支持标准 JSON 子集，可直接稳健解析 armor_offline_cli 与 save_sample 输出的 JSON
std::vector<pose_core::ArmorObservation> loadObservationsFromJson(const std::string& json_path) {
    const YAML::Node root = YAML::LoadFile(json_path);
    std::vector<pose_core::ArmorObservation> obs_list;
    const YAML::Node armors = root["armors"];
    if (!armors || !armors.IsSequence()) {
        return obs_list;
    }
    for (const auto& item : armors) {
        pose_core::ArmorObservation obs;
        obs.color = static_cast<uint8_t>(item["color"].as<int>(0));
        const YAML::Node corners = item["corners"];
        if (!corners || !corners.IsSequence() || corners.size() != 4) {
            continue;
        }
        for (size_t k = 0; k < 4; ++k) {
            obs.corners[k].x = corners[k]["x"].as<float>();
            obs.corners[k].y = corners[k]["y"].as<float>();
        }
        obs_list.push_back(obs);
    }
    return obs_list;
}

}  // namespace

int main(int argc, char** argv) {
    std::string camera_yaml;
    std::string detections_json;
    std::string image_path;
    std::string pose_config;
    std::string out_image;
    std::string out_json;

    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--camera-yaml" && i + 1 < argc) camera_yaml = argv[++i];
        else if (arg == "--detections-json" && i + 1 < argc) detections_json = argv[++i];
        else if (arg == "--image" && i + 1 < argc) image_path = argv[++i];
        else if (arg == "--pose-config" && i + 1 < argc) pose_config = argv[++i];
        else if (arg == "--out-image" && i + 1 < argc) out_image = argv[++i];
        else if (arg == "--out-json" && i + 1 < argc) out_json = argv[++i];
        else if (arg == "--help" || arg == "-h") { printUsage(argv[0]); return 0; }
        else { std::cerr << "Unknown arg: " << arg << "\n"; printUsage(argv[0]); return 2; }
    }

    if (camera_yaml.empty() || detections_json.empty()) {
        printUsage(argv[0]);
        return 2;
    }

    try {
        const auto camera = pose_core::CameraModel::loadFromYaml(camera_yaml);
        const auto spec = loadSpec(pose_config);
        const auto observations = loadObservationsFromJson(detections_json);
        const pose_core::ArmorPnPSolver solver(spec);
        const auto poses = solver.solveBatch(observations, camera);

        std::cout << std::fixed << std::setprecision(6);
        std::cout << "=== Offline Armor PnP Pose ===\n"
                  << "Observations : " << observations.size() << "\n"
                  << "Valid poses  : " << poses.size() << "\n";
        for (size_t i = 0; i < poses.size(); ++i) {
            const auto& p = poses[i];
            std::cout << "  Pose[" << i << "] color=" << (p.color == 0 ? "RED" : "BLUE")
                      << " type=" << (p.is_large ? "LARGE" : "SMALL")
                      << " rvec=[" << p.rvec[0] << ", " << p.rvec[1] << ", " << p.rvec[2] << "]"
                      << " tvec=[" << p.tvec[0] << ", " << p.tvec[1] << ", " << p.tvec[2] << "] m"
                      << " Z_c=" << p.z_depth_m << " m"
                      << " d=" << p.euclidean_dist_m << " m"
                      << " RMS=" << std::setprecision(4) << p.reprojection_rms << " px\n"
                      << std::setprecision(6);
        }

        if (!out_image.empty() && !image_path.empty()) {
            const cv::Mat img = cv::imread(image_path, cv::IMREAD_COLOR);
            if (img.empty()) {
                std::cerr << "[ERROR] Failed to decode image: " << image_path << "\n";
                return 1;
            }
            if (std::filesystem::path(out_image).has_parent_path()) {
                std::filesystem::create_directories(std::filesystem::path(out_image).parent_path());
            }
            const cv::Mat vis = pose_core::drawPoseDebug(img, poses, camera);
            if (!cv::imwrite(out_image, vis)) {
                std::cerr << "[ERROR] Failed to write debug image: " << out_image << "\n";
                return 3;
            }
        }

        if (!out_json.empty()) {
            if (std::filesystem::path(out_json).has_parent_path()) {
                std::filesystem::create_directories(std::filesystem::path(out_json).parent_path());
            }
            std::ofstream ofs(out_json);
            ofs << std::fixed << std::setprecision(6);
            ofs << "{\n  \"poses\": [\n";
            for (size_t i = 0; i < poses.size(); ++i) {
                const auto& p = poses[i];
                ofs << "    {\n"
                    << "      \"color\": " << static_cast<int>(p.color) << ",\n"
                    << "      \"is_large\": " << (p.is_large ? "true" : "false") << ",\n"
                    << "      \"rvec\": [" << p.rvec[0] << ", " << p.rvec[1] << ", " << p.rvec[2] << "],\n"
                    << "      \"tvec\": [" << p.tvec[0] << ", " << p.tvec[1] << ", " << p.tvec[2] << "],\n"
                    << "      \"z_depth_m\": " << p.z_depth_m << ",\n"
                    << "      \"euclidean_dist_m\": " << p.euclidean_dist_m << ",\n"
                    << "      \"reprojection_rms\": " << p.reprojection_rms << "\n"
                    << "    }" << (i + 1 < poses.size() ? "," : "") << "\n";
            }
            ofs << "  ]\n}\n";
        }
    } catch (const std::exception& e) {
        std::cerr << "[ERROR] " << e.what() << "\n";
        return 4;
    }
    return 0;
}
