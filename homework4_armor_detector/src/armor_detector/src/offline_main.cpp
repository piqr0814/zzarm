#include "armor_core/armor_detector.hpp"
#include "armor_core/config.hpp"
#include "armor_core/visualizer.hpp"

#include <opencv2/imgcodecs.hpp>

#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <string>

namespace {

void printUsage(const char* prog) {
    std::cerr << "Usage: " << prog << " --image <path> --config <yaml> "
              << "[--mode traditional|deep_learning|hybrid] "
              << "[--out-image <path>] [--out-json <path>]\n";
}

std::string jsonEscape(const std::string& s) {
    std::string out;
    out.reserve(s.size());
    for (char c : s) {
        if (c == '"' || c == '\\') {
            out.push_back('\\');
        }
        out.push_back(c);
    }
    return out;
}

}  // namespace

int main(int argc, char** argv) {
    std::string image_path;
    std::string config_path;
    std::string mode_override;
    std::string out_image_path;
    std::string out_json_path;

    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--image" && i + 1 < argc) {
            image_path = argv[++i];
        } else if (arg == "--config" && i + 1 < argc) {
            config_path = argv[++i];
        } else if (arg == "--mode" && i + 1 < argc) {
            mode_override = argv[++i];
        } else if (arg == "--out-image" && i + 1 < argc) {
            out_image_path = argv[++i];
        } else if (arg == "--out-json" && i + 1 < argc) {
            out_json_path = argv[++i];
        } else if (arg == "--help" || arg == "-h") {
            printUsage(argv[0]);
            return 0;
        } else {
            std::cerr << "Unknown argument: " << arg << "\n";
            printUsage(argv[0]);
            return 2;
        }
    }

    if (image_path.empty() || config_path.empty()) {
        printUsage(argv[0]);
        return 2;
    }

    // 读图失败或图像为空属于输入异常，不能混作 n = 0（讲义第 1.2 节）
    const cv::Mat raw_img = cv::imread(image_path, cv::IMREAD_COLOR);
    if (raw_img.empty()) {
        std::cerr << "[ERROR] Failed to decode or read non-empty image: " << image_path << "\n";
        return 1;
    }

    try {
        const armor_core::DetectorConfig cfg = armor_core::DetectorConfig::loadFromYaml(config_path, mode_override);
        const armor_core::ArmorDetector detector(cfg);
        const armor_core::DetectionResult res = detector.detect(raw_img);
        const std::string mode_name = armor_core::toString(cfg.mode);

        std::cout << "=== Offline Armor Detection ===\n"
                  << "Image      : " << image_path << " (" << raw_img.cols << "x" << raw_img.rows << ")\n"
                  << "Mode       : " << mode_name << "\n"
                  << "Elapsed    : " << std::fixed << std::setprecision(3) << res.elapsed_ms << " ms\n"
                  << "Detected n : " << res.armors.size() << "\n";

        std::cout << "--- Stage Funnel ---\n";
        for (const auto& s : res.stages) {
            std::cout << "  " << std::left << std::setw(26) << s.stage_name << ": " << s.candidate_count << "\n";
        }

        if (!res.conflict_logs.empty()) {
            std::cout << "--- Conflict Resolution Audit ---\n";
            for (const auto& c : res.conflict_logs) {
                std::cout << "  reason=" << c.reason
                          << " kept=" << c.kept_index << "(" << c.kept_metric << ")"
                          << " suppressed=" << c.suppressed_index << "(" << c.suppressed_metric << ")\n";
            }
        }

        for (size_t i = 0; i < res.armors.size(); ++i) {
            const auto& a = res.armors[i];
            std::cout << "  Armor[" << i << "] color=" << armor_core::toString(a.color)
                      << " (" << static_cast<int>(a.color) << ")"
                      << " source=" << a.source
                      << " conf=" << std::setprecision(3) << a.confidence << " corners=[";
            for (int k = 0; k < 4; ++k) {
                std::cout << "(" << std::setprecision(2) << a.corners[k].x << "," << a.corners[k].y << ")";
                if (k < 3) {
                    std::cout << ", ";
                }
            }
            std::cout << "]\n";
        }

        if (!out_image_path.empty()) {
            const std::filesystem::path out_p(out_image_path);
            if (out_p.has_parent_path()) {
                std::filesystem::create_directories(out_p.parent_path());
            }
            const cv::Mat marked = armor_core::drawDetections(raw_img, res, mode_name);
            if (!cv::imwrite(out_image_path, marked)) {
                std::cerr << "[ERROR] Failed to write output image: " << out_image_path << "\n";
                return 3;
            }
        }

        if (!out_json_path.empty()) {
            const std::filesystem::path json_p(out_json_path);
            if (json_p.has_parent_path()) {
                std::filesystem::create_directories(json_p.parent_path());
            }
            std::ofstream ofs(out_json_path);
            ofs << std::fixed << std::setprecision(4);
            ofs << "{\n"
                << "  \"image\": \"" << jsonEscape(image_path) << "\",\n"
                << "  \"width\": " << raw_img.cols << ",\n"
                << "  \"height\": " << raw_img.rows << ",\n"
                << "  \"mode\": \"" << mode_name << "\",\n"
                << "  \"elapsed_ms\": " << res.elapsed_ms << ",\n"
                << "  \"stages\": [\n";
            for (size_t i = 0; i < res.stages.size(); ++i) {
                ofs << "    {\"stage\": \"" << jsonEscape(res.stages[i].stage_name) << "\", \"count\": "
                    << res.stages[i].candidate_count << "}" << (i + 1 < res.stages.size() ? "," : "") << "\n";
            }
            ofs << "  ],\n  \"armors\": [\n";
            for (size_t i = 0; i < res.armors.size(); ++i) {
                const auto& a = res.armors[i];
                ofs << "    {\n"
                    << "      \"color\": " << static_cast<int>(a.color) << ",\n"
                    << "      \"color_name\": \"" << armor_core::toString(a.color) << "\",\n"
                    << "      \"source\": \"" << jsonEscape(a.source) << "\",\n"
                    << "      \"confidence\": " << a.confidence << ",\n"
                    << "      \"refined_by_traditional\": " << (a.refined_by_traditional ? "true" : "false") << ",\n"
                    << "      \"corners\": [";
                for (int k = 0; k < 4; ++k) {
                    ofs << "{\"x\": " << a.corners[k].x << ", \"y\": " << a.corners[k].y << "}"
                        << (k < 3 ? ", " : "");
                }
                ofs << "]\n    }" << (i + 1 < res.armors.size() ? "," : "") << "\n";
            }
            ofs << "  ]\n}\n";
        }
    } catch (const std::exception& e) {
        std::cerr << "[ERROR] " << e.what() << "\n";
        return 4;
    }

    return 0;
}
