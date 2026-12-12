#ifndef ARMOR_CORE_TYPES_HPP
#define ARMOR_CORE_TYPES_HPP

#include <array>
#include <cstdint>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

namespace armor_core {

/// 装甲板颜色枚举，与 armor_interfaces/msg/Armor 保持一致
enum class ArmorColor : uint8_t {
    RED = 0,
    BLUE = 1
};

/// 检测运行模式：传统规则 / 深度学习 / 混合（学习定位 + 传统精定点）
enum class DetectMode {
    TRADITIONAL,
    DEEP_LEARNING,
    HYBRID
};

inline std::string toString(ArmorColor color) {
    return color == ArmorColor::RED ? "RED" : "BLUE";
}

inline std::string toString(DetectMode mode) {
    switch (mode) {
        case DetectMode::TRADITIONAL:
            return "traditional";
        case DetectMode::DEEP_LEARNING:
            return "deep_learning";
        case DetectMode::HYBRID:
            return "hybrid";
    }
    return "unknown";
}

/// 单块装甲板结构化检测实例
/// corners 严格服从讲义第 1.2 节语义编号：
/// 0: 左灯条上端, 1: 右灯条上端, 2: 右灯条下端, 3: 左灯条下端
struct ArmorObject {
    ArmorColor color = ArmorColor::RED;
    std::array<cv::Point2f, 4> corners{};
    float confidence = 1.0f;
    int class_id = -1;
    bool refined_by_traditional = false;
    std::string source = "traditional";
};

/// 逐级通过表记录（对应讲义第 5.2 节）
struct StageRecord {
    std::string stage_name;
    int candidate_count = 0;
};

/// 冲突消解可审计日志（对应讲义第 3.3 节）
struct ConflictLog {
    std::string reason;
    int kept_index = -1;
    int suppressed_index = -1;
    float kept_metric = 0.0f;
    float suppressed_metric = 0.0f;
};

/// 单帧检测完整输出
struct DetectionResult {
    std::vector<ArmorObject> armors;
    std::vector<StageRecord> stages;
    std::vector<ConflictLog> conflict_logs;
    double elapsed_ms = 0.0;
};

}  // namespace armor_core

#endif  // ARMOR_CORE_TYPES_HPP
