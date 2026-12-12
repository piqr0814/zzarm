#include "armor_core/visualizer.hpp"

#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cstdio>

namespace armor_core {

cv::Mat drawDetections(
    const cv::Mat& raw_img,
    const DetectionResult& result,
    const std::string& mode_label) {
    if (raw_img.empty()) {
        return {};
    }

    // 必须使用独立副本绘图，严禁修改输入原图缓冲（讲义第 6.2 节）
    cv::Mat marked = raw_img.clone();

    for (size_t idx = 0; idx < result.armors.size(); ++idx) {
        const auto& armor = result.armors[idx];
        const cv::Scalar line_color = (armor.color == ArmorColor::RED)
                                          ? cv::Scalar(40, 60, 255)
                                          : cv::Scalar(255, 190, 30);
        const cv::Scalar text_bg = (armor.color == ArmorColor::RED)
                                       ? cv::Scalar(20, 20, 170)
                                       : cv::Scalar(160, 90, 10);

        for (int i = 0; i < 4; ++i) {
            cv::line(marked, armor.corners[i], armor.corners[(i + 1) % 4], line_color, 2, cv::LINE_AA);
        }
        cv::line(marked, armor.corners[0], armor.corners[2], line_color, 1, cv::LINE_AA);
        cv::line(marked, armor.corners[1], armor.corners[3], line_color, 1, cv::LINE_AA);

        for (int i = 0; i < 4; ++i) {
            cv::circle(marked, armor.corners[i], 4, cv::Scalar(0, 255, 255), -1, cv::LINE_AA);
            cv::circle(marked, armor.corners[i], 4, cv::Scalar(0, 0, 0), 1, cv::LINE_AA);

            // 按点位置外侧偏移标注 0~3 编号，避免遮挡灯条角点
            const int dx = (i == 0 || i == 3) ? -14 : 6;
            const int dy = (i == 0 || i == 1) ? -5 : 14;
            const cv::Point org(
                static_cast<int>(std::round(armor.corners[i].x)) + dx,
                static_cast<int>(std::round(armor.corners[i].y)) + dy);
            cv::putText(marked, std::to_string(i), org, cv::FONT_HERSHEY_SIMPLEX, 0.48, cv::Scalar(0, 0, 0), 3, cv::LINE_AA);
            cv::putText(marked, std::to_string(i), org, cv::FONT_HERSHEY_SIMPLEX, 0.48, cv::Scalar(0, 255, 255), 1, cv::LINE_AA);
        }

        char label_buf[96];
        std::snprintf(
            label_buf,
            sizeof(label_buf),
            "#%zu %s [%s]",
            idx,
            toString(armor.color).c_str(),
            armor.source.c_str());
        int baseline = 0;
        const cv::Size text_sz = cv::getTextSize(label_buf, cv::FONT_HERSHEY_SIMPLEX, 0.5, 1, &baseline);
        const int max_x = std::max(4, marked.cols - text_sz.width - 6);
        const int label_x = std::clamp(static_cast<int>(std::round(armor.corners[0].x)), 4, max_x);
        const int label_y = std::max(18, static_cast<int>(std::round(std::min(armor.corners[0].y, armor.corners[1].y))) - 12);
        const cv::Point label_org(label_x, label_y);
        cv::putText(marked, label_buf, label_org, cv::FONT_HERSHEY_SIMPLEX, 0.5, text_bg, 3, cv::LINE_AA);
        cv::putText(marked, label_buf, label_org, cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(255, 255, 255), 1, cv::LINE_AA);
    }

    char hud[128];
    std::snprintf(
        hud,
        sizeof(hud),
        "mode=%s | armors=%zu | t=%.2f ms",
        mode_label.c_str(),
        result.armors.size(),
        result.elapsed_ms);
    cv::putText(marked, hud, cv::Point(10, 24), cv::FONT_HERSHEY_SIMPLEX, 0.58, cv::Scalar(0, 0, 0), 3, cv::LINE_AA);
    cv::putText(marked, hud, cv::Point(10, 24), cv::FONT_HERSHEY_SIMPLEX, 0.58, cv::Scalar(80, 255, 80), 1, cv::LINE_AA);
    return marked;
}

}  // namespace armor_core
