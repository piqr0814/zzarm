/**
 * @file traditional_detector.cpp
 * @brief 无状态传统规则检测器与混合 ROI 精定点实现（仅依赖 OpenCV）
 *
 * 包含四项鲁棒性增强：
 *  1. fitLine 最小二乘主轴拟合并做轮廓投影，减轻轮廓毛刺引起的倾角误差；
 *  2. 去过曝白芯光晕判色（过滤接近全白饱和像素后再算 R-B），解决强曝光与逆光红蓝误判；
 *  3. 暗室数字对比度百分比拉伸，提升低曝光下数字贴纸 Otsu/Sobel 通过率；
 *  4. 混合模式 ROI 精修时交叉校验物理光晕颜色，自动纠偏逆光下模型的色标误判。
 */

#include "armor_core/traditional_detector.hpp"

#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>

namespace armor_core {

namespace {

constexpr float kRadToDeg = 57.2957795f;

struct PairCandidate {
    int left_id = -1;
    int right_id = -1;
    ArmorObject armor;
    float span = 0.0f;
    float geom_error = 0.0f;
    float pattern_score = 0.0f;
    bool suppressed = false;
};

/// 沿灯条主轴方向在原图灰度剖面上搜索局部最大梯度点，减小高阈值带来的端点向内收缩
void refineEndpointAlongAxis(
    const cv::Mat& gray_img,
    cv::Point2f& endpoint,
    const cv::Point2f& outward_unit_dir,
    float search_radius_px,
    double grad_ratio) {
    if (gray_img.empty()) {
        return;
    }
    const int steps = static_cast<int>(std::round(search_radius_px * 2.0f));
    if (steps < 2) {
        return;
    }

    auto sampleGray = [&](const cv::Point2f& p) -> float {
        const int x = std::clamp(static_cast<int>(std::round(p.x)), 0, gray_img.cols - 1);
        const int y = std::clamp(static_cast<int>(std::round(p.y)), 0, gray_img.rows - 1);
        return static_cast<float>(gray_img.at<uint8_t>(y, x));
    };

    float max_grad = 0.0f;
    cv::Point2f best_pt = endpoint;
    for (float s = -1.5f; s <= search_radius_px; s += 0.5f) {
        const cv::Point2f p_cur = endpoint + outward_unit_dir * s;
        const cv::Point2f p_in = p_cur - outward_unit_dir * 0.75f;
        const cv::Point2f p_out = p_cur + outward_unit_dir * 0.75f;
        const float grad = sampleGray(p_in) - sampleGray(p_out);
        if (grad > max_grad) {
            max_grad = grad;
            best_pt = p_cur;
        }
    }

    if (max_grad >= static_cast<float>(grad_ratio * 30.0)) {
        endpoint = best_pt;
    }
}

/// 由 minAreaRect 四个顶点直接计算相邻边长，规避 OpenCV width/height/angle 随倾角跳变的问题
void parseRotatedRectAxes(
    const cv::RotatedRect& rect,
    cv::Point2f& out_top,
    cv::Point2f& out_bottom,
    float& out_length,
    float& out_width,
    float& out_tilt_deg) {
    cv::Point2f pts[4];
    rect.points(pts);

    const float e0 = static_cast<float>(cv::norm(pts[1] - pts[0]));
    const float e1 = static_cast<float>(cv::norm(pts[2] - pts[1]));

    cv::Point2f m0, m1;
    if (e0 >= e1) {
        out_length = e0;
        out_width = e1;
        m0 = 0.5f * (pts[1] + pts[2]);
        m1 = 0.5f * (pts[3] + pts[0]);
    } else {
        out_length = e1;
        out_width = e0;
        m0 = 0.5f * (pts[0] + pts[1]);
        m1 = 0.5f * (pts[2] + pts[3]);
    }

    if (m0.y <= m1.y) {
        out_top = m0;
        out_bottom = m1;
    } else {
        out_top = m1;
        out_bottom = m0;
    }

    const cv::Point2f vec = out_bottom - out_top;
    out_tilt_deg = std::atan2(std::abs(vec.x), std::max(std::abs(vec.y), 1e-4f)) * kRadToDeg;
}

/// 利用轮廓点集做 L2 直线拟合，消除轮廓局部缺口/毛刺导致的主轴歪斜
void refineAxisWithFitLine(
    const std::vector<cv::Point>& contour,
    cv::Point2f& io_top,
    cv::Point2f& io_bottom,
    cv::Point2f& io_center,
    float& io_length,
    float& io_tilt_deg) {
    if (contour.size() < 6) {
        return;
    }
    cv::Vec4f line;
    cv::fitLine(contour, line, cv::DIST_L2, 0, 0.01, 0.01);
    cv::Point2f dir(line[0], line[1]);
    if (dir.y < 0.0f) {
        dir = -dir;  // 统一向下
    }

    const cv::Point2f rect_vec = io_bottom - io_top;
    const float rect_len = static_cast<float>(cv::norm(rect_vec));
    if (rect_len < 1e-3f) {
        return;
    }
    const cv::Point2f rect_dir = rect_vec / rect_len;
    // 若拟合方向与最小外接矩形长边偏差超过 ~25°（如过短接近方形），保守回退原结果
    if (dir.x * rect_dir.x + dir.y * rect_dir.y < 0.90f) {
        return;
    }

    const cv::Point2f anchor(line[2], line[3]);
    float s_min = std::numeric_limits<float>::max();
    float s_max = std::numeric_limits<float>::lowest();
    for (const auto& pt : contour) {
        const float dx = static_cast<float>(pt.x) - anchor.x;
        const float dy = static_cast<float>(pt.y) - anchor.y;
        const float s = dx * dir.x + dy * dir.y;
        s_min = std::min(s_min, s);
        s_max = std::max(s_max, s);
    }
    if (s_max - s_min < 2.0f) {
        return;
    }

    io_top = anchor + dir * s_min;
    io_bottom = anchor + dir * s_max;
    io_center = 0.5f * (io_top + io_bottom);
    io_length = s_max - s_min;
    io_tilt_deg = std::atan2(std::abs(dir.x), std::max(std::abs(dir.y), 1e-4f)) * kRadToDeg;
}

/// 利用模型预测的左右灯条窄局部带内的非过曝高亮像素做 R-B 投票，纠正强逆光/过曝导致的模型颜色误判
void verifyArmorColorByLightStrips(
    const cv::Mat& bgr_img,
    ArmorObject& armor,
    double color_diff_thresh) {
    if (bgr_img.empty()) {
        return;
    }

    auto sampleBarHaloRB = [&](const cv::Point2f& p_top, const cv::Point2f& p_bot, float& out_mean_rb) -> bool {
        const float bar_len = static_cast<float>(cv::norm(p_bot - p_top));
        if (bar_len < 3.0f) {
            return false;
        }
        const int pad_x = std::clamp(static_cast<int>(std::round(0.18f * bar_len)), 4, 24);
        const float min_x = std::min(p_top.x, p_bot.x);
        const float max_x = std::max(p_top.x, p_bot.x);
        const float min_y = std::min(p_top.y, p_bot.y) + 0.08f * bar_len;
        const float max_y = std::max(p_top.y, p_bot.y) - 0.08f * bar_len;

        const int x0 = std::max(0, static_cast<int>(std::floor(min_x)) - pad_x);
        const int x1 = std::min(bgr_img.cols, static_cast<int>(std::ceil(max_x)) + pad_x);
        const int y0 = std::max(0, static_cast<int>(std::floor(min_y)));
        const int y1 = std::min(bgr_img.rows, static_cast<int>(std::ceil(max_y)));
        if (x1 - x0 < 2 || y1 - y0 < 2) {
            return false;
        }

        double sum_rb = 0.0;
        int valid_cnt = 0;
        for (int r = y0; r < y1; ++r) {
            const cv::Vec3b* row_ptr = bgr_img.ptr<cv::Vec3b>(r);
            for (int c = x0; c < x1; ++c) {
                const uint8_t b = row_ptr[c][0];
                const uint8_t g = row_ptr[c][1];
                const uint8_t red = row_ptr[c][2];
                // 仅统计亮于暗底壳 (>=60) 且未全白饱和 (<242) 的灯条次亮芯与光晕边缘
                if (std::max({b, g, red}) >= 60 && !(b >= 242 && g >= 242 && red >= 242)) {
                    sum_rb += static_cast<double>(red) - static_cast<double>(b);
                    ++valid_cnt;
                }
            }
        }
        if (valid_cnt < 6) {
            return false;
        }
        out_mean_rb = static_cast<float>(sum_rb / static_cast<double>(valid_cnt));
        return true;
    };

    float rb_l = 0.0f;
    float rb_r = 0.0f;
    const bool ok_l = sampleBarHaloRB(armor.corners[0], armor.corners[3], rb_l);
    const bool ok_r = sampleBarHaloRB(armor.corners[1], armor.corners[2], rb_r);
    const float thr = static_cast<float>(color_diff_thresh);

    if (ok_l && ok_r) {
        const float avg_rb = 0.5f * (rb_l + rb_r);
        const bool same_sign = (rb_l > 0.0f && rb_r > 0.0f) || (rb_l < 0.0f && rb_r < 0.0f);
        const bool strong_avg = std::abs(avg_rb) >= thr && (same_sign || std::max(std::abs(rb_l), std::abs(rb_r)) >= 1.8f * thr);
        if (strong_avg) {
            armor.color = (avg_rb > 0.0f) ? ArmorColor::RED : ArmorColor::BLUE;
        }
    } else if (ok_l && std::abs(rb_l) >= 1.2f * thr) {
        armor.color = (rb_l > 0.0f) ? ArmorColor::RED : ArmorColor::BLUE;
    } else if (ok_r && std::abs(rb_r) >= 1.2f * thr) {
        armor.color = (rb_r > 0.0f) ? ArmorColor::RED : ArmorColor::BLUE;
    }
}

}  // namespace

TraditionalDetector::TraditionalDetector(const TraditionalParams& params)
    : params_(params) {}

std::vector<LightBar> TraditionalDetector::extractLightBars(
    const cv::Mat& bgr_img,
    const cv::Mat& gray_img,
    double threshold,
    double min_len,
    bool use_subpixel,
    int* out_raw_contour_count) const {
    cv::Mat binary;
    cv::threshold(gray_img, binary, threshold, 255.0, cv::THRESH_BINARY);

    if (params_.enable_morph && params_.morph_kernel_size >= 3) {
        const cv::Mat kernel = cv::getStructuringElement(
            cv::MORPH_RECT,
            cv::Size(params_.morph_kernel_size, params_.morph_kernel_size));
        cv::morphologyEx(binary, binary, cv::MORPH_CLOSE, kernel);
    }

    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(binary, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_NONE);
    if (out_raw_contour_count != nullptr) {
        *out_raw_contour_count = static_cast<int>(contours.size());
    }

    std::vector<LightBar> lights;
    int next_id = 0;

    for (const auto& contour : contours) {
        if (static_cast<int>(contour.size()) < params_.min_contour_points) {
            continue;
        }

        const cv::RotatedRect rect = cv::minAreaRect(contour);
        LightBar bar;
        bar.center = rect.center;
        parseRotatedRectAxes(rect, bar.top, bar.bottom, bar.length, bar.width, bar.tilt_deg);

        if (params_.enable_pca_axis) {
            refineAxisWithFitLine(contour, bar.top, bar.bottom, bar.center, bar.length, bar.tilt_deg);
        }

        if (bar.length < static_cast<float>(min_len)) {
            continue;
        }
        if (bar.width < static_cast<float>(params_.min_light_width)) {
            if (bar.width < 0.5f) {
                continue;
            }
        }

        const float ratio = bar.length / std::max(bar.width, 1.0f);
        if (ratio < static_cast<float>(params_.min_light_ratio) ||
            ratio > static_cast<float>(params_.max_light_ratio)) {
            continue;
        }
        if (bar.tilt_deg > static_cast<float>(params_.max_light_tilt_deg)) {
            continue;
        }

        // 外扩包络盒采样 R-B：若启用去白芯光晕判色，剔除过曝发白中心 (R,G,B>=242) 以免稀释色差
        cv::Rect bbox = cv::boundingRect(contour);
        const int pad = std::max(0, params_.color_sample_pad);
        bbox.x = std::max(0, bbox.x - pad);
        bbox.y = std::max(0, bbox.y - pad);
        bbox.width = std::min(bgr_img.cols - bbox.x, bbox.width + 2 * pad);
        bbox.height = std::min(bgr_img.rows - bbox.y, bbox.height + 2 * pad);
        if (bbox.width <= 0 || bbox.height <= 0) {
            continue;
        }

        const cv::Mat patch = bgr_img(bbox);
        double sum_rb_all = 0.0;
        double sum_rb_halo = 0.0;
        int halo_px = 0;
        const int total_px = patch.rows * patch.cols;
        for (int r = 0; r < patch.rows; ++r) {
            const cv::Vec3b* row_ptr = patch.ptr<cv::Vec3b>(r);
            for (int c = 0; c < patch.cols; ++c) {
                const uint8_t b = row_ptr[c][0];
                const uint8_t g = row_ptr[c][1];
                const uint8_t red = row_ptr[c][2];
                const double diff = static_cast<double>(red) - static_cast<double>(b);
                sum_rb_all += diff;
                if (!(red >= 242 && g >= 242 && b >= 242)) {
                    sum_rb_halo += diff;
                    ++halo_px;
                }
            }
        }

        const bool use_halo = params_.enable_halo_color && halo_px >= std::max(4, total_px / 10);
        const float mean_rb = use_halo
                                  ? static_cast<float>(sum_rb_halo / static_cast<double>(halo_px))
                                  : static_cast<float>(sum_rb_all / std::max(1, total_px));

        if (std::abs(mean_rb) < static_cast<float>(params_.color_diff_threshold)) {
            continue;  // 排除白色灯管、黑白方块等无明显红蓝倾向的干扰
        }

        bar.color_diff = mean_rb;
        bar.color = (mean_rb > 0.0f) ? ArmorColor::RED : ArmorColor::BLUE;

        if (use_subpixel) {
            const float vec_len = static_cast<float>(cv::norm(bar.bottom - bar.top));
            if (vec_len > 1e-3f) {
                const cv::Point2f down_dir = (bar.bottom - bar.top) / vec_len;
                const cv::Point2f up_dir = -down_dir;
                refineEndpointAlongAxis(gray_img, bar.top, up_dir, 2.5f, params_.gradient_threshold_ratio);
                refineEndpointAlongAxis(gray_img, bar.bottom, down_dir, 2.5f, params_.gradient_threshold_ratio);
                bar.center = 0.5f * (bar.top + bar.bottom);
                bar.length = static_cast<float>(cv::norm(bar.bottom - bar.top));
            }
        }

        bar.id = next_id++;
        lights.push_back(bar);
    }

    std::sort(lights.begin(), lights.end(), [](const LightBar& a, const LightBar& b) {
        return a.center.x < b.center.x;
    });
    return lights;
}

bool TraditionalDetector::checkInnerPattern(
    const cv::Mat& gray_img,
    const LightBar& left,
    const LightBar& right,
    float* out_score) const {
    if (!params_.enable_pattern_check) {
        if (out_score != nullptr) {
            *out_score = 1.0f;
        }
        return true;
    }

    const cv::Point2f l_dir = left.bottom - left.top;
    const cv::Point2f r_dir = right.bottom - right.top;

    // 装甲板数字贴纸纵向约为灯条高度的 2 倍，横向取内侧 [0.18, 0.82] 避开高亮灯条边缘
    const cv::Point2f l_ext_t = left.top - 0.5f * l_dir;
    const cv::Point2f l_ext_b = left.bottom + 0.5f * l_dir;
    const cv::Point2f r_ext_t = right.top - 0.5f * r_dir;
    const cv::Point2f r_ext_b = right.bottom + 0.5f * r_dir;

    const cv::Point2f src_pts[4] = {
        l_ext_t + 0.18f * (r_ext_t - l_ext_t),
        l_ext_t + 0.82f * (r_ext_t - l_ext_t),
        l_ext_b + 0.82f * (r_ext_b - l_ext_b),
        l_ext_b + 0.18f * (r_ext_b - l_ext_b)
    };

    for (const auto& pt : src_pts) {
        if (pt.x < -5.0f || pt.y < -5.0f ||
            pt.x > static_cast<float>(gray_img.cols) + 5.0f ||
            pt.y > static_cast<float>(gray_img.rows) + 5.0f) {
            return false;
        }
    }

    const cv::Point2f dst_pts[4] = {
        {0.0f, 0.0f},
        {27.0f, 0.0f},
        {27.0f, 27.0f},
        {0.0f, 27.0f}
    };

    const cv::Mat warp_mat = cv::getPerspectiveTransform(src_pts, dst_pts);
    cv::Mat patch;
    cv::warpPerspective(gray_img, patch, warp_mat, cv::Size(28, 28), cv::INTER_LINEAR, cv::BORDER_REPLICATE);

    // 1. 计算分位数 p05 / p95 与平均亮度（先用原始亮阶过滤全黑或过亮空白）
    std::vector<uint8_t> vals;
    vals.assign(patch.datastart, patch.dataend);
    std::sort(vals.begin(), vals.end());
    const double p05 = static_cast<double>(vals[static_cast<size_t>(0.05 * (vals.size() - 1))]);
    const double p95 = static_cast<double>(vals[static_cast<size_t>(0.95 * (vals.size() - 1))]);
    const double mean_gray = cv::mean(patch)[0];

    if (p95 < params_.pattern_min_p95 || mean_gray > params_.pattern_max_mean_gray) {
        return false;
    }

    // 对低曝光/暗光区域（如 p95 偏低但动态范围明显），做线性对比度拉伸增强笔画纹理
    cv::Mat eval_patch = patch;
    if (params_.enable_pattern_stretch && p95 < 140.0 && (p95 - p05) >= 20.0) {
        const double alpha = 255.0 / (p95 - p05);
        const double beta = -p05 * alpha;
        patch.convertTo(eval_patch, CV_8U, alpha, beta);
    }

    // 2. Otsu 分离贴纸亮笔画与暗底面，计算对比度与面积比
    cv::Mat otsu_bin;
    cv::threshold(eval_patch, otsu_bin, 0.0, 255.0, cv::THRESH_BINARY | cv::THRESH_OTSU);
    const int fg_count = cv::countNonZero(otsu_bin);
    const int total = eval_patch.rows * eval_patch.cols;
    const double fg_ratio = static_cast<double>(fg_count) / static_cast<double>(total);
    if (fg_ratio < params_.pattern_min_fg_ratio || fg_ratio > params_.pattern_max_fg_ratio) {
        return false;
    }

    cv::Mat bg_mask;
    cv::bitwise_not(otsu_bin, bg_mask);
    const double fg_mean = (fg_count > 0) ? cv::mean(eval_patch, otsu_bin)[0] : 0.0;
    const double bg_mean = (fg_count < total) ? cv::mean(eval_patch, bg_mask)[0] : 0.0;
    const double contrast = fg_mean - bg_mean;
    if (contrast < params_.pattern_min_contrast) {
        return false;
    }

    // 3. Sobel 笔画梯度能量，排除平滑高光或场外单调渐变背景
    cv::Mat gx, gy, mag;
    cv::Sobel(eval_patch, gx, CV_32F, 1, 0, 3);
    cv::Sobel(eval_patch, gy, CV_32F, 0, 1, 3);
    cv::magnitude(gx, gy, mag);
    const double grad_mean = cv::mean(mag)[0];
    if (grad_mean < params_.pattern_min_grad) {
        return false;
    }

    if (out_score != nullptr) {
        const double norm_c = std::min(1.0, contrast / 150.0);
        const double norm_g = std::min(1.0, grad_mean / 180.0);
        *out_score = static_cast<float>(0.5 * norm_c + 0.5 * norm_g);
    }
    return true;
}

DetectionResult TraditionalDetector::detect(const cv::Mat& raw_img) const {
    DetectionResult result;
    if (raw_img.empty()) {
        return result;
    }

    cv::Mat gray_img;
    cv::cvtColor(raw_img, gray_img, cv::COLOR_BGR2GRAY);

    int raw_contour_count = 0;
    const std::vector<LightBar> lights = extractLightBars(
        raw_img,
        gray_img,
        params_.binary_threshold,
        params_.min_light_length,
        params_.enable_subpixel_endpoint,
        &raw_contour_count);

    result.stages.push_back({"threshold_contours", raw_contour_count});
    result.stages.push_back({"single_lightbars", static_cast<int>(lights.size())});

    // 双灯条无量纲几何配对
    std::vector<PairCandidate> geom_pairs;
    for (size_t i = 0; i < lights.size(); ++i) {
        for (size_t j = i + 1; j < lights.size(); ++j) {
            const auto& L = lights[i];
            const auto& R = lights[j];
            if (L.color != R.color) {
                continue;
            }

            const float avg_len = 0.5f * (L.length + R.length);
            if (avg_len < 1e-3f) {
                continue;
            }

            const float len_ratio = std::max(L.length, R.length) / std::max(std::min(L.length, R.length), 1e-3f);
            if (len_ratio > static_cast<float>(params_.max_len_ratio)) {
                continue;
            }

            const cv::Point2f l_vec = (L.bottom - L.top) / std::max(L.length, 1e-3f);
            const cv::Point2f r_vec = (R.bottom - R.top) / std::max(R.length, 1e-3f);
            const float dot_lr = std::clamp(l_vec.x * r_vec.x + l_vec.y * r_vec.y, -1.0f, 1.0f);
            const float angle_diff_deg = std::acos(dot_lr) * kRadToDeg;
            if (angle_diff_deg > static_cast<float>(params_.max_angle_diff_deg)) {
                continue;
            }

            const float y_diff_ratio = std::abs(L.center.y - R.center.y) / avg_len;
            if (y_diff_ratio > static_cast<float>(params_.max_y_diff_ratio)) {
                continue;
            }

            const cv::Point2f c_diff = R.center - L.center;
            const float dist = static_cast<float>(cv::norm(c_diff));
            const float armor_ratio = dist / avg_len;
            if (armor_ratio < static_cast<float>(params_.min_armor_ratio) ||
                armor_ratio > static_cast<float>(params_.max_armor_ratio)) {
                continue;
            }

            const float armor_tilt_deg = std::atan2(std::abs(c_diff.y), std::max(std::abs(c_diff.x), 1e-3f)) * kRadToDeg;
            if (armor_tilt_deg > static_cast<float>(params_.max_armor_tilt_deg)) {
                continue;
            }

            const cv::Point2f avg_bar_dir = (l_vec + r_vec);
            const float bar_norm = static_cast<float>(cv::norm(avg_bar_dir));
            const cv::Point2f bar_unit = (bar_norm > 1e-3f) ? (avg_bar_dir / bar_norm) : cv::Point2f(0.0f, 1.0f);
            const cv::Point2f center_unit = c_diff / std::max(dist, 1e-3f);
            const float cos_ortho = std::clamp(std::abs(bar_unit.x * center_unit.x + bar_unit.y * center_unit.y), 0.0f, 1.0f);
            const float rect_error_deg = std::abs(90.0f - std::acos(cos_ortho) * kRadToDeg);
            if (rect_error_deg > static_cast<float>(params_.max_rect_error_deg)) {
                continue;
            }

            PairCandidate cand;
            cand.left_id = L.id;
            cand.right_id = R.id;
            cand.span = dist;
            cand.geom_error = (len_ratio - 1.0f) + (angle_diff_deg / 15.0f) + y_diff_ratio + (rect_error_deg / 15.0f);
            cand.armor.color = L.color;
            // 严格服从接口契约：0 左上，1 右上，2 右下，3 左下
            cand.armor.corners = {L.top, R.top, R.bottom, L.bottom};
            cand.armor.source = "traditional";
            geom_pairs.push_back(cand);
        }
    }

    result.stages.push_back({"geometric_pairs", static_cast<int>(geom_pairs.size())});

    // 末级独立新证据：两灯条间数字图案校验
    std::vector<PairCandidate> pattern_passed;
    for (auto& cand : geom_pairs) {
        auto it_l = std::find_if(lights.begin(), lights.end(), [&](const LightBar& b) { return b.id == cand.left_id; });
        auto it_r = std::find_if(lights.begin(), lights.end(), [&](const LightBar& b) { return b.id == cand.right_id; });
        if (it_l == lights.end() || it_r == lights.end()) {
            continue;
        }
        float p_score = 0.0f;
        if (!checkInnerPattern(gray_img, *it_l, *it_r, &p_score)) {
            continue;
        }
        cand.pattern_score = p_score;
        cand.armor.confidence = std::clamp(0.65f + 0.35f * p_score - 0.1f * cand.geom_error, 0.1f, 0.99f);
        pattern_passed.push_back(cand);
    }

    result.stages.push_back({"pattern_verified", static_cast<int>(pattern_passed.size())});

    // 确定性部件独占冲突消解（避免同侧共享灯条产生大跨度假装甲板）
    for (size_t i = 0; i < pattern_passed.size(); ++i) {
        if (pattern_passed[i].suppressed) {
            continue;
        }
        for (size_t j = i + 1; j < pattern_passed.size(); ++j) {
            if (pattern_passed[j].suppressed) {
                continue;
            }
            const auto& a = pattern_passed[i];
            const auto& b = pattern_passed[j];
            const bool share_same_side = (a.left_id == b.left_id) || (a.right_id == b.right_id);
            const bool share_middle = (a.left_id == b.right_id) || (a.right_id == b.left_id);
            if (!share_same_side && !share_middle) {
                continue;
            }

            bool suppress_j = false;
            std::string reason;
            float kept_m = 0.0f;
            float supp_m = 0.0f;
            if (share_same_side) {
                suppress_j = (a.span <= b.span);
                reason = "shared_same_side_lightbar_keep_smaller_span";
                kept_m = suppress_j ? a.span : b.span;
                supp_m = suppress_j ? b.span : a.span;
            } else {
                suppress_j = (a.geom_error <= b.geom_error);
                reason = "shared_middle_lightbar_keep_lower_geom_error";
                kept_m = suppress_j ? a.geom_error : b.geom_error;
                supp_m = suppress_j ? b.geom_error : a.geom_error;
            }

            if (suppress_j) {
                pattern_passed[j].suppressed = true;
                result.conflict_logs.push_back({reason, static_cast<int>(i), static_cast<int>(j), kept_m, supp_m});
            } else {
                pattern_passed[i].suppressed = true;
                result.conflict_logs.push_back({reason, static_cast<int>(j), static_cast<int>(i), kept_m, supp_m});
                break;
            }
        }
    }

    for (const auto& cand : pattern_passed) {
        if (!cand.suppressed) {
            result.armors.push_back(cand.armor);
        }
    }
    result.stages.push_back({"final_armors", static_cast<int>(result.armors.size())});
    return result;
}

bool TraditionalDetector::refineCornersInROI(
    const cv::Mat& raw_img,
    const HybridParams& hybrid_cfg,
    ArmorObject& armor) const {
    if (raw_img.empty()) {
        return false;
    }

    // 即便后续因强光背景粘连回退到网络原始坐标，仍可先用窄灯条光晕 R-B 核验并纠正逆光误判色
    if (hybrid_cfg.enable_halo_color_verify) {
        verifyArmorColorByLightStrips(raw_img, armor, params_.color_diff_threshold);
    }

    const cv::Point2f& tl = armor.corners[0];
    const cv::Point2f& tr = armor.corners[1];
    const cv::Point2f& br = armor.corners[2];
    const cv::Point2f& bl = armor.corners[3];

    const float avg_light_len = 0.5f * (static_cast<float>(cv::norm(bl - tl)) + static_cast<float>(cv::norm(br - tr)));
    if (avg_light_len < 3.0f) {
        return false;
    }

    float min_x = tl.x, max_x = tl.x, min_y = tl.y, max_y = tl.y;
    for (int i = 1; i < 4; ++i) {
        min_x = std::min(min_x, armor.corners[i].x);
        max_x = std::max(max_x, armor.corners[i].x);
        min_y = std::min(min_y, armor.corners[i].y);
        max_y = std::max(max_y, armor.corners[i].y);
    }

    const float w = max_x - min_x;
    const float h = max_y - min_y;
    const int x0 = std::max(0, static_cast<int>(std::floor(min_x - w * hybrid_cfg.roi_expand_x)));
    const int y0 = std::max(0, static_cast<int>(std::floor(min_y - h * hybrid_cfg.roi_expand_y)));
    const int x1 = std::min(raw_img.cols, static_cast<int>(std::ceil(max_x + w * hybrid_cfg.roi_expand_x)));
    const int y1 = std::min(raw_img.rows, static_cast<int>(std::ceil(max_y + h * hybrid_cfg.roi_expand_y)));

    if (x1 - x0 < 8 || y1 - y0 < 6) {
        return false;
    }

    const cv::Rect roi_rect(x0, y0, x1 - x0, y1 - y0);
    const cv::Mat roi_bgr = raw_img(roi_rect);
    cv::Mat roi_gray;
    cv::cvtColor(roi_bgr, roi_gray, cv::COLOR_BGR2GRAY);

    // 自适应下限：对极暗或极远小灯条，取配置阈值与 ROI p98 的 65% 的较小值，避免过暗丢失
    std::vector<uint8_t> roi_vals(roi_gray.datastart, roi_gray.dataend);
    std::sort(roi_vals.begin(), roi_vals.end());
    const double roi_p98 = static_cast<double>(roi_vals[static_cast<size_t>(0.98 * (roi_vals.size() - 1))]);
    const double eff_thresh = std::max(60.0, std::min(hybrid_cfg.roi_binary_threshold, roi_p98 * 0.65));

    const double min_roi_len = std::max(hybrid_cfg.min_roi_light_length, static_cast<double>(avg_light_len * 0.45));
    const std::vector<LightBar> roi_lights = extractLightBars(
        roi_bgr,
        roi_gray,
        eff_thresh,
        min_roi_len,
        params_.enable_subpixel_endpoint,
        nullptr);

    const LightBar* best_left = nullptr;
    const LightBar* best_right = nullptr;
    float min_dist_l = std::numeric_limits<float>::max();
    float min_dist_r = std::numeric_limits<float>::max();
    const cv::Point2f roi_offset(static_cast<float>(roi_rect.x), static_cast<float>(roi_rect.y));

    for (const auto& bar : roi_lights) {
        // 未开启物理光晕交叉校色时，沿用模型色标过滤杂散异色灯条
        if (!hybrid_cfg.enable_halo_color_verify && bar.color != armor.color) {
            continue;
        }
        const cv::Point2f global_top = bar.top + roi_offset;
        const cv::Point2f global_bot = bar.bottom + roi_offset;
        const float dl = static_cast<float>(cv::norm(tl - global_top) + cv::norm(bl - global_bot));
        if (dl < min_dist_l) {
            min_dist_l = dl;
            best_left = &bar;
        }
        const float dr = static_cast<float>(cv::norm(tr - global_top) + cv::norm(br - global_bot));
        if (dr < min_dist_r) {
            min_dist_r = dr;
            best_right = &bar;
        }
    }

    if (best_left == nullptr || best_right == nullptr || best_left->id == best_right->id) {
        return false;
    }

    const std::array<cv::Point2f, 4> candidate_corners = {
        best_left->top + roi_offset,
        best_right->top + roi_offset,
        best_right->bottom + roi_offset,
        best_left->bottom + roi_offset
    };

    // 校验精修前后四点偏移是否仍在安全阈值内，超出则回退网络原始坐标
    const float max_allowed_shift = std::min(
        static_cast<float>(hybrid_cfg.max_refine_shift_px),
        static_cast<float>(hybrid_cfg.max_refine_shift_ratio) * avg_light_len);

    for (int i = 0; i < 4; ++i) {
        const float shift = static_cast<float>(cv::norm(candidate_corners[i] - armor.corners[i]));
        if (shift > max_allowed_shift) {
            return false;
        }
    }

    // 交叉校色：当两根匹配物理灯条颜色一致且光晕 R-B 均显著大于阈值时，可纠偏模型在逆光/过曝下的红蓝误判
    if (hybrid_cfg.enable_halo_color_verify && best_left->color == best_right->color) {
        const float min_abs_rb = std::min(std::abs(best_left->color_diff), std::abs(best_right->color_diff));
        if (min_abs_rb >= static_cast<float>(params_.color_diff_threshold * 1.2)) {
            armor.color = best_left->color;
        }
    } else if (best_left->color != armor.color || best_right->color != armor.color) {
        return false;
    }

    armor.corners = candidate_corners;
    return true;
}

}  // namespace armor_core
