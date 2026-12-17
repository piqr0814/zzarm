/**
 * @file dl_detector.cpp
 * @brief 无状态深度学习装甲板检测器实现（ONNX Runtime C++，SIMD 预处理 + 180° 倒置补检）
 */

#include "armor_core/dl_detector.hpp"

#include <onnxruntime_cxx_api.h>
#include <opencv2/dnn.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <stdexcept>
#include <vector>

namespace armor_core {

namespace {

/// IEEE-754 float32 转 IEEE-754 float16（兼容半精度输入/输出 ONNX 模型）
uint16_t floatToFp16(float f) {
    uint32_t x = 0;
    std::memcpy(&x, &f, sizeof(float));
    const uint32_t sign = (x >> 16) & 0x8000u;
    int32_t exp = static_cast<int32_t>((x >> 23) & 0xffu) - 127 + 15;
    uint32_t mant = x & 0x007fffffu;
    if (exp <= 0) {
        if (exp < -10) {
            return static_cast<uint16_t>(sign);
        }
        mant = (mant | 0x00800000u) >> (1 - exp);
        return static_cast<uint16_t>(sign | (mant >> 13));
    }
    if (exp >= 31) {
        return static_cast<uint16_t>(sign | 0x7c00u);
    }
    return static_cast<uint16_t>(sign | (static_cast<uint32_t>(exp) << 10) | (mant >> 13));
}

/// IEEE-754 float16 转 float32
float fp16ToFloat(uint16_t h) {
    const uint32_t sign = static_cast<uint32_t>(h & 0x8000u) << 16;
    uint32_t exp = (h >> 10) & 0x1fu;
    uint32_t mant = h & 0x03ffu;
    uint32_t f = 0;
    if (exp == 0) {
        if (mant == 0) {
            f = sign;
        } else {
            exp = 127 - 14;
            while ((mant & 0x0400u) == 0) {
                mant <<= 1;
                --exp;
            }
            mant &= 0x03ffu;
            f = sign | (exp << 23) | (mant << 13);
        }
    } else if (exp == 31) {
        f = sign | 0x7f800000u | (mant << 13);
    } else {
        f = sign | ((exp - 15 + 127) << 23) | (mant << 13);
    }
    float out = 0.0f;
    std::memcpy(&out, &f, sizeof(float));
    return out;
}

/// 检验四点是否构成严格凸且顺时针（图像坐标系 Y 向下）的合法矩形拓扑
bool isConvexClockwiseQuad(const std::array<cv::Point2f, 4>& q) {
    float area2 = 0.0f;
    for (int i = 0; i < 4; ++i) {
        const cv::Point2f& a = q[i];
        const cv::Point2f& b = q[(i + 1) % 4];
        const cv::Point2f& c = q[(i + 2) % 4];
        const float cross = (b.x - a.x) * (c.y - b.y) - (b.y - a.y) * (c.x - b.x);
        if (cross <= 1e-2f) {
            return false;
        }
        area2 += a.x * b.y - b.x * a.y;
    }
    return area2 > 2.0f;
}

}  // namespace

struct DeepLearningDetector::Impl {
    DeepLearningParams params;
    Ort::Env env;
    std::unique_ptr<Ort::Session> session;
    std::string input_name;
    std::string output_name;
    std::vector<int64_t> input_shape;
    ONNXTensorElementDataType input_type = ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT;
    int input_h = 480;
    int input_w = 640;

    explicit Impl(const DeepLearningParams& p)
        : params(p), env(ORT_LOGGING_LEVEL_WARNING, "armor_dl") {
        if (params.model_path.empty()) {
            throw std::invalid_argument("Deep learning model_path is empty");
        }
        Ort::SessionOptions opts;
        opts.SetIntraOpNumThreads(std::max(1, params.num_threads));
        opts.SetGraphOptimizationLevel(GraphOptimizationLevel::ORT_ENABLE_ALL);

        session = std::make_unique<Ort::Session>(env, params.model_path.c_str(), opts);

        Ort::AllocatorWithDefaultOptions alloc;
        input_name = session->GetInputNameAllocated(0, alloc).get();
        output_name = session->GetOutputNameAllocated(0, alloc).get();

        // 先保存 TypeInfo 生命周期，再取 TensorTypeAndShapeInfo（防止临时对象悬空崩溃）
        auto type_info = session->GetInputTypeInfo(0);
        auto tensor_info = type_info.GetTensorTypeAndShapeInfo();
        input_shape = tensor_info.GetShape();
        input_type = tensor_info.GetElementType();
        if (input_shape.size() == 4) {
            input_h = (input_shape[2] > 0) ? static_cast<int>(input_shape[2]) : 480;
            input_w = (input_shape[3] > 0) ? static_cast<int>(input_shape[3]) : 640;
            input_shape[0] = 1;
            input_shape[1] = 3;
            input_shape[2] = input_h;
            input_shape[3] = input_w;
        }
    }
};

DeepLearningDetector::DeepLearningDetector(const DeepLearningParams& params)
    : impl_(std::make_unique<Impl>(params)) {}

DeepLearningDetector::~DeepLearningDetector() = default;

void DeepLearningDetector::canonicalizeCorners(std::array<cv::Point2f, 4>& corners) {
    // 常规直立/微倾工况兜底重排：按 x 分左右灯条，再按 y 分上下端点
    std::array<cv::Point2f, 4> sorted_x = corners;
    std::sort(sorted_x.begin(), sorted_x.end(), [](const cv::Point2f& a, const cv::Point2f& b) {
        return a.x < b.x;
    });

    cv::Point2f left_top = sorted_x[0];
    cv::Point2f left_bot = sorted_x[1];
    if (left_top.y > left_bot.y) {
        std::swap(left_top, left_bot);
    }

    cv::Point2f right_top = sorted_x[2];
    cv::Point2f right_bot = sorted_x[3];
    if (right_top.y > right_bot.y) {
        std::swap(right_top, right_bot);
    }

    corners = {left_top, right_top, right_bot, left_bot};
}

DetectionResult DeepLearningDetector::detectSinglePass(
    const cv::Mat& img,
    const char* source_tag) const {
    DetectionResult result;
    if (img.empty()) {
        return result;
    }

    const int H = impl_->input_h;
    const int W = impl_->input_w;

    // 1. Letterbox 缩放保持纵横比；线程局部复用的缓冲区避免每帧重复堆分配
    const float scale = std::min(static_cast<float>(W) / img.cols, static_cast<float>(H) / img.rows);
    const int nw = std::max(1, static_cast<int>(std::round(img.cols * scale)));
    const int nh = std::max(1, static_cast<int>(std::round(img.rows * scale)));
    const int pad_x = (W - nw) / 2;
    const int pad_y = (H - nh) / 2;

    thread_local cv::Mat canvas;
    thread_local cv::Mat resized;
    thread_local cv::Mat blob;
    thread_local std::vector<uint16_t> input_f16;
    thread_local std::vector<float> out_data;

    canvas.create(H, W, CV_8UC3);
    canvas.setTo(cv::Scalar(impl_->params.pad_value, impl_->params.pad_value, impl_->params.pad_value));
    cv::resize(img, resized, cv::Size(nw, nh));
    resized.copyTo(canvas(cv::Rect(pad_x, pad_y, nw, nh)));

    // 使用 OpenCV SIMD 向量化的 blobFromImage 一次性完成 BGR->RGB、/255 归一化与 NCHW 重排
    cv::dnn::blobFromImage(canvas, blob, 1.0 / 255.0, cv::Size(W, H), cv::Scalar(), true, false, CV_32F);
    const float* blob_ptr = blob.ptr<float>();
    const size_t total_in = static_cast<size_t>(3) * H * W;

    Ort::MemoryInfo mem_info = Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);
    Ort::Value input_tensor{nullptr};
    if (impl_->input_type == ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT16) {
        input_f16.resize(total_in);
        for (size_t i = 0; i < total_in; ++i) {
            input_f16[i] = floatToFp16(blob_ptr[i]);
        }
        input_tensor = Ort::Value::CreateTensor<Ort::Float16_t>(
            mem_info,
            reinterpret_cast<Ort::Float16_t*>(input_f16.data()),
            input_f16.size(),
            impl_->input_shape.data(),
            impl_->input_shape.size());
    } else {
        input_tensor = Ort::Value::CreateTensor<float>(
            mem_info,
            const_cast<float*>(blob_ptr),
            total_in,
            impl_->input_shape.data(),
            impl_->input_shape.size());
    }

    const char* in_names[] = {impl_->input_name.c_str()};
    const char* out_names[] = {impl_->output_name.c_str()};
    auto outputs = impl_->session->Run(Ort::RunOptions{nullptr}, in_names, &input_tensor, 1, out_names, 1);

    auto out_info = outputs[0].GetTensorTypeAndShapeInfo();
    auto out_shape = out_info.GetShape();
    auto out_type = out_info.GetElementType();
    if (out_shape.size() != 3 || out_shape[1] != 21) {
        throw std::runtime_error("Unexpected ONNX output tensor shape; expected [1, 21, N]");
    }

    const int rows = static_cast<int>(out_shape[1]);
    const int cols = static_cast<int>(out_shape[2]);
    out_data.resize(static_cast<size_t>(rows) * cols);
    if (out_type == ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT16) {
        const uint16_t* raw_ptr = reinterpret_cast<const uint16_t*>(outputs[0].GetTensorData<Ort::Float16_t>());
        for (size_t i = 0; i < out_data.size(); ++i) {
            out_data[i] = fp16ToFloat(raw_ptr[i]);
        }
    } else {
        const float* raw_ptr = outputs[0].GetTensorData<float>();
        std::memcpy(out_data.data(), raw_ptr, out_data.size() * sizeof(float));
    }

    // 2. 解析 YOLOv8 21 维输出：[0..3]=颜色(蓝,红,灰/白,紫), [4..12]=9类数字, [13..20]=4个关键点(x,y)
    std::vector<cv::Rect> boxes;
    std::vector<float> confidences;
    std::vector<ArmorObject> candidates;

    int conf_passed = 0;
    int valid_candidates = 0;
    const float margin = static_cast<float>(std::max(0.0, impl_->params.border_clamp_margin_px));
    const float max_x_img = static_cast<float>(img.cols - 1);
    const float max_y_img = static_cast<float>(img.rows - 1);

    for (int c = 0; c < cols; ++c) {
        int best_cls = 0;
        float best_cls_score = out_data[4 * cols + c];
        for (int k = 1; k < 9; ++k) {
            const float s = out_data[(4 + k) * cols + c];
            if (s > best_cls_score) {
                best_cls_score = s;
                best_cls = k;
            }
        }
        if (best_cls_score < static_cast<float>(impl_->params.conf_threshold)) {
            continue;
        }
        ++conf_passed;

        int best_color = 0;
        float best_color_score = out_data[0 * cols + c];
        for (int k = 1; k < 4; ++k) {
            const float s = out_data[k * cols + c];
            if (s > best_color_score) {
                best_color_score = s;
                best_color = k;
            }
        }

        // 模型颜色标签实测为：0=BLUE, 1=RED, 2=GRAY/WHITE, 3=PURPLE
        if (impl_->params.filter_purple && best_color >= 2) {
            continue;
        }

        // 模型原始关键点为逆时针（左上、左下、右下、右上），重排为顺时针 0:TL, 1:TR, 2:BR, 3:BL
        std::array<cv::Point2f, 4> raw_pts;
        bool far_out_of_bounds = false;
        for (int p = 0; p < 4; ++p) {
            const float px = (out_data[(13 + p * 2) * cols + c] - pad_x) / scale;
            const float py = (out_data[(13 + p * 2 + 1) * cols + c] - pad_y) / scale;
            if (px < -margin || py < -margin || px > max_x_img + margin || py > max_y_img + margin) {
                far_out_of_bounds = true;
                break;
            }
            raw_pts[p] = cv::Point2f(std::clamp(px, 0.0f, max_x_img), std::clamp(py, 0.0f, max_y_img));
        }
        if (far_out_of_bounds) {
            continue;
        }

        std::array<cv::Point2f, 4> ordered_pts = {raw_pts[0], raw_pts[3], raw_pts[2], raw_pts[1]};
        // 优先保留模型语义凸顺时针拓扑；仅当局部折叠或明显上下/左右颠倒时再用 x/y 规范化兜底
        const float top_mid_y = 0.5f * (ordered_pts[0].y + ordered_pts[1].y);
        const float bot_mid_y = 0.5f * (ordered_pts[2].y + ordered_pts[3].y);
        const float left_mid_x = 0.5f * (ordered_pts[0].x + ordered_pts[3].x);
        const float right_mid_x = 0.5f * (ordered_pts[1].x + ordered_pts[2].x);
        if (!isConvexClockwiseQuad(ordered_pts) || top_mid_y >= bot_mid_y || left_mid_x >= right_mid_x) {
            canonicalizeCorners(ordered_pts);
        }

        float min_x = ordered_pts[0].x, max_x = ordered_pts[0].x;
        float min_y = ordered_pts[0].y, max_y = ordered_pts[0].y;
        for (int p = 1; p < 4; ++p) {
            min_x = std::min(min_x, ordered_pts[p].x);
            max_x = std::max(max_x, ordered_pts[p].x);
            min_y = std::min(min_y, ordered_pts[p].y);
            max_y = std::max(max_y, ordered_pts[p].y);
        }

        ++valid_candidates;
        ArmorObject obj;
        obj.color = (best_color == 1) ? ArmorColor::RED : ArmorColor::BLUE;
        obj.corners = ordered_pts;
        obj.confidence = best_cls_score;
        obj.class_id = best_cls;
        obj.source = source_tag;

        candidates.push_back(obj);
        confidences.push_back(best_cls_score);
        boxes.emplace_back(
            static_cast<int>(std::floor(min_x)),
            static_cast<int>(std::floor(min_y)),
            std::max(1, static_cast<int>(std::ceil(max_x - min_x))),
            std::max(1, static_cast<int>(std::ceil(max_y - min_y))));
    }

    std::vector<int> indices;
    cv::dnn::NMSBoxes(
        boxes,
        confidences,
        static_cast<float>(impl_->params.conf_threshold),
        static_cast<float>(impl_->params.nms_threshold),
        indices);

    std::vector<bool> kept_flags(candidates.size(), false);
    for (int idx : indices) {
        if (idx >= 0 && idx < static_cast<int>(candidates.size())) {
            kept_flags[idx] = true;
            result.armors.push_back(candidates[idx]);
        }
    }

    for (size_t i = 0; i < candidates.size(); ++i) {
        if (!kept_flags[i]) {
            result.conflict_logs.push_back({
                "nms_suppressed",
                indices.empty() ? -1 : indices[0],
                static_cast<int>(i),
                indices.empty() ? 0.0f : confidences[indices[0]],
                confidences[i]
            });
        }
    }

    result.stages.push_back({"raw_anchors", cols});
    result.stages.push_back({"conf_filtered", conf_passed});
    result.stages.push_back({"color_and_bounds_valid", valid_candidates});
    result.stages.push_back({"final_nms", static_cast<int>(result.armors.size())});
    return result;
}

DetectionResult DeepLearningDetector::detect(const cv::Mat& raw_img) const {
    if (raw_img.empty()) {
        return {};
    }

    // 1. 正立优先推理：绝大多数正常场景直接命中返回，零额外耗时
    DetectionResult result = detectSinglePass(raw_img, "dl");
    if (!result.armors.empty() || !impl_->params.enable_180_fallback) {
        result.stages.push_back({"dl_180_fallback", 0});
        return result;
    }

    // 2. 方案一：正向零检出时将画面旋转 180° 补检（解决模型未见过倒置数字特征的漏检问题）
    thread_local cv::Mat flipped;
    cv::flip(raw_img, flipped, -1);  // code = -1 表示水平+垂直同时翻转（即 180° 旋转）
    DetectionResult flipped_res = detectSinglePass(flipped, "dl_180");

    const float w_max = static_cast<float>(raw_img.cols - 1);
    const float h_max = static_cast<float>(raw_img.rows - 1);
    for (auto& obj : flipped_res.armors) {
        // 等变逆映射回原图坐标：(x, y) = (W - 1 - x', H - 1 - y')
        std::array<cv::Point2f, 4> mapped;
        for (int k = 0; k < 4; ++k) {
            mapped[k] = cv::Point2f(w_max - obj.corners[k].x, h_max - obj.corners[k].y);
        }
        // 旋转 180° 后原图矩形语义对应 {BR', BL', TL', TR'} -> 0:TL, 1:TR, 2:BR, 3:BL
        obj.corners = {mapped[2], mapped[3], mapped[0], mapped[1]};
        result.armors.push_back(obj);
    }
    result.stages.push_back({"dl_180_fallback", static_cast<int>(result.armors.size())});
    return result;
}

}  // namespace armor_core
