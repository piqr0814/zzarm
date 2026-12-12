#include "armor_core/dl_detector.hpp"

#include <onnxruntime_cxx_api.h>
#include <opencv2/dnn.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cstring>
#include <stdexcept>
#include <vector>

namespace armor_core {

namespace {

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
    // 在常规直立/微倾姿态下，按 x 分左右灯条，再按 y 分上下端点，确保 0=左上,1=右上,2=右下,3=左下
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

DetectionResult DeepLearningDetector::detect(const cv::Mat& raw_img) const {
    DetectionResult result;
    if (raw_img.empty()) {
        return result;
    }

    const int H = impl_->input_h;
    const int W = impl_->input_w;

    // 1. Letterbox 缩放（保持纵横比），并记录 pad_x, pad_y, scale 以供坐标等变还原
    const float scale = std::min(static_cast<float>(W) / raw_img.cols, static_cast<float>(H) / raw_img.rows);
    const int nw = std::max(1, static_cast<int>(std::round(raw_img.cols * scale)));
    const int nh = std::max(1, static_cast<int>(std::round(raw_img.rows * scale)));
    const int pad_x = (W - nw) / 2;
    const int pad_y = (H - nh) / 2;

    cv::Mat canvas(H, W, CV_8UC3, cv::Scalar(impl_->params.pad_value, impl_->params.pad_value, impl_->params.pad_value));
    cv::Mat resized;
    cv::resize(raw_img, resized, cv::Size(nw, nh));
    resized.copyTo(canvas(cv::Rect(pad_x, pad_y, nw, nh)));
    cv::cvtColor(canvas, canvas, cv::COLOR_BGR2RGB);

    std::vector<float> input_f32(static_cast<size_t>(3) * H * W);
    const size_t plane = static_cast<size_t>(H) * W;
    for (int y = 0; y < H; ++y) {
        const cv::Vec3b* row_ptr = canvas.ptr<cv::Vec3b>(y);
        for (int x = 0; x < W; ++x) {
            const size_t idx = static_cast<size_t>(y) * W + x;
            input_f32[0 * plane + idx] = row_ptr[x][0] / 255.0f;
            input_f32[1 * plane + idx] = row_ptr[x][1] / 255.0f;
            input_f32[2 * plane + idx] = row_ptr[x][2] / 255.0f;
        }
    }

    Ort::MemoryInfo mem_info = Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);
    Ort::Value input_tensor{nullptr};
    std::vector<uint16_t> input_f16;
    if (impl_->input_type == ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT16) {
        input_f16.resize(input_f32.size());
        for (size_t i = 0; i < input_f32.size(); ++i) {
            input_f16[i] = floatToFp16(input_f32[i]);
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
            input_f32.data(),
            input_f32.size(),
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
    std::vector<float> out_data(static_cast<size_t>(rows) * cols);
    if (out_type == ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT16) {
        const uint16_t* raw_ptr = reinterpret_cast<const uint16_t*>(outputs[0].GetTensorData<Ort::Float16_t>());
        for (size_t i = 0; i < out_data.size(); ++i) {
            out_data[i] = fp16ToFloat(raw_ptr[i]);
        }
    } else {
        const float* raw_ptr = outputs[0].GetTensorData<float>();
        std::memcpy(out_data.data(), raw_ptr, out_data.size() * sizeof(float));
    }

    // 2. 解析 YOLOv8 21维输出：[0..3]=颜色(蓝,红,灰/白,紫), [4..12]=9类数字, [13..20]=4个关键点(x,y)
    std::vector<cv::Rect> boxes;
    std::vector<float> confidences;
    std::vector<ArmorObject> candidates;

    int conf_passed = 0;
    int valid_candidates = 0;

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

        // 模型原始关键点为逆时针（左上、左下、右下、右上），先按语义重排为 0:左上,1:右上,2:右下,3:左下
        std::array<cv::Point2f, 4> raw_pts;
        for (int p = 0; p < 4; ++p) {
            const float px = (out_data[(13 + p * 2) * cols + c] - pad_x) / scale;
            const float py = (out_data[(13 + p * 2 + 1) * cols + c] - pad_y) / scale;
            raw_pts[p] = cv::Point2f(px, py);
        }

        std::array<cv::Point2f, 4> ordered_pts = {raw_pts[0], raw_pts[3], raw_pts[2], raw_pts[1]};
        canonicalizeCorners(ordered_pts);

        bool out_of_bounds = false;
        float min_x = ordered_pts[0].x, max_x = ordered_pts[0].x;
        float min_y = ordered_pts[0].y, max_y = ordered_pts[0].y;
        for (const auto& pt : ordered_pts) {
            if (pt.x < 0.0f || pt.y < 0.0f ||
                pt.x >= static_cast<float>(raw_img.cols) ||
                pt.y >= static_cast<float>(raw_img.rows)) {
                out_of_bounds = true;
                break;
            }
            min_x = std::min(min_x, pt.x);
            max_x = std::max(max_x, pt.x);
            min_y = std::min(min_y, pt.y);
            max_y = std::max(max_y, pt.y);
        }
        if (out_of_bounds) {
            continue;
        }

        ++valid_candidates;
        ArmorObject obj;
        obj.color = (best_color == 1) ? ArmorColor::RED : ArmorColor::BLUE;
        obj.corners = ordered_pts;
        obj.confidence = best_cls_score;
        obj.class_id = best_cls;
        obj.source = "dl";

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

}  // namespace armor_core
