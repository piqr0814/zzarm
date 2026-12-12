#include "armor_core/armor_detector.hpp"
#include "armor_core/config.hpp"
#include "armor_core/visualizer.hpp"

#include "armor_interfaces/msg/armor.hpp"
#include "armor_interfaces/msg/armor_array.hpp"

#include <cv_bridge/cv_bridge.h>
#include <opencv2/imgcodecs.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_srvs/srv/trigger.hpp>

#include <atomic>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <memory>
#include <string>

class ArmorDetectorNode : public rclcpp::Node {
public:
    ArmorDetectorNode() : Node("armor_detector_node") {
        config_path_ = this->declare_parameter<std::string>("config_path", "");
        mode_override_ = this->declare_parameter<std::string>("mode", "");
        image_topic_ = this->declare_parameter<std::string>("image_topic", "/camera/image_raw");
        armor_topic_ = this->declare_parameter<std::string>("armor_topic", "/armor_detector/armors");
        result_image_topic_ = this->declare_parameter<std::string>("result_image_topic", "/armor_detector/result_image");
        sample_dir_ = this->declare_parameter<std::string>("sample_dir", "/tmp/armor_samples");

        if (config_path_.empty()) {
            RCLCPP_FATAL(this->get_logger(), "Parameter 'config_path' must not be empty.");
            throw std::invalid_argument("config_path is empty");
        }

        const auto cfg = armor_core::DetectorConfig::loadFromYaml(config_path_, mode_override_);
        mode_label_ = armor_core::toString(cfg.mode);
        detector_ = std::make_unique<armor_core::ArmorDetector>(cfg);

        // 讲义第 6.3 节硬性要求：原图订阅 QoS 必须显式设为 SensorDataQoS().keep_last(1)
        // 发布端使用 KeepLast(1).reliable()：既不积帧，又兼容默认 rqt_image_view、ros2 topic hz/delay 及 BEST_EFFORT 订阅者
        const auto sub_qos = rclcpp::SensorDataQoS().keep_last(1);
        const auto armor_pub_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable();
        const auto img_pub_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable();

        armor_pub_ = this->create_publisher<armor_interfaces::msg::ArmorArray>(armor_topic_, armor_pub_qos);
        result_img_pub_ = this->create_publisher<sensor_msgs::msg::Image>(result_image_topic_, img_pub_qos);
        image_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
            image_topic_,
            sub_qos,
            std::bind(&ArmorDetectorNode::imageCallback, this, std::placeholders::_1));

        save_sample_srv_ = this->create_service<std_srvs::srv::Trigger>(
            "/armor_detector/save_sample",
            std::bind(&ArmorDetectorNode::onSaveSample, this, std::placeholders::_1, std::placeholders::_2));

        RCLCPP_INFO(
            this->get_logger(),
            "armor_detector_node ready: mode=%s | sub=%s (SensorDataQoS keep_last(1)) | pub_armors=%s | pub_img=%s",
            mode_label_.c_str(),
            image_topic_.c_str(),
            armor_topic_.c_str(),
            result_image_topic_.c_str());
    }

private:
    void onSaveSample(
        const std::shared_ptr<std_srvs::srv::Trigger::Request>,
        std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
        save_next_sample_.store(true, std::memory_order_release);
        response->success = true;
        response->message = "Armed single-frame synchronous capture into " + sample_dir_;
    }

    void writeSyncSample(
        const cv::Mat& original,
        const cv::Mat& marked,
        const armor_interfaces::msg::ArmorArray& msg) {
        std::filesystem::create_directories(sample_dir_);
        const std::string orig_path = sample_dir_ + "/sample_original.png";
        const std::string mark_path = sample_dir_ + "/sample_marked.png";
        const std::string meta_path = sample_dir_ + "/sample_meta.json";

        const bool ok1 = cv::imwrite(orig_path, original);
        const bool ok2 = cv::imwrite(mark_path, marked);

        std::ofstream ofs(meta_path);
        ofs << std::fixed << std::setprecision(4);
        ofs << "{\n"
            << "  \"mode\": \"" << mode_label_ << "\",\n"
            << "  \"header\": {\n"
            << "    \"stamp_sec\": " << msg.header.stamp.sec << ",\n"
            << "    \"stamp_nanosec\": " << msg.header.stamp.nanosec << ",\n"
            << "    \"frame_id\": \"" << msg.header.frame_id << "\"\n"
            << "  },\n"
            << "  \"armors\": [\n";
        for (size_t i = 0; i < msg.armors.size(); ++i) {
            const auto& a = msg.armors[i];
            ofs << "    {\"color\": " << static_cast<int>(a.color) << ", \"corners\": [";
            for (int k = 0; k < 4; ++k) {
                ofs << "{\"x\": " << a.corners[k].x << ", \"y\": " << a.corners[k].y << "}"
                    << (k < 3 ? ", " : "");
            }
            ofs << "]}" << (i + 1 < msg.armors.size() ? "," : "") << "\n";
        }
        ofs << "  ]\n}\n";

        RCLCPP_INFO(
            this->get_logger(),
            "Saved synchronous sample (%s, %s): stamp=%d.%09u, n=%zu -> %s",
            ok1 ? "orig ok" : "orig fail",
            ok2 ? "mark ok" : "mark fail",
            msg.header.stamp.sec,
            msg.header.stamp.nanosec,
            msg.armors.size(),
            sample_dir_.c_str());
    }

    void imageCallback(const sensor_msgs::msg::Image::ConstSharedPtr msg) {
        const auto cb_start = std::chrono::steady_clock::now();

        // 讲义第 6.2/6.3 节：隔离异常帧与空图，记录错误日志并直接跳过（不发布）
        if (!msg || msg->width == 0 || msg->height == 0 || msg->step == 0) {
            RCLCPP_ERROR(this->get_logger(), "Received invalid image header (zero width/height/step); skipping frame.");
            return;
        }
        const size_t expected_min_bytes = static_cast<size_t>(msg->step) * static_cast<size_t>(msg->height);
        if (msg->data.size() < expected_min_bytes) {
            RCLCPP_ERROR(
                this->get_logger(),
                "Corrupted image buffer: data.size()=%zu < step*height=%zu; skipping frame.",
                msg->data.size(),
                expected_min_bytes);
            return;
        }

        cv_bridge::CvImageConstPtr cv_ptr;
        try {
            cv_ptr = cv_bridge::toCvShare(msg, "bgr8");
        } catch (const cv_bridge::Exception& e) {
            RCLCPP_ERROR(this->get_logger(), "cv_bridge conversion failed (%s); skipping frame.", e.what());
            return;
        }

        if (!cv_ptr || cv_ptr->image.empty()) {
            RCLCPP_ERROR(this->get_logger(), "Decoded OpenCV Mat is empty; skipping frame.");
            return;
        }

        // 无状态核心库检测：绝不修改 cv_ptr->image 共享缓冲区
        const armor_core::DetectionResult res = detector_->detect(cv_ptr->image);

        armor_interfaces::msg::ArmorArray armor_msg;
        armor_msg.header = msg->header;  // 严格透传输入图像 header
        armor_msg.armors.reserve(res.armors.size());

        for (const auto& obj : res.armors) {
            armor_interfaces::msg::Armor item;
            item.color = static_cast<uint8_t>(obj.color);
            for (int k = 0; k < 4; ++k) {
                item.corners[k].x = obj.corners[k].x;
                item.corners[k].y = obj.corners[k].y;
                item.corners[k].z = 0.0f;
            }
            armor_msg.armors.push_back(item);
        }

        // 在独立副本上绘图，并同样透传 msg->header
        cv::Mat marked = armor_core::drawDetections(cv_ptr->image, res, mode_label_);
        if (save_next_sample_.exchange(false, std::memory_order_acq_rel)) {
            writeSyncSample(cv_ptr->image, marked, armor_msg);
        }

        armor_pub_->publish(armor_msg);

        auto marked_msg = cv_bridge::CvImage(msg->header, "bgr8", marked).toImageMsg();
        result_img_pub_->publish(*marked_msg);

        const auto cb_end = std::chrono::steady_clock::now();
        const double t_proc_ms = std::chrono::duration<double, std::milli>(cb_end - cb_start).count();
        RCLCPP_INFO_THROTTLE(
            this->get_logger(),
            *this->get_clock(),
            1000,
            "mode=%s | n=%zu | detect=%.2f ms | t_proc=%.2f ms",
            mode_label_.c_str(),
            armor_msg.armors.size(),
            res.elapsed_ms,
            t_proc_ms);
    }

    std::string config_path_;
    std::string mode_override_;
    std::string mode_label_;
    std::string image_topic_;
    std::string armor_topic_;
    std::string result_image_topic_;
    std::string sample_dir_;

    std::unique_ptr<armor_core::ArmorDetector> detector_;
    rclcpp::Publisher<armor_interfaces::msg::ArmorArray>::SharedPtr armor_pub_;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr result_img_pub_;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr save_sample_srv_;
    std::atomic<bool> save_next_sample_{false};
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<ArmorDetectorNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
