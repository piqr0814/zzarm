#include <opencv2/imgcodecs.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>

#include <chrono>
#include <cstring>
#include <string>
#include <vector>

class MockCameraNode : public rclcpp::Node {
public:
    MockCameraNode() : Node("mock_camera_node") {
        image_path_ = this->declare_parameter<std::string>("image_path", "");
        image_paths_ = this->declare_parameter<std::vector<std::string>>("image_paths", std::vector<std::string>{});
        topic_name_ = this->declare_parameter<std::string>("topic_name", "/camera/image_raw");
        frame_id_ = this->declare_parameter<std::string>("frame_id", "mock_camera_optical_frame");
        fps_ = this->declare_parameter<double>("fps", 30.0);
        inject_corrupted_every_ = this->declare_parameter<int>("inject_corrupted_every", 0);

        if (!image_path_.empty() && image_paths_.empty()) {
            image_paths_.push_back(image_path_);
        }
        if (image_paths_.empty()) {
            throw std::invalid_argument("Parameter 'image_path' or 'image_paths' must be provided.");
        }

        for (const auto& p : image_paths_) {
            cv::Mat img = cv::imread(p, cv::IMREAD_COLOR);
            if (img.empty()) {
                throw std::runtime_error("Failed to load mock image: " + p);
            }
            frames_.push_back(img);
        }

        pub_ = this->create_publisher<sensor_msgs::msg::Image>(
            topic_name_,
            rclcpp::QoS(rclcpp::KeepLast(1)).reliable());

        const int period_ms = std::max(1, static_cast<int>(std::round(1000.0 / std::max(1.0, fps_))));
        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(period_ms),
            std::bind(&MockCameraNode::onTimer, this));

        RCLCPP_INFO(
            this->get_logger(),
            "mock_camera_node started: %zu images @ %.1f Hz -> %s",
            frames_.size(),
            fps_,
            topic_name_.c_str());
    }

private:
    void onTimer() {
        ++tick_;
        sensor_msgs::msg::Image msg;
        msg.header.stamp = this->get_clock()->now();
        msg.header.frame_id = frame_id_;

        if (inject_corrupted_every_ > 0 && (tick_ % inject_corrupted_every_ == 0)) {
            // 故意发送长度不匹配的损坏帧，用于验证检测节点的错误隔离契约
            msg.width = 640;
            msg.height = 480;
            msg.encoding = "bgr8";
            msg.step = 640 * 3;
            msg.data.resize(128, 0);
            pub_->publish(msg);
            return;
        }

        const cv::Mat& img = frames_[frame_idx_ % frames_.size()];
        ++frame_idx_;

        msg.height = static_cast<uint32_t>(img.rows);
        msg.width = static_cast<uint32_t>(img.cols);
        msg.encoding = "bgr8";
        msg.is_bigendian = false;
        msg.step = static_cast<uint32_t>(img.cols * 3);
        msg.data.resize(static_cast<size_t>(msg.step) * msg.height);
        for (int r = 0; r < img.rows; ++r) {
            std::memcpy(msg.data.data() + static_cast<size_t>(r) * msg.step, img.ptr(r), msg.step);
        }
        pub_->publish(msg);
    }

    std::string image_path_;
    std::vector<std::string> image_paths_;
    std::vector<cv::Mat> frames_;
    std::string topic_name_;
    std::string frame_id_;
    double fps_ = 30.0;
    int inject_corrupted_every_ = 0;
    size_t frame_idx_ = 0;
    int tick_ = 0;

    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr pub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<MockCameraNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
