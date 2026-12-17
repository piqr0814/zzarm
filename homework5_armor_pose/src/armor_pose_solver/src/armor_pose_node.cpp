/**
 * @file armor_pose_node.cpp
 * @brief ROS 2 装甲板实时 PnP 位姿解算节点
 *
 * 工作流程：
 *  1. 维护最近 16 帧原图的互斥环形缓冲（按 sec/nanosec 精确索引），确保调试绘图与上游检测属于严格同一瞬间画面；
 *  2. 收到 /armor_detector/armors 后调用无状态 pose_core 求解相机光学系 rvec、tvec(m) 与重投影 RMS(px)；
 *  3. 严格透传输入图像 header.stamp 与 frame_id，有效空帧正常发布空 poses 数组，并提供 /armor_pose/save_sample 同步留样。
 */

#include "pose_core/camera_model.hpp"
#include "pose_core/pnp_solver.hpp"
#include "pose_core/pose_visualizer.hpp"

#include "armor_interfaces/msg/armor_array.hpp"
#include "armor_interfaces/msg/armor_pose.hpp"
#include "armor_interfaces/msg/armor_pose_array.hpp"

#include <cv_bridge/cv_bridge.h>
#include <opencv2/imgcodecs.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <yaml-cpp/yaml.h>

#include <atomic>
#include <deque>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <memory>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

namespace {

struct BufferedFrame {
    int32_t sec = 0;
    uint32_t nanosec = 0;
    cv::Mat image;
};

}  // namespace

class ArmorPoseNode : public rclcpp::Node {
public:
    ArmorPoseNode() : Node("armor_pose_node") {
        camera_yaml_ = this->declare_parameter<std::string>("camera_yaml", "");
        pose_config_ = this->declare_parameter<std::string>("pose_config", "");
        armors_topic_ = this->declare_parameter<std::string>("armors_topic", "/armor_detector/armors");
        image_topic_ = this->declare_parameter<std::string>("image_topic", "/camera/image_raw");
        pose_topic_ = this->declare_parameter<std::string>("pose_topic", "/armor_pose/poses");
        debug_image_topic_ = this->declare_parameter<std::string>("debug_image_topic", "/armor_pose/debug_image");
        optical_frame_id_ = this->declare_parameter<std::string>("optical_frame_id", "camera_optical_frame");
        sample_dir_ = this->declare_parameter<std::string>("sample_dir", "/tmp/armor_pose_samples");

        if (camera_yaml_.empty()) {
            throw std::invalid_argument("Parameter 'camera_yaml' must not be empty");
        }
        camera_model_ = pose_core::CameraModel::loadFromYaml(camera_yaml_);

        pose_core::ArmorGeometrySpec spec;
        if (!pose_config_.empty() && std::filesystem::exists(pose_config_)) {
            const YAML::Node root = YAML::LoadFile(pose_config_);
            if (const YAML::Node g = root["armor_geometry"]) {
                if (g["small_width_m"]) spec.small_width_m = g["small_width_m"].as<double>();
                if (g["small_height_m"]) spec.small_height_m = g["small_height_m"].as<double>();
                if (g["large_width_m"]) spec.large_width_m = g["large_width_m"].as<double>();
                if (g["large_height_m"]) spec.large_height_m = g["large_height_m"].as<double>();
                if (g["auto_large_ratio_thresh"]) spec.auto_large_ratio_thresh = g["auto_large_ratio_thresh"].as<double>();
            }
        }
        solver_ = std::make_unique<pose_core::ArmorPnPSolver>(spec);

        pose_pub_ = this->create_publisher<armor_interfaces::msg::ArmorPoseArray>(
            pose_topic_, rclcpp::QoS(rclcpp::KeepLast(1)).reliable());
        debug_img_pub_ = this->create_publisher<sensor_msgs::msg::Image>(
            debug_image_topic_, rclcpp::QoS(rclcpp::KeepLast(1)).reliable());

        image_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
            image_topic_,
            rclcpp::SensorDataQoS().keep_last(5),
            std::bind(&ArmorPoseNode::onImage, this, std::placeholders::_1));

        armors_sub_ = this->create_subscription<armor_interfaces::msg::ArmorArray>(
            armors_topic_,
            rclcpp::QoS(rclcpp::KeepLast(1)).reliable(),
            std::bind(&ArmorPoseNode::onArmors, this, std::placeholders::_1));

        save_sample_srv_ = this->create_service<std_srvs::srv::Trigger>(
            "/armor_pose/save_sample",
            std::bind(&ArmorPoseNode::onSaveSample, this, std::placeholders::_1, std::placeholders::_2));

        RCLCPP_INFO(
            this->get_logger(),
            "armor_pose_node ready: camera=%dx%d | sub_armors=%s | pub_poses=%s | pub_debug=%s",
            camera_model_.image_width,
            camera_model_.image_height,
            armors_topic_.c_str(),
            pose_topic_.c_str(),
            debug_image_topic_.c_str());
    }

private:
    void onSaveSample(
        const std::shared_ptr<std_srvs::srv::Trigger::Request>,
        std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
        save_next_sample_.store(true, std::memory_order_release);
        response->success = true;
        response->message = "Armed single-frame synchronous pose capture into " + sample_dir_;
    }

    void onImage(const sensor_msgs::msg::Image::ConstSharedPtr msg) {
        if (!msg || msg->width == 0 || msg->height == 0 || msg->data.size() < static_cast<size_t>(msg->step) * msg->height) {
            return;
        }
        try {
            const auto cv_ptr = cv_bridge::toCvShare(msg, "bgr8");
            if (!cv_ptr || cv_ptr->image.empty()) return;

            std::lock_guard<std::mutex> lock(buf_mutex_);
            frame_buffer_.push_back({msg->header.stamp.sec, msg->header.stamp.nanosec, cv_ptr->image.clone()});
            if (frame_buffer_.size() > 16) {
                frame_buffer_.pop_front();
            }
        } catch (const cv_bridge::Exception&) {
            return;
        }
    }

    bool findFrameByStamp(int32_t sec, uint32_t nanosec, cv::Mat& out_img) {
        std::lock_guard<std::mutex> lock(buf_mutex_);
        for (auto it = frame_buffer_.rbegin(); it != frame_buffer_.rend(); ++it) {
            if (it->sec == sec && it->nanosec == nanosec) {
                out_img = it->image;
                return true;
            }
        }
        return false;
    }

    void writeSyncSample(
        const cv::Mat& raw_img,
        const cv::Mat& debug_img,
        const armor_interfaces::msg::ArmorArray& in_msg,
        const std::vector<pose_core::ArmorPoseResult>& poses) {
        std::filesystem::create_directories(sample_dir_);
        if (!raw_img.empty()) {
            cv::imwrite(sample_dir_ + "/pose_sample_original.png", raw_img);
        }
        if (!debug_img.empty()) {
            cv::imwrite(sample_dir_ + "/pose_sample_debug.png", debug_img);
        }

        // 写出与 armor_pose_offline_cli 兼容的输入 JSON
        std::ofstream ifs(sample_dir_ + "/pose_sample_input.json");
        ifs << std::fixed << std::setprecision(4);
        ifs << "{\n  \"header\": {\"stamp_sec\": " << in_msg.header.stamp.sec
            << ", \"stamp_nanosec\": " << in_msg.header.stamp.nanosec
            << ", \"frame_id\": \"" << in_msg.header.frame_id << "\"},\n  \"armors\": [\n";
        for (size_t i = 0; i < in_msg.armors.size(); ++i) {
            const auto& a = in_msg.armors[i];
            ifs << "    {\"color\": " << static_cast<int>(a.color) << ", \"corners\": [";
            for (int k = 0; k < 4; ++k) {
                ifs << "{\"x\": " << a.corners[k].x << ", \"y\": " << a.corners[k].y << "}" << (k < 3 ? ", " : "");
            }
            ifs << "]}" << (i + 1 < in_msg.armors.size() ? "," : "") << "\n";
        }
        ifs << "  ]\n}\n";

        std::ofstream ofs(sample_dir_ + "/pose_sample_output.json");
        ofs << std::fixed << std::setprecision(6);
        ofs << "{\n  \"poses\": [\n";
        for (size_t i = 0; i < poses.size(); ++i) {
            const auto& p = poses[i];
            ofs << "    {\"color\": " << static_cast<int>(p.color)
                << ", \"rvec\": [" << p.rvec[0] << ", " << p.rvec[1] << ", " << p.rvec[2] << "]"
                << ", \"tvec\": [" << p.tvec[0] << ", " << p.tvec[1] << ", " << p.tvec[2] << "]"
                << ", \"z_depth_m\": " << p.z_depth_m
                << ", \"euclidean_dist_m\": " << p.euclidean_dist_m
                << ", \"reprojection_rms\": " << p.reprojection_rms << "}"
                << (i + 1 < poses.size() ? "," : "") << "\n";
        }
        ofs << "  ]\n}\n";

        RCLCPP_INFO(this->get_logger(), "Saved synchronous pose sample (n=%zu) into %s", poses.size(), sample_dir_.c_str());
    }

    void onArmors(const armor_interfaces::msg::ArmorArray::ConstSharedPtr msg) {
        if (!msg) return;

        std::vector<pose_core::ArmorObservation> obs_list;
        obs_list.reserve(msg->armors.size());
        for (const auto& a : msg->armors) {
            pose_core::ArmorObservation obs;
            obs.color = a.color;
            for (int k = 0; k < 4; ++k) {
                obs.corners[k] = cv::Point2f(a.corners[k].x, a.corners[k].y);
            }
            obs_list.push_back(obs);
        }

        const auto poses = solver_->solveBatch(obs_list, camera_model_);

        armor_interfaces::msg::ArmorPoseArray out_msg;
        out_msg.header.stamp = msg->header.stamp;  // 严格沿用原图采集时间戳
        out_msg.header.frame_id = msg->header.frame_id.empty() ? optical_frame_id_ : msg->header.frame_id;
        out_msg.poses.reserve(poses.size());

        for (const auto& p : poses) {
            armor_interfaces::msg::ArmorPose item;
            item.color = p.color;
            for (int i = 0; i < 3; ++i) {
                item.rvec[i] = p.rvec[i];
                item.tvec[i] = p.tvec[i];
            }
            item.reprojection_rms = p.reprojection_rms;
            out_msg.poses.push_back(item);
        }
        pose_pub_->publish(out_msg);

        cv::Mat matched_img;
        const bool has_img = findFrameByStamp(msg->header.stamp.sec, msg->header.stamp.nanosec, matched_img);
        cv::Mat debug_vis;
        if (has_img) {
            debug_vis = pose_core::drawPoseDebug(matched_img, poses, camera_model_);
            auto dbg_msg = cv_bridge::CvImage(out_msg.header, "bgr8", debug_vis).toImageMsg();
            debug_img_pub_->publish(*dbg_msg);
        }

        if (save_next_sample_.exchange(false, std::memory_order_acq_rel)) {
            writeSyncSample(matched_img, debug_vis, *msg, poses);
        }
    }

    std::string camera_yaml_;
    std::string pose_config_;
    std::string armors_topic_;
    std::string image_topic_;
    std::string pose_topic_;
    std::string debug_image_topic_;
    std::string optical_frame_id_;
    std::string sample_dir_;

    pose_core::CameraModel camera_model_;
    std::unique_ptr<pose_core::ArmorPnPSolver> solver_;

    std::mutex buf_mutex_;
    std::deque<BufferedFrame> frame_buffer_;

    rclcpp::Publisher<armor_interfaces::msg::ArmorPoseArray>::SharedPtr pose_pub_;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr debug_img_pub_;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
    rclcpp::Subscription<armor_interfaces::msg::ArmorArray>::SharedPtr armors_sub_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr save_sample_srv_;
    std::atomic<bool> save_next_sample_{false};
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<ArmorPoseNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
