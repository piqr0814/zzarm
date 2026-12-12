#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include "CameraApi.h"
#include <algorithm>
#include <cstring>
#include <string>

class MindVisionCameraNode : public rclcpp::Node {
public:
    MindVisionCameraNode() : Node("mv_camera_node"), hCamera_(-1), pRgbBuffer_(nullptr) {
        topic_name_ = this->declare_parameter<std::string>("topic_name", "/camera/image_raw");
        exposure_us_ = this->declare_parameter<double>("exposure_us", -1.0);
        gain_ = this->declare_parameter<double>("gain", -1.0);
        timer_period_ms_ = this->declare_parameter<int>("timer_period_ms", 15);

        publisher_ = this->create_publisher<sensor_msgs::msg::Image>(
            topic_name_,
            rclcpp::QoS(rclcpp::KeepLast(1)).reliable());
        if (!initCamera()) {
            RCLCPP_ERROR(this->get_logger(), "迈德威视相机初始化失败！");
            return;
        }
        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(std::max(1, timer_period_ms_)),
            std::bind(&MindVisionCameraNode::grabAndPublish, this));
        RCLCPP_INFO(this->get_logger(), "迈德威视相机节点已启动，正在发布 %s ...", topic_name_.c_str());
    }
    ~MindVisionCameraNode() { closeCamera(); }

private:
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr publisher_;
    rclcpp::TimerBase::SharedPtr timer_;
    std::string topic_name_;
    double exposure_us_;
    double gain_;
    int timer_period_ms_;
    int hCamera_;
    unsigned char* pRgbBuffer_;
    tSdkCameraCapbility tCapability_;

    bool initCamera() {
        int iCameraCounts = 1;
        tSdkCameraDevInfo tCameraEnumList;
        CameraSdkInit(1);
        if (CameraEnumerateDevice(&tCameraEnumList, &iCameraCounts) != CAMERA_STATUS_SUCCESS || iCameraCounts == 0) {
            RCLCPP_ERROR(this->get_logger(), "未找到迈德威视相机！");
            return false;
        }
        if (CameraInit(&tCameraEnumList, -1, -1, &hCamera_) != CAMERA_STATUS_SUCCESS) {
            RCLCPP_ERROR(this->get_logger(), "迈德威视初始化失败！");
            return false;
        }
        CameraGetCapability(hCamera_, &tCapability_);
        int max_size = tCapability_.sResolutionRange.iWidthMax * tCapability_.sResolutionRange.iHeightMax * 3;
        pRgbBuffer_ = (unsigned char*)malloc(max_size);
        CameraSetTriggerMode(hCamera_, 0);
        CameraSetIspOutFormat(hCamera_, CAMERA_MEDIA_TYPE_BGR8);

        if (exposure_us_ > 0.0) {
            CameraSetAeState(hCamera_, FALSE);
            int exp_ret = CameraSetExposureTime(hCamera_, exposure_us_);
            RCLCPP_INFO(this->get_logger(), "设置迈德威视手动曝光 %.1f us (ret=%d)", exposure_us_, exp_ret);
        }
        if (gain_ >= 0.0) {
            int gain_ret = CameraSetAnalogGainX(hCamera_, static_cast<float>(gain_));
            RCLCPP_INFO(this->get_logger(), "设置迈德威视手动增益 %.2f (ret=%d)", gain_, gain_ret);
        }

        CameraPlay(hCamera_);
        return true;
    }

    void grabAndPublish() {
        if (hCamera_ < 0) return;
        tSdkFrameHead sFrameInfo;
        BYTE* pbyBuffer = nullptr;
        if (CameraGetImageBuffer(hCamera_, &sFrameInfo, &pbyBuffer, 1000) == CAMERA_STATUS_SUCCESS) {
            CameraImageProcess(hCamera_, pbyBuffer, pRgbBuffer_, &sFrameInfo);
            auto msg = sensor_msgs::msg::Image();
            msg.header.stamp = this->get_clock()->now();
            msg.header.frame_id = "mv_camera_optical_frame";
            msg.height = sFrameInfo.iHeight;
            msg.width = sFrameInfo.iWidth;
            msg.encoding = "bgr8";
            msg.is_bigendian = false;
            msg.step = msg.width * 3;
            size_t data_size = msg.step * msg.height;
            msg.data.resize(data_size);
            memcpy(msg.data.data(), pRgbBuffer_, data_size);
            publisher_->publish(msg);
            CameraReleaseImageBuffer(hCamera_, pbyBuffer);
        } else {
            RCLCPP_WARN(this->get_logger(), "迈德威视取帧超时！");
        }
    }

    void closeCamera() {
        if (hCamera_ >= 0) {
            CameraUnInit(hCamera_);
            hCamera_ = -1;
            RCLCPP_INFO(this->get_logger(), "迈德威视相机已安全关闭。");
        }
        if (pRgbBuffer_ != nullptr) { free(pRgbBuffer_); pRgbBuffer_ = nullptr; }
    }
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<MindVisionCameraNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
