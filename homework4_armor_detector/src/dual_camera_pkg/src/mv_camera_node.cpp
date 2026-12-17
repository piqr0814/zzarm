/**
 * @file mv_camera_node.cpp
 * @brief 迈德威视工业相机 ROS 2 高帧率轮询取流节点
 *
 * 改进要点：
 *  1. 使用独立采集线程阻塞轮询取帧（替代固定周期定时器），充分释放相机硬件帧率；
 *  2. 支持 reverse_xy 参数调用 CameraSetMirror 实现硬件水平/垂直翻转（兼容相机倒装）；
 *  3. 发布 KeepLast(1).reliable() 与 unique_ptr<Image>，减少大图像内存拷贝与队列延迟。
 */

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include "CameraApi.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <string>
#include <thread>

class MindVisionCameraNode : public rclcpp::Node {
public:
    MindVisionCameraNode()
        : Node("mv_camera_node"),
          hCamera_(-1),
          pRgbBuffer_(nullptr),
          running_(false) {
        topic_name_ = this->declare_parameter<std::string>("topic_name", "/camera/image_raw");
        exposure_us_ = this->declare_parameter<double>("exposure_us", -1.0);
        gain_ = this->declare_parameter<double>("gain", -1.0);
        reverse_xy_ = this->declare_parameter<bool>("reverse_xy", false);
        grab_timeout_ms_ = this->declare_parameter<int>("grab_timeout_ms", 200);
        // 保留 timer_period_ms 参数以兼容旧版启动配置
        (void)this->declare_parameter<int>("timer_period_ms", 15);

        publisher_ = this->create_publisher<sensor_msgs::msg::Image>(
            topic_name_,
            rclcpp::QoS(rclcpp::KeepLast(1)).reliable());

        if (!initCamera()) {
            RCLCPP_ERROR(this->get_logger(), "迈德威视相机初始化失败！");
            return;
        }

        running_.store(true, std::memory_order_release);
        grab_thread_ = std::thread(&MindVisionCameraNode::grabLoop, this);

        RCLCPP_INFO(
            this->get_logger(),
            "迈德威视轮询取流节点已启动，正在发布 %s (reverse_xy=%s) ...",
            topic_name_.c_str(),
            reverse_xy_ ? "true" : "false");
    }

    ~MindVisionCameraNode() override {
        // 先停止采集线程并汇合，再释放 SDK 句柄与 ISP 缓冲区
        running_.store(false, std::memory_order_release);
        if (grab_thread_.joinable()) {
            grab_thread_.join();
        }
        closeCamera();
    }

private:
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr publisher_;
    std::string topic_name_;
    double exposure_us_;
    double gain_;
    bool reverse_xy_;
    int grab_timeout_ms_;

    int hCamera_;
    unsigned char* pRgbBuffer_;
    tSdkCameraCapbility tCapability_;
    std::atomic<bool> running_;
    std::thread grab_thread_;

    /// 枚举并初始化迈德威视相机，分配 ISP 转码缓冲并配置曝光、增益与镜像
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
        const size_t max_size = static_cast<size_t>(tCapability_.sResolutionRange.iWidthMax) *
                                static_cast<size_t>(tCapability_.sResolutionRange.iHeightMax) * 3;
        pRgbBuffer_ = static_cast<unsigned char*>(std::malloc(max_size));
        if (pRgbBuffer_ == nullptr) {
            RCLCPP_ERROR(this->get_logger(), "迈德威视 RGB 缓冲区分配失败！");
            CameraUnInit(hCamera_);
            hCamera_ = -1;
            return false;
        }

        CameraSetTriggerMode(hCamera_, 0);
        CameraSetIspOutFormat(hCamera_, CAMERA_MEDIA_TYPE_BGR8);

        // 水平(0) 与垂直(1) 同时镜像，等效 180° 倒装旋转
        const int mx_ret = CameraSetMirror(hCamera_, 0, reverse_xy_ ? TRUE : FALSE);
        const int my_ret = CameraSetMirror(hCamera_, 1, reverse_xy_ ? TRUE : FALSE);
        if (reverse_xy_) {
            RCLCPP_INFO(this->get_logger(), "已启用迈德威视水平/垂直镜像 (ret=%d / %d)", mx_ret, my_ret);
        }

        if (exposure_us_ > 0.0) {
            CameraSetAeState(hCamera_, FALSE);
            const int exp_ret = CameraSetExposureTime(hCamera_, exposure_us_);
            RCLCPP_INFO(this->get_logger(), "设置迈德威视手动曝光 %.1f us (ret=%d)", exposure_us_, exp_ret);
        }
        if (gain_ >= 0.0) {
            const int gain_ret = CameraSetAnalogGainX(hCamera_, static_cast<float>(gain_));
            RCLCPP_INFO(this->get_logger(), "设置迈德威视手动增益 %.2f (ret=%d)", gain_, gain_ret);
        }

        CameraPlay(hCamera_);
        return true;
    }

    /// 独立轮询取帧主循环
    void grabLoop() {
        const unsigned int timeout_ms = static_cast<unsigned int>(std::max(10, grab_timeout_ms_));
        tSdkFrameHead sFrameInfo;
        BYTE* pbyBuffer = nullptr;
        uint64_t frame_count_win = 0;
        auto fps_win_start = std::chrono::steady_clock::now();

        while (running_.load(std::memory_order_acquire) && rclcpp::ok()) {
            if (hCamera_ < 0 || pRgbBuffer_ == nullptr) {
                std::this_thread::sleep_for(std::chrono::milliseconds(10));
                continue;
            }

            if (CameraGetImageBuffer(hCamera_, &sFrameInfo, &pbyBuffer, timeout_ms) == CAMERA_STATUS_SUCCESS) {
                CameraImageProcess(hCamera_, pbyBuffer, pRgbBuffer_, &sFrameInfo);
                // 尽快归还 SDK 原始缓冲区
                CameraReleaseImageBuffer(hCamera_, pbyBuffer);

                auto msg = std::make_unique<sensor_msgs::msg::Image>();
                msg->header.stamp = this->get_clock()->now();
                msg->header.frame_id = "mv_camera_optical_frame";
                msg->height = sFrameInfo.iHeight;
                msg->width = sFrameInfo.iWidth;
                msg->encoding = "bgr8";
                msg->is_bigendian = false;
                msg->step = msg->width * 3;

                const size_t data_size = static_cast<size_t>(msg->step) * static_cast<size_t>(msg->height);
                msg->data.resize(data_size);
                std::memcpy(msg->data.data(), pRgbBuffer_, data_size);
                publisher_->publish(std::move(msg));

                ++frame_count_win;
                const auto now_t = std::chrono::steady_clock::now();
                const double elapsed_s = std::chrono::duration<double>(now_t - fps_win_start).count();
                if (elapsed_s >= 2.0) {
                    RCLCPP_INFO(
                        this->get_logger(),
                        "迈德威视取流实测帧率: %.1f Hz (%dx%d)",
                        static_cast<double>(frame_count_win) / elapsed_s,
                        sFrameInfo.iWidth,
                        sFrameInfo.iHeight);
                    frame_count_win = 0;
                    fps_win_start = now_t;
                }
            } else if (running_.load(std::memory_order_acquire)) {
                RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000, "迈德威视取帧超时！");
            }
        }
    }

    /// 反初始化相机并释放 ISP 缓冲区
    void closeCamera() {
        if (hCamera_ >= 0) {
            CameraUnInit(hCamera_);
            hCamera_ = -1;
            RCLCPP_INFO(this->get_logger(), "迈德威视相机已安全关闭。");
        }
        if (pRgbBuffer_ != nullptr) {
            std::free(pRgbBuffer_);
            pRgbBuffer_ = nullptr;
        }
    }
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<MindVisionCameraNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
