/**
 * @file hik_camera_node.cpp
 * @brief 海康机器人工业相机 ROS 2 高帧率轮询取流节点
 *
 * 改进要点：
 *  1. 使用独立采集线程阻塞轮询取帧（替代 15 ms 定时器限速），跑满相机硬件曝光允许的最大帧率；
 *  2. 启用 MV_GrabStrategy_LatestImagesOnly 策略，仅保留最新到达的一帧，消除 SDK 内部队列积压；
 *  3. 支持 reverse_xy 参数在相机硬件寄存器层面执行 X/Y 镜像翻转（等效 180° 倒装旋转，零 CPU 开销）；
 *  4. 以 KeepLast(1).reliable() 发布 unique_ptr<Image>，兼顾低延迟不积帧与 rqt_image_view 兼容性。
 */

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include "MvCameraControl.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstring>
#include <memory>
#include <string>
#include <thread>

class HikCameraNode : public rclcpp::Node {
public:
    HikCameraNode()
        : Node("hik_camera_node"),
          handle_(nullptr),
          is_grabbing_(false),
          running_(false) {
        topic_name_ = this->declare_parameter<std::string>("topic_name", "/camera/image_raw");
        exposure_us_ = this->declare_parameter<double>("exposure_us", -1.0);
        gain_ = this->declare_parameter<double>("gain", -1.0);
        reverse_xy_ = this->declare_parameter<bool>("reverse_xy", false);
        grab_timeout_ms_ = this->declare_parameter<int>("grab_timeout_ms", 200);
        // 保留 timer_period_ms 参数以向后兼容旧版 launch 文件；紧轮询模式下不再用定时器限速
        (void)this->declare_parameter<int>("timer_period_ms", 15);

        // 发布端 KeepLast(1) 避免旧帧堆积；RELIABLE 保证 rqt_image_view 与工具链默认可达
        publisher_ = this->create_publisher<sensor_msgs::msg::Image>(
            topic_name_,
            rclcpp::QoS(rclcpp::KeepLast(1)).reliable());

        if (!initCamera()) {
            RCLCPP_ERROR(this->get_logger(), "海康相机初始化失败！");
            return;
        }

        running_.store(true, std::memory_order_release);
        grab_thread_ = std::thread(&HikCameraNode::grabLoop, this);

        RCLCPP_INFO(
            this->get_logger(),
            "海康相机轮询取流节点已启动，正在发布 %s (reverse_xy=%s) ...",
            topic_name_.c_str(),
            reverse_xy_ ? "true" : "false");
    }

    ~HikCameraNode() override {
        // 先通知采集线程退出并汇合，再停止取流与销毁相机句柄，防止线程与 closeCamera 竞态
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

    void* handle_;
    bool is_grabbing_;
    std::atomic<bool> running_;
    std::thread grab_thread_;

    /// 枚举并初始化第一台在线海康相机，配置触发模式、像素格式、曝光/增益、镜像与取流策略
    bool initCamera() {
        MV_CC_DEVICE_INFO_LIST stDeviceList;
        std::memset(&stDeviceList, 0, sizeof(MV_CC_DEVICE_INFO_LIST));

        const int nRet = MV_CC_EnumDevices(MV_GIGE_DEVICE | MV_USB_DEVICE, &stDeviceList);
        if (MV_OK != nRet || stDeviceList.nDeviceNum == 0) {
            RCLCPP_ERROR(this->get_logger(), "未发现海康相机设备！错误码: 0x%x", nRet);
            return false;
        }
        if (MV_CC_CreateHandle(&handle_, stDeviceList.pDeviceInfo[0]) != MV_OK) {
            return false;
        }
        if (MV_CC_OpenDevice(handle_) != MV_OK) {
            return false;
        }

        // 关闭软件帧率上限与外触发，由硬件按曝光允许的最高帧率连续出图
        MV_CC_SetEnumValue(handle_, "TriggerMode", 0);
        MV_CC_SetBoolValue(handle_, "AcquisitionFrameRateEnable", false);
        MV_CC_SetEnumValue(handle_, "PixelFormat", PixelType_Gvsp_BGR8_Packed);

        // 硬件级 X/Y 镜像（若相机物理倒装，开启后可零 CPU 开销直接输出正立画面）
        const int rev_x_ret = MV_CC_SetBoolValue(handle_, "ReverseX", reverse_xy_);
        const int rev_y_ret = MV_CC_SetBoolValue(handle_, "ReverseY", reverse_xy_);
        if (reverse_xy_) {
            RCLCPP_INFO(this->get_logger(), "已启用海康硬件 ReverseX/Y (ret=0x%x / 0x%x)", rev_x_ret, rev_y_ret);
        }

        if (exposure_us_ > 0.0) {
            MV_CC_SetEnumValue(handle_, "ExposureAuto", 0);
            const int exp_ret = MV_CC_SetFloatValue(handle_, "ExposureTime", static_cast<float>(exposure_us_));
            RCLCPP_INFO(this->get_logger(), "设置海康手动曝光 %.1f us (ret=0x%x)", exposure_us_, exp_ret);
        }
        if (gain_ >= 0.0) {
            MV_CC_SetEnumValue(handle_, "GainAuto", 0);
            const int gain_ret = MV_CC_SetFloatValue(handle_, "Gain", static_cast<float>(gain_));
            RCLCPP_INFO(this->get_logger(), "设置海康手动增益 %.2f (ret=0x%x)", gain_, gain_ret);
        }

        // 仅保留最新帧策略（需在 StartGrabbing 之前设置），彻底避免驱动缓冲积压过期旧图
        MV_CC_SetImageNodeNum(handle_, 2);
        const int strat_ret = MV_CC_SetGrabStrategy(handle_, MV_GrabStrategy_LatestImagesOnly);
        if (strat_ret != MV_OK) {
            RCLCPP_WARN(this->get_logger(), "设置 LatestImagesOnly 策略失败 (ret=0x%x)，使用默认取流策略", strat_ret);
        }

        if (MV_CC_StartGrabbing(handle_) != MV_OK) {
            return false;
        }
        is_grabbing_ = true;
        return true;
    }

    /// 独立轮询取帧主循环：以底层等待唤醒替代固定周期定时器，最大化相机吞吐率
    void grabLoop() {
        const unsigned int timeout_ms = static_cast<unsigned int>(std::max(10, grab_timeout_ms_));
        MV_FRAME_OUT stImageInfo;
        uint64_t frame_count_win = 0;
        auto fps_win_start = std::chrono::steady_clock::now();

        while (running_.load(std::memory_order_acquire) && rclcpp::ok()) {
            if (!is_grabbing_) {
                std::this_thread::sleep_for(std::chrono::milliseconds(10));
                continue;
            }

            std::memset(&stImageInfo, 0, sizeof(MV_FRAME_OUT));
            const int nRet = MV_CC_GetImageBuffer(handle_, &stImageInfo, timeout_ms);
            if (nRet == MV_OK) {
                auto msg = std::make_unique<sensor_msgs::msg::Image>();
                // 收到帧缓冲第一时间记录时间戳，尽量贴近物理曝光结束时刻
                msg->header.stamp = this->get_clock()->now();
                msg->header.frame_id = "hik_camera_optical_frame";
                msg->height = stImageInfo.stFrameInfo.nHeight;
                msg->width = stImageInfo.stFrameInfo.nWidth;

                if (stImageInfo.stFrameInfo.enPixelType == PixelType_Gvsp_Mono8) {
                    msg->encoding = "mono8";
                    msg->step = msg->width;
                } else {
                    msg->encoding = "bgr8";
                    msg->step = msg->width * 3;
                }
                msg->is_bigendian = false;

                const size_t data_size = static_cast<size_t>(msg->step) * static_cast<size_t>(msg->height);
                msg->data.resize(data_size);
                std::memcpy(msg->data.data(), stImageInfo.pBufAddr, data_size);

                // 立即释放 SDK 内部帧缓冲，再将独占消息指针 move 给 ROS 2 发布
                MV_CC_FreeImageBuffer(handle_, &stImageInfo);
                publisher_->publish(std::move(msg));

                ++frame_count_win;
                const auto now_t = std::chrono::steady_clock::now();
                const double elapsed_s = std::chrono::duration<double>(now_t - fps_win_start).count();
                if (elapsed_s >= 2.0) {
                    RCLCPP_INFO(
                        this->get_logger(),
                        "海康取流实测帧率: %.1f Hz (%ux%u)",
                        static_cast<double>(frame_count_win) / elapsed_s,
                        stImageInfo.stFrameInfo.nWidth,
                        stImageInfo.stFrameInfo.nHeight);
                    frame_count_win = 0;
                    fps_win_start = now_t;
                }
            } else if (running_.load(std::memory_order_acquire)) {
                RCLCPP_WARN_THROTTLE(
                    this->get_logger(),
                    *this->get_clock(),
                    2000,
                    "海康获取图像超时或无帧，错误码: 0x%x",
                    nRet);
            }
        }
    }

    /// 停止采集并释放海康相机句柄，保证异常/Ctrl+C 退出后可立即重连
    void closeCamera() {
        if (handle_ != nullptr) {
            if (is_grabbing_) {
                MV_CC_StopGrabbing(handle_);
                is_grabbing_ = false;
            }
            MV_CC_CloseDevice(handle_);
            MV_CC_DestroyHandle(handle_);
            handle_ = nullptr;
            RCLCPP_INFO(this->get_logger(), "海康相机已安全停止并释放资源。");
        }
    }
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<HikCameraNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
