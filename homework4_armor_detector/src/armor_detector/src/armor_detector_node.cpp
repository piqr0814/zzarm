/**
 * @file armor_detector_node.cpp
 * @brief 高吞吐多线程 ROS 2 装甲板实时检测节点
 *
 * 架构要点：
 *  1. 订阅线程轻量化：imageCallback 仅校验帧完整性并将共享零拷贝图像句柄写入单槽最新缓存（KeepLast(1)）；
 *  2. 多 Worker 并行推理：N 个工作线程各持独立无状态 ArmorDetector 实例并行推理，极大提升 CPU 吞吐；
 *  3. 保序发布门控：发布阶段校验帧序号 seq，自动丢弃乱序滞后的过期帧，保证坐标与时间戳严格单调；
 *  4. 按需异步可视化：仅在 result_image 存在订阅者、开启 always_publish_debug_image 或触发 save_sample 时，
 *     才由独立可视化线程克隆绘图与落盘，常规无图订阅时彻底免除 4.66 MB 大图渲染与拷贝开销。
 */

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

#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

class ArmorDetectorNode : public rclcpp::Node {
public:
    ArmorDetectorNode() : Node("armor_detector_node"), running_(true) {
        config_path_ = this->declare_parameter<std::string>("config_path", "");
        mode_override_ = this->declare_parameter<std::string>("mode", "");
        image_topic_ = this->declare_parameter<std::string>("image_topic", "/camera/image_raw");
        armor_topic_ = this->declare_parameter<std::string>("armor_topic", "/armor_detector/armors");
        result_image_topic_ = this->declare_parameter<std::string>("result_image_topic", "/armor_detector/result_image");
        sample_dir_ = this->declare_parameter<std::string>("sample_dir", "/tmp/armor_samples");
        worker_threads_ = std::clamp<int>(this->declare_parameter<int>("worker_threads", 4), 1, 8);
        ort_threads_per_worker_ = this->declare_parameter<int>("ort_threads_per_worker", 4);
        always_publish_debug_image_ = this->declare_parameter<bool>("always_publish_debug_image", false);

        if (config_path_.empty()) {
            RCLCPP_FATAL(this->get_logger(), "Parameter 'config_path' must not be empty.");
            throw std::invalid_argument("config_path is empty");
        }

        armor_core::DetectorConfig cfg = armor_core::DetectorConfig::loadFromYaml(config_path_, mode_override_);
        if (ort_threads_per_worker_ > 0) {
            cfg.dl.num_threads = ort_threads_per_worker_;
        }
        mode_label_ = armor_core::toString(cfg.mode);

        // 每个 Worker 持有独立无状态检测器与 ORT 会话，避免推理阶段竞争锁
        workers_detectors_.reserve(static_cast<size_t>(worker_threads_));
        for (int i = 0; i < worker_threads_; ++i) {
            workers_detectors_.push_back(std::make_unique<armor_core::ArmorDetector>(cfg));
        }

        // 讲义第 6.3 节要求：原图订阅 QoS 显式设为 SensorDataQoS().keep_last(1)
        // 发布端使用 KeepLast(1).reliable()：不积帧且兼容 rqt_image_view 与工具链
        const auto sub_qos = rclcpp::SensorDataQoS().keep_last(1);
        const auto pub_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable();

        armor_pub_ = this->create_publisher<armor_interfaces::msg::ArmorArray>(armor_topic_, pub_qos);
        result_img_pub_ = this->create_publisher<sensor_msgs::msg::Image>(result_image_topic_, pub_qos);
        image_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
            image_topic_,
            sub_qos,
            std::bind(&ArmorDetectorNode::imageCallback, this, std::placeholders::_1));

        save_sample_srv_ = this->create_service<std_srvs::srv::Trigger>(
            "/armor_detector/save_sample",
            std::bind(&ArmorDetectorNode::onSaveSample, this, std::placeholders::_1, std::placeholders::_2));

        // 先启动独立可视化/留样线程与工作线程池，再开始处理到来的回调帧
        vis_thread_ = std::thread(&ArmorDetectorNode::visLoop, this);
        worker_pool_.reserve(static_cast<size_t>(worker_threads_));
        for (int i = 0; i < worker_threads_; ++i) {
            worker_pool_.emplace_back(&ArmorDetectorNode::workerLoop, this, i);
        }

        RCLCPP_INFO(
            this->get_logger(),
            "armor_detector_node ready: mode=%s | workers=%d (ort_threads=%d) | sub=%s (keep_last(1)) | pub_armors=%s",
            mode_label_.c_str(),
            worker_threads_,
            cfg.dl.num_threads,
            image_topic_.c_str(),
            armor_topic_.c_str());
    }

    ~ArmorDetectorNode() override {
        running_.store(false, std::memory_order_release);
        slot_cv_.notify_all();
        vis_cv_.notify_all();
        for (auto& th : worker_pool_) {
            if (th.joinable()) {
                th.join();
            }
        }
        if (vis_thread_.joinable()) {
            vis_thread_.join();
        }
    }

private:
    /// 回调提交给 Worker 的单帧只读槽（持有 msg 共享指针以保障零拷贝原图内存有效）
    struct FrameSlot {
        uint64_t seq = 0;
        std::chrono::steady_clock::time_point recv_time;
        sensor_msgs::msg::Image::ConstSharedPtr msg;
        cv::Mat image;
    };

    /// Worker 推给异步可视化线程的绘图/留样任务
    struct VisJob {
        sensor_msgs::msg::Image::ConstSharedPtr msg;
        cv::Mat raw_image;
        armor_core::DetectionResult det_res;
        armor_interfaces::msg::ArmorArray armor_msg;
        bool need_sample = false;
        bool publish_img = false;
    };

    void onSaveSample(
        const std::shared_ptr<std_srvs::srv::Trigger::Request>,
        std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
        save_next_sample_.store(true, std::memory_order_release);
        response->success = true;
        response->message = "Armed single-frame synchronous capture into " + sample_dir_;
    }

    /// 同步写出原图 PNG、标注图 PNG 与结构化 JSON（先写出图片再写入 meta.json 以避免外部半截读取）
    void writeSyncSample(
        const cv::Mat& original,
        const cv::Mat& marked,
        const armor_interfaces::msg::ArmorArray& msg) {
        std::filesystem::create_directories(sample_dir_);
        const std::string orig_path = sample_dir_ + "/sample_original.png";
        const std::string mark_path = sample_dir_ + "/sample_marked.png";
        const std::string meta_tmp = sample_dir_ + "/sample_meta.json.tmp";
        const std::string meta_path = sample_dir_ + "/sample_meta.json";

        const bool ok1 = cv::imwrite(orig_path, original);
        const bool ok2 = cv::imwrite(mark_path, marked);

        {
            std::ofstream ofs(meta_tmp);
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
        }
        std::filesystem::rename(meta_tmp, meta_path);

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

    /// 订阅回调：严格检验合法性后覆盖入最新帧单槽并唤醒工作线程，耗时 < 0.1 ms
    void imageCallback(const sensor_msgs::msg::Image::ConstSharedPtr msg) {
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

        FrameSlot incoming;
        incoming.seq = next_seq_.fetch_add(1, std::memory_order_relaxed) + 1;
        incoming.recv_time = std::chrono::steady_clock::now();
        incoming.msg = msg;
        incoming.image = cv_ptr->image;

        {
            std::lock_guard<std::mutex> lock(slot_mutex_);
            latest_slot_ = std::move(incoming);
        }
        slot_cv_.notify_one();
    }

    /// 工作线程主循环：互斥取最新帧 -> 无锁并发执行 detect() -> 保序发布坐标并按需派发可视化任务
    void workerLoop(int worker_id) {
        const auto& det = workers_detectors_[static_cast<size_t>(worker_id)];

        while (true) {
            FrameSlot work;
            {
                std::unique_lock<std::mutex> lock(slot_mutex_);
                slot_cv_.wait(lock, [this]() {
                    return !running_.load(std::memory_order_acquire) || latest_slot_.has_value();
                });
                if (!running_.load(std::memory_order_acquire) && !latest_slot_.has_value()) {
                    return;
                }
                work = std::move(*latest_slot_);
                latest_slot_.reset();
            }

            // 核心无状态检测与精定点完全并发执行，不持任何锁
            armor_core::DetectionResult res = det->detect(work.image);

            armor_interfaces::msg::ArmorArray armor_msg;
            armor_msg.header = work.msg->header;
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

            bool need_sample = false;
            bool publish_img = false;
            uint64_t dropped_stale = 0;
            uint64_t pub_count_snapshot = 0;
            double elapsed_win_s = 0.0;
            {
                std::lock_guard<std::mutex> pub_lock(pub_mutex_);
                // 保序门控：如果已有更新帧抢先发布，丢弃此乱序滞后结果，防止坐标倒流
                if (work.seq <= last_published_seq_) {
                    ++stale_dropped_count_;
                    continue;
                }
                last_published_seq_ = work.seq;
                armor_pub_->publish(armor_msg);

                need_sample = save_next_sample_.exchange(false, std::memory_order_acq_rel);
                publish_img = always_publish_debug_image_ || (result_img_pub_->get_subscription_count() > 0);

                ++published_win_count_;
                const auto now_t = std::chrono::steady_clock::now();
                const double dt_s = std::chrono::duration<double>(now_t - throughput_win_start_).count();
                if (dt_s >= 1.0) {
                    elapsed_win_s = dt_s;
                    pub_count_snapshot = published_win_count_;
                    dropped_stale = stale_dropped_count_;
                    published_win_count_ = 0;
                    stale_dropped_count_ = 0;
                    throughput_win_start_ = now_t;
                }
            }

            if (elapsed_win_s > 0.0) {
                const double proc_ms = std::chrono::duration<double, std::milli>(
                                           std::chrono::steady_clock::now() - work.recv_time)
                                           .count();
                RCLCPP_INFO(
                    this->get_logger(),
                    "mode=%s | fps=%.1f Hz | n=%zu | detect=%.2f ms | node_proc=%.2f ms | stale_drop=%lu",
                    mode_label_.c_str(),
                    static_cast<double>(pub_count_snapshot) / elapsed_win_s,
                    armor_msg.armors.size(),
                    res.elapsed_ms,
                    proc_ms,
                    static_cast<unsigned long>(dropped_stale));
            }

            if (need_sample || publish_img) {
                VisJob job;
                job.msg = work.msg;
                job.raw_image = work.image;
                job.det_res = std::move(res);
                job.armor_msg = std::move(armor_msg);
                job.need_sample = need_sample;
                job.publish_img = publish_img;

                {
                    std::lock_guard<std::mutex> vlock(vis_mutex_);
                    if (job.need_sample) {
                        pending_sample_job_ = job;
                    } else {
                        latest_vis_job_ = std::move(job);
                    }
                }
                vis_cv_.notify_one();
            }
        }
    }

    /// 独立可视化与留样落盘线程：彻底隔离 4.66 MB 大图渲染与文件 I/O，不阻塞检测流水线
    void visLoop() {
        while (true) {
            std::optional<VisJob> job;
            {
                std::unique_lock<std::mutex> lock(vis_mutex_);
                vis_cv_.wait(lock, [this]() {
                    return !running_.load(std::memory_order_acquire) ||
                           pending_sample_job_.has_value() ||
                           latest_vis_job_.has_value();
                });
                if (!running_.load(std::memory_order_acquire) &&
                    !pending_sample_job_.has_value() &&
                    !latest_vis_job_.has_value()) {
                    return;
                }
                if (pending_sample_job_.has_value()) {
                    job = std::move(*pending_sample_job_);
                    pending_sample_job_.reset();
                } else if (latest_vis_job_.has_value()) {
                    job = std::move(*latest_vis_job_);
                    latest_vis_job_.reset();
                }
            }

            if (!job.has_value()) {
                continue;
            }

            // drawDetections 内部先 clone()，确保绝不修改 msg 共享缓冲
            cv::Mat marked = armor_core::drawDetections(job->raw_image, job->det_res, mode_label_);
            if (job->need_sample) {
                writeSyncSample(job->raw_image, marked, job->armor_msg);
            }
            if (job->publish_img) {
                auto marked_msg = cv_bridge::CvImage(job->msg->header, "bgr8", marked).toImageMsg();
                result_img_pub_->publish(*marked_msg);
            }
        }
    }

    std::string config_path_;
    std::string mode_override_;
    std::string mode_label_;
    std::string image_topic_;
    std::string armor_topic_;
    std::string result_image_topic_;
    std::string sample_dir_;
    int worker_threads_ = 4;
    int ort_threads_per_worker_ = 4;
    bool always_publish_debug_image_ = false;

    std::vector<std::unique_ptr<armor_core::ArmorDetector>> workers_detectors_;
    rclcpp::Publisher<armor_interfaces::msg::ArmorArray>::SharedPtr armor_pub_;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr result_img_pub_;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr save_sample_srv_;

    std::atomic<bool> running_;
    std::atomic<bool> save_next_sample_{false};
    std::atomic<uint64_t> next_seq_{0};

    std::mutex slot_mutex_;
    std::condition_variable slot_cv_;
    std::optional<FrameSlot> latest_slot_;

    std::mutex pub_mutex_;
    uint64_t last_published_seq_ = 0;
    uint64_t published_win_count_ = 0;
    uint64_t stale_dropped_count_ = 0;
    std::chrono::steady_clock::time_point throughput_win_start_{std::chrono::steady_clock::now()};

    std::mutex vis_mutex_;
    std::condition_variable vis_cv_;
    std::optional<VisJob> pending_sample_job_;
    std::optional<VisJob> latest_vis_job_;

    std::vector<std::thread> worker_pool_;
    std::thread vis_thread_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<ArmorDetectorNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
