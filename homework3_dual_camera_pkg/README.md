# 【第三次作业】工业相机 ROS 2 图像采集功能包（dual_camera_pkg）

## 1. 相机型号与特性
* **双型号兼容**：同时支持 **海康机器人（Hikrobot）**`MV-CS016-10UC` 与 **迈德威视（MindVision）** 工业相机。
* **高帧率轮询与硬件翻转**：由独立采流线程（`std::thread`）替代定时器限速，海康启用 `MV_GrabStrategy_LatestImagesOnly`；新增可选 `exposure_us`、`gain` 与 `reverse_xy`（硬件 X/Y 镜像，零 CPU 开销兼容倒装相机）。

## 2. 采集接口与依赖
* **底层 SDK 接口**：海康 MVS SDK（`/opt/MVS`，`libMvCameraControl.so`）、迈德威视 Linux SDK（默认 `$ENV{HOME}/Downloads/mindvision_sdk`，可通过 `-DMV_SDK_DIR=...` 指定，`libMVSDK.so`）
* **ROS 2 依赖**：`rclcpp`、`sensor_msgs`、`rqt_image_view`

## 3. 构建及启动方式
```bash
# 1. 编译与加载环境（若仅接海康且未放迈德威视 SDK，CMake 会自动跳过 mv_camera_node 避免报错）
source /opt/ros/humble/setup.bash
colcon build --packages-select dual_camera_pkg --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash

# 2. 启动节点（海康 / 迈德威视二选一，支持手动曝光与 reverse_xy）
ros2 run dual_camera_pkg hik_camera_node --ros-args -p exposure_us:=3000.0 -p gain:=8.0 -p reverse_xy:=false
# ros2 run dual_camera_pkg mv_camera_node --ros-args -p exposure_us:=3000.0 -p gain:=8.0

# 3. 查看图像（新开终端）
ros2 run rqt_image_view rqt_image_view --ros-args -r image:=/camera/image_raw
```

## 4. 发布话题与 QoS
* **发布话题**：`/camera/image_raw`（`sensor_msgs/msg/Image`，支持通过 `topic_name` 参数修改）
* **QoS 策略**：`KeepLast(1) + RELIABLE`（只保留最新 1 帧避免高帧率积压，同时保证 `rqt_image_view` 及 `SensorDataQoS` 下游均可兼容订阅）

## 5. 时间戳来源
* 每次阻塞轮询取出帧缓冲并完成格式处理后，第一时间调用 `this->get_clock()->now()` 获取 ROS 2 系统墙钟时间写入 `header.stamp`。

## 6. 同帧留样记录（sample_raw.png）
* **发布话题**：`/camera/image_raw`
* **保存格式**：PNG（无损原图）
* **分辨率与编码**：`1440 × 1080 | bgr8 | step: 4320`
* **header.frame_id**：`hik_camera_optical_frame`
* **header.stamp**：`sec: 1795862868 | nanosec: 460845480`

![sample_raw](sample_raw.png)
