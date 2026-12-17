# 装甲板识别系统（第四次作业）

## 1. 简介
基于第三次作业工业相机节点开发的实时装甲板识别系统，支持 **传统规则（`traditional`）**、**深度学习（`deep_learning`）** 和 **混合精定点（`hybrid`）** 三种模式。后续根据反馈完成轮询取帧、4 Worker 并行推理、按需异步画图、强逆光光晕校色及 `180°` 倒置补检升级。

## 2. 工程架构
* `armor_interfaces`：独立自定义消息接口包（`Armor.msg`、`ArmorArray.msg`）
* `armor_detector`（`armor_core`）：无状态 C++17 核心检测库，仅依赖 OpenCV、yaml-cpp 和 ONNX Runtime，零 ROS 依赖
* `armor_detector`（双入口）：离线程序 `armor_offline_cli` 与多 Worker 并行节点 `armor_detector_node` 共用同一份 `armor_core`
* `dual_camera_pkg`：海康与迈德威视独立线程轮询取流节点（支持 `exposure_us`、`gain` 与硬件翻转 `reverse_xy`）

## 3. 构建及运行方式

### 3.1 环境依赖
* Ubuntu 22.04 / ROS 2 Humble / OpenCV 4.5 / yaml-cpp / cv_bridge
* ONNX Runtime v1.32.0（解压至 `~/ros2_work/third_party/onnxruntime`）

### 3.2 编译方式
```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select dual_camera_pkg armor_interfaces armor_detector --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

### 3.3 运行方式
* 离线测试（切换 `traditional` / `deep_learning` / `hybrid`）：
```bash
./install/armor_detector/lib/armor_detector/armor_offline_cli \
  --image src/armor_detector/data/offline_armor_720x432.jpg \
  --config src/armor_detector/config/offline_params.yaml --mode hybrid
```
* 终端 1（实机一键启动，迈德威视改 `camera:=mv`，倒装相机加 `reverse_xy:=true`）：
```bash
ros2 launch armor_detector armor_system.launch.py camera:=hik mode:=hybrid exposure_us:=3000.0 gain:=8.0 worker_threads:=4
```
* 终端 2（查看结果图与消息，需加载 16MB 共享内存配置避免大图掉帧）：
```bash
export FASTRTPS_DEFAULT_PROFILES_FILE=$(ros2 pkg prefix armor_detector)/share/armor_detector/config/fastdds_shm.xml
ros2 run rqt_image_view rqt_image_view --ros-args -r image:=/armor_detector/result_image
ros2 topic echo /armor_detector/armors
```
* 同帧留样与离线复跑：
```bash
ros2 service call /armor_detector/save_sample std_srvs/srv/Trigger "{}"
./install/armor_detector/lib/armor_detector/armor_offline_cli \
  --image /tmp/armor_samples/sample_original.png --config src/armor_detector/config/camera_params.yaml --mode hybrid
```

## 4. 消息定义与 QoS 配置
```text
# Armor.msg
uint8 RED=0
uint8 BLUE=1
uint8 color
geometry_msgs/Point32[4] corners  # 0:左上 1:右上 2:右下 3:左下，原图像素浮点坐标，z=0
# ArmorArray.msg: std_msgs/Header header + Armor[] armors（无目标发空数组，不填0占位）
```
* 订阅原图：`/camera/image_raw`，QoS 设为 `SensorDataQoS().keep_last(1)`，只取最新帧；空图或损坏帧直接记日志跳过
* 发布检测：`/armor_detector/armors`（`KeepLast(1) + RELIABLE`，多 Worker 推理后按帧序号保序门控发布，防止乱序旧帧倒流）
* 发布结果图：`/armor_detector/result_image`（仅在存在图像订阅者或触发 `save_sample` 时由独立可视化线程在 `clone()` 副本绘图，无订阅时免除 4.66 MB 渲染开销）

## 5. 设计记录、优化升级与实测数据
* **目标与干扰分析**：灯条自发光、数字贴纸反光；靠固定阈值 `Gray > 150`（离线）/ `120`（实机）过滤 99.8% 背景（统计 `Gray > 150` 灯条保留率 `52.5%`、背景误通过率 `0.129%`），`fitLine` 主轴拟合抗毛刺，去白芯光晕 `|R - B| >= 20` 过滤白色灯管，28×28 数字对比度拉伸 + Otsu/Sobel 排除场地红灯柱，并做灯条独占冲突消解。
* **海康实机两组曝光对比（1440×1080，`gain=8.0`）**：
  * `1200 us`：背景均值 `1.78`，亮区中位数 `157.0`，最大值 `226`
  * `3000 us`：背景均值 `4.39`（15帧均值 `6.34`），亮区中位数 `226.0`，最大值 `235`
* **720×432 离线图逐级通过**：
  * 传统模式：`轮廓 40` → `灯条 7` → `几何配对 4` → `图案校验 2` → `最终输出 2`
  * 深度 / 混合模式：`锚点 6300` → `置信度 3` → `NMS 2` → `混合ROI精定点 2/2`
* **吞吐与鲁棒性升级实测（1440×1080 实拍原图压测，16核 Ryzen 9 9955HX）**：
  * 旧版单线程（15 ms 定时器 + 同步绘图）：实机 `18.83 Hz`，端到端延迟均值 `61 ms`
  * **新版轮询 + SIMD 预处理 + 异步绘图 + 4 Worker 并行（无图订阅全速推理）**：**`hybrid` 达 `92.7 Hz`**（4.9 倍提升，延迟均值 `48.3 ms`；单 Worker 异步绘图 `63.5 Hz / 21.2 ms`），**`traditional` 达 `200.1 Hz`**（700/700 零丢帧，延迟均值 **`3.3 ms`**）；30 Hz 三模式闭环测试同帧留样离线复跑偏差保持 `0.00000 px`。
  * **强逆光校色 & 倒置装甲板补检**：窄灯条光晕 R-B 投票将窗边强逆光下被模型误标 `BLUE` 的实拍红「3」成功纠偏为 **`RED`**；正向漏检时触发 `enable_180_fallback`，倒置红「3」以 **`conf=0.922`** 检出且 `0~3` 坐标点序准确。

## 6. 像素分布与实机留样
![像素分布直方图](src/armor_detector/results/pixel_distribution_hist.png)
![离线混合模式](src/armor_detector/results/offline_hybrid.png)
![实机3000us同帧留样](src/armor_detector/results/live_3000us_marked.png)

## 7. 边界测试与失效分析
* **空图 / 无目标 / 断流**：遮挡或移出装甲板时输出 `armors: []` 且旧框立即消失；损坏帧跳过不发布；相机断流不复发旧帧不崩溃。
* **距离极限**：目标过远时灯条像素长低于 `min_light_length` 且宽度不足 2 px、数字笔画混叠，传统模式在灯条筛选或图案校验级漏检。
* **大角度倾斜或同时正倒同框**：`enable_180_fallback` 仅在正向 `n=0` 时触发以保证正立帧零额外耗时，若画面同时存在一正一倒装甲板或相机物理倒装，可对相机启用 `reverse_xy:=true`。
* **暗室短曝光**：`3000 us` 下实机反光数字区域均值仅个位数，传统模式在内部图案校验级易被滤除，此时深度学习与混合模式仍能正常检出。
