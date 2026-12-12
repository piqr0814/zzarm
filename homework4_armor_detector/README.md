# 装甲板识别系统（第四次作业）

## 1. 简介
基于第三次作业的工业相机取流节点开发的实时装甲板识别系统，支持 **传统规则（`traditional`）**、**深度学习（`deep_learning`）** 和 **混合精定点（`hybrid`）** 三种模式。

## 2. 工程架构
* `armor_interfaces`：独立自定义消息接口包（`Armor.msg`、`ArmorArray.msg`）
* `armor_detector`（`armor_core`）：无状态 C++17 核心检测库，仅依赖 OpenCV、yaml-cpp 和 ONNX Runtime，零 ROS 依赖
* `armor_detector`（双入口）：离线程序 `armor_offline_cli` 与 ROS 2 实时节点 `armor_detector_node` 共用同一份 `armor_core`
* `dual_camera_pkg`：海康与迈德威视相机取流节点（新增 `exposure_us`、`gain` 参数与 `KeepLast(1)` 发布）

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
* 终端 1（实机一键启动，迈德威视改 `camera:=mv`）：
```bash
ros2 launch armor_detector armor_system.launch.py camera:=hik mode:=hybrid exposure_us:=3000.0 gain:=8.0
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

## 4. 消息与 QoS 配置
* 订阅原图：`/camera/image_raw`，QoS 设为 `SensorDataQoS().keep_last(1)`，只取最新帧；空图或损坏帧直接记日志跳过
* 发布检测：`/armor_detector/armors`，类型 `armor_interfaces/msg/ArmorArray`（透传原图 `header`，`RED=0` / `BLUE=1`，有序浮点 `corners[4]`，无目标发空数组），QoS `KeepLast(1) + RELIABLE`
* 发布结果图：`/armor_detector/result_image`，在独立 `clone()` 副本画框并透传 `header`，无目标发无框新图

## 5. 设计记录与实测数据
* **目标与干扰**：灯条自发光、数字贴纸反光；靠固定阈值 `Gray > 150`（离线）/ `120`（实机）过滤暗背景，外扩包络盒 `|R - B| >= 20` 过滤白色灯管，28×28 内部数字对比度/梯度检验排除场地红灯柱，并做灯条独占冲突消解（触发保留跨度 `25.51`，抑制 `51.62`）。实机因分辨率翻倍将 `min_light_length` 从 `8.0` 调至 `14.0`。
* **海康实机两组曝光对比（1440×1080，`gain=8.0`）**：
  * `1200 us`：背景均值 `1.78`，亮区中位数 `157.0`，最大值 `226`
  * `3000 us`：背景均值 `4.39`（15帧均值 `6.34`），亮区中位数 `226.0`，最大值 `235`
* **720×432 离线图逐级通过**：
  * 传统模式：`轮廓 40` → `灯条 7` → `几何配对 5` → `图案校验 3` → `去重输出 2`（耗时 `1.60~3.81 ms`）
  * 深度 / 混合模式：`锚点 6300` → `置信度 3` → `NMS 2` → `混合ROI精定点 2/2`（耗时 `~15~19 ms`）
* **实机运行指标（海康 `3000 us`，`hybrid`）**：相机帧率 `64.26 Hz`，结果帧率 `18.83 Hz`，单帧检测 `19.6 ms`（含绘图 `21.5~36.3 ms`），端到端延迟均值 `61 ms`（`44~95 ms`），同帧留样离线复跑坐标偏差 `0.0000 px`。

## 6. 实机与离线留样
![离线混合模式](src/armor_detector/results/offline_hybrid.png)
![实机3000us同帧留样](src/armor_detector/results/live_3000us_marked.png)

## 7. 边界测试与失效分析
* **空图 / 无目标 / 断流**：遮挡或移出装甲板时输出 `armors: []` 且旧框立即消失；损坏帧跳过不发布；相机断流不复发旧帧不崩溃。
* **距离极限**：目标过远时灯条像素长低于 `min_light_length` 且宽度不足 2 px、数字笔画混叠，传统模式在灯条筛选或图案校验级漏检。
* **大角度倾斜或倒置**：装甲板（或相机）倒置 180° 时实测红「3」置信度低于阈值导致深度学习漏检；滚转过大时按左右上下排序易引起 `0~3` 点序反转。
* **暗室短曝光**：`3000 us` 下实机反光数字区域均值仅个位数，传统模式在内部图案校验级被滤除，此时深度学习与混合模式仍能正常检出。
