# 第四次作业：实时装甲板识别系统（`armor_detector`）

## 1. 简介
基于第三次作业的工业相机取流节点开发的实时装甲板识别包，实现了**传统规则（`traditional`）**、**深度学习（`deep_learning`）**和**混合精定点（`hybrid`）**三种检测模式，支持离线图片测试与 ROS 2 相机实时流接入。

## 2. 工程结构
* `armor_interfaces`：独立自定义消息接口包，定义 `Armor.msg` 和 `ArmorArray.msg`。
* `armor_detector`：
  * `armor_core`（纯 C++17 核心库）：仅依赖 OpenCV、yaml-cpp 和 ONNX Runtime，不包含 `rclcpp`、`cv_bridge` 或任何 ROS 头文件，且内部无帧间缓存状态。用 `ldd` 检查 `libarmor_core.so` 和 `armor_offline_cli` 均无 ROS 运行时依赖。
  * `armor_offline_cli`：独立离线命令行入口，用于跑单张测试图与现场留样复跑。
  * `armor_detector_node`：ROS 2 检测节点，调用同一份 `armor_core` 库，发布结构化坐标与画框结果图，并提供 `/armor_detector/save_sample` 同帧留样服务。
  * `mock_camera_node`：无实机时用来模拟 30 Hz 图像流的测试节点。
* `dual_camera_pkg`：沿用上次的海康 `hik_camera_node` 与迈德威视 `mv_camera_node`，新增了 `exposure_us`、`gain`、`timer_period_ms` 参数，并将发布队列改为 `KeepLast(1)`。

## 3. 构建与运行方式

### 3.1 环境依赖
* Ubuntu 22.04 + ROS 2 Humble
* OpenCV 4.5.4、`yaml-cpp`、`cv_bridge`
* ONNX Runtime C++ SDK（推荐 v1.32.0，放到 `<工作空间>/third_party/onnxruntime`，也可通过 `-DONNXRUNTIME_ROOT=...` 指定）：
```bash
mkdir -p ~/ros2_work/third_party && cd ~/ros2_work/third_party
curl -L -o ort.tgz https://github.com/microsoft/onnxruntime/releases/download/v1.32.0/onnxruntime-linux-x64-1.32.0.tgz
tar -xzf ort.tgz && mv onnxruntime-linux-x64-1.32.0 onnxruntime && rm ort.tgz
```

### 3.2 编译
```bash
source /opt/ros/humble/setup.bash
cd ~/ros2_work
colcon build --packages-select dual_camera_pkg armor_interfaces armor_detector --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

### 3.3 离线测试（三种模式切换：`traditional` / `deep_learning` / `hybrid`）
```bash
./install/armor_detector/lib/armor_detector/armor_offline_cli \
  --image src/armor_detector/data/offline_armor_720x432.jpg \
  --config src/armor_detector/config/offline_params.yaml \
  --mode hybrid \
  --out-image /tmp/out_hybrid.png --out-json /tmp/out_hybrid.json
```

### 3.4 实机运行（以海康相机为例，迈德威视把 `camera:=hik` 改为 `camera:=mv`）
* 终端 1（一键启动相机与检测节点，自动加载 16 MB 共享内存配置文件）：
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_work/install/setup.bash
ros2 launch armor_detector armor_system.launch.py camera:=hik mode:=hybrid exposure_us:=3000.0 gain:=8.0
```
* 终端 2（查看标注画面、检测消息、帧率与端到端延迟）：
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_work/install/setup.bash
export FASTRTPS_DEFAULT_PROFILES_FILE=$(ros2 pkg prefix armor_detector)/share/armor_detector/config/fastdds_shm.xml

ros2 run rqt_image_view rqt_image_view --ros-args -r image:=/armor_detector/result_image
# 另开终端看消息/帧率/延迟：
ros2 topic echo /armor_detector/armors
ros2 topic hz /camera/image_raw
ros2 topic hz /armor_detector/armors
ros2 topic delay /armor_detector/armors
```
* 现场同帧留样与离线复跑（第 7.2.3 节）：
```bash
ros2 service call /armor_detector/save_sample std_srvs/srv/Trigger "{}"
./install/armor_detector/lib/armor_detector/armor_offline_cli \
  --image /tmp/armor_samples/sample_original.png \
  --config src/armor_detector/config/camera_params.yaml \
  --mode hybrid --out-image /tmp/rerun.png --out-json /tmp/rerun.json
```

## 4. 消息契约与 QoS 配置

### 4.1 自定义消息（`armor_interfaces`）
`msg/Armor.msg`：
```text
uint8 RED=0
uint8 BLUE=1
uint8 color
geometry_msgs/Point32[4] corners  # 0:左灯条上端 1:右灯条上端 2:右灯条下端 3:左灯条下端，原图像素浮点坐标，z=0
```
`msg/ArmorArray.msg`：
```text
std_msgs/Header header            # 严格透传输入图像 header
Armor[] armors                    # 有效帧无目标时发布空数组，不设填 0 占位字段
```

### 4.2 话题与 QoS 策略
* 订阅原图 `/camera/image_raw`：显式设为 `rclcpp::SensorDataQoS().keep_last(1)`，只保最新帧，防止处理跟不上采集时队列积压延迟。若遇到空图、宽高为 0、步长与数据长度不匹配或转码异常，直接记错误日志并跳过，不发空数组。
* 发布检测 `/armor_detector/armors`：`KeepLast(1) + RELIABLE`，有效帧无目标正常发 `armors: []`，不发旧帧。
* 发布结果图 `/armor_detector/result_image`：`KeepLast(1) + RELIABLE`，在 `original.clone()` 独立副本上画框，兼容 `rqt_image_view`，无目标时发无框新图。
* Fast-DDS 大图传输配置（`config/fastdds_shm.xml`）：默认 Fast-DDS SHM 段上限只有 512 KB，超过后（720×432 约 933 KB，海康 1440×1080 约 4.66 MB）会退回 UDP 分片导致高帧率丢包。启用 16 MB SHM 段后，模拟 30 Hz 流测试实现 45/45 零丢包。

## 5. 设计记录与实测数据

### 5.1 目标物理属性与干扰物分析
* **光源与尺度**：两侧灯条自发光，中间数字贴纸和甲板本体靠反射环境光。2 m ~ 8 m 下 56 mm 灯条大约占 47 px ~ 12 px（8 m 时宽度只有 2~3 px），所以传统流程默认关闭闭运算和模糊（`enable_morph: false`），避免抹除远处小灯条。
* **主要干扰物**：
  * 天花板日光灯管（实拍图 `data/negative_fluorescent_lamp.png`）：白色高亮度，用外扩包络盒 `|R - B| >= 20` 直接剔除。
  * 讲义原图左侧红色场地灯柱：红且细长，但间距与中间暗底没有白色数字笔画，在内部图案校验级过滤。
  * 车体边缘反光条与车顶蓝灯：靠长宽比、内部图案对比度和“灯条独占”去重规则排除。

### 5.2 实机多曝光像素读数对比（海康 `MV-CS016-10UC`，1440×1080）
| 曝光挡位 (`exposure_us`) | 增益 (`gain`) | 全图背景均值 | 亮区均值/中位数 (>80) | 最大灰度 | 说明 |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **1200 us** | 8.0 | 1.78 | 157.0 | 226 | 背景压得很暗，红灯条不饱和，但暗室下数字贴纸几乎全黑 |
| **3000 us** | 8.0 | 4.39（15帧均值 6.34） | 226.0 | 235 | 背景仍干净，灯条亮度充足且保留明显红蓝差（实机默认挡位） |

### 5.3 分割依据与像素统计（讲义 720×432 离线图）
在 `data/offline_armor_720x432.jpg` 上统计 4 根灯条区域（668 像素）与纯背景（304,918 像素）的分布（脚本：`scripts/analyze_distributions.py`）：

| 像素筛选条件 | 保留灯条像素（共 668） | 灯条保留率 | 误放进背景像素（共 304,918） | 背景通过率 |
| :--- | :--- | :--- | :--- | :--- |
| `Gray > 40` | 550 | 82.3% | 24,341 | 7.983% |
| `Gray > 100` | 448 | 67.1% | 3,488 | 1.144% |
| **`Gray > 150`（离线采用）** | **351** | **52.5%** | **393** | **0.129%** |
| `|R - B| > 20` | 572 | 85.6% | 120,832 | 39.628% |
| `|R - B| > 60` | 359 | 53.7% | 7,799 | 2.558% |

![像素分布直方图](src/armor_detector/results/pixel_distribution_hist.png)

* **传统规则实现细节**：先用 `Gray > 150`（离线）/ `Gray > 120`（实机 `camera_params.yaml`，分辨率约翻倍因此最小灯条长度从 `8.0` 调到 `14.0`）滤掉 99.8% 以上背景；用 `minAreaRect` 四个顶点直接算相邻边长，避免 OpenCV `width/height/angle` 随倾角跳变；外扩 2 px 统计 `R-B` 抗灯芯发白；沿灯条主轴灰度剖面找最大梯度边缘消除高阈值造成的端点收缩；配对后截取两灯条中间 28×28 透视块做 Otsu 对比度与 Sobel 梯度验证（区分真数字与无图案灯柱），最后做部件独占冲突消解并输出审计日志。
* **深度学习与混合模式**：模型选用开源 YOLOv8n 四点关键点模型 `models/infantry_v8n_fp16.onnx`（输入 `[1,3,480,640]` float32，Letterbox 填充 114，置信度 0.45，NMS 0.45）。实测该模型输出颜色为 `0=BLUE, 1=RED`，关键点为逆时针，代码里做了重排与左右/上下规范化映射到 `0~3`。混合模式先用模型定位，再在外扩局部 ROI 内调传统灯条提取二次精定点（加回 `roi.x, roi.y` 偏移），偏离过大则回退到网络原始四点。

### 5.4 逐级通过表（讲义 720×432 离线原图）

**传统模式（`traditional`）**：
| 处理阶段 | 剩余候选总数 | 其中真目标 | 说明 |
| :--- | :--- | :--- | :--- |
| 阈值分割轮廓 (`Gray > 150`) | 40 | 灯条 4 根 | — |
| 单灯条筛选后 | 7 | 灯条 4 根 | 滤除白字与短噪点 |
| 几何配对后 | 5 | 装甲板 2 块 | 尚含 3 个无数字假配对 |
| 内部数字图案检验后 | 3 | 装甲板 2 块 | 滤除无笔画对比度的假配对 |
| 部件独占消解后 (`final_armors`) | **2** | **装甲板 2 块** | 触发一次同侧共用灯条去重（保留跨度 `25.51`，抑制 `51.62`） |

**深度学习（`deep_learning`）与混合（`hybrid`）**：
* `raw_anchors`: 6300 → `conf_filtered`: 3 → `color_and_bounds_valid`: 3 → `final_nms`: **2**；混合模式额外完成 `hybrid_roi_refined`: **2 / 2**。
* 负例测试：黑白方环测试图 `data/user_attached_test.jpg`（1024×1024）与实拍日光灯管图 `data/negative_fluorescent_lamp.png`（1440×1080）下，三种模式全部输出 **`n = 0`**，无误检。

### 5.5 帧率、耗时与延迟实测

| 测试场景 | 模式 | 相机帧率 | 结果帧率 | 单帧耗时 / 检测耗时 | 端到端延迟 | 同帧留样离线复跑误差 |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| 离线图（720×432）+ 模拟 30 Hz 流 | `traditional` | 30.0 Hz | 29.1 Hz (45/45) | 1.60 ~ 3.81 ms | 均值 3.19 ms (P95 4.27 ms) | 0.00000 px |
| 离线图（720×432）+ 模拟 30 Hz 流 | `deep_learning` | 30.0 Hz | 29.7 Hz (45/45) | ~14.4 ~ 18.7 ms | 均值 13.91 ms (P95 17.47 ms) | 0.00000 px |
| 离线图（720×432）+ 模拟 30 Hz 流 | `hybrid` | 30.0 Hz | 29.5 Hz (45/45) | ~15.9 ~ 19.2 ms | 均值 12.25 ms (P95 13.76 ms) | 0.00000 px |
| **海康实机（1440×1080，`3000 us`）** | **`hybrid`** | **64.26 Hz** | **18.83 Hz** | **检测 19.59 ms / 含绘图 21.5~36.3 ms** | **均值 61 ms (44~95 ms)** | **0.0000 px（完全一致）** |

> 实机跑 `hybrid` 时因 CPU 上做 1440×1080 ONNX 推理与绘图，节点处理频率约 18.8 Hz，低于相机 64 Hz；得益于订阅端显式设置 `keep_last(1)`，实测端到端延迟稳定在 61 ms（刚好处于 $(N-1)T_{\text{cam}} + t_{\text{proc}}$ 到 $NT_{\text{cam}} + t_{\text{proc}}$ 区间，无旧帧积压）。

## 6. 离线与实机留样结果

* 讲义离线原图三模式识别效果（均精准检出近处红 `4` 与远处蓝 `2`，`0~3` 点序正确）：

| 传统模式 (`traditional`) | 深度学习 (`deep_learning`) | 混合模式 (`hybrid`) |
| :---: | :---: | :---: |
| ![traditional](src/armor_detector/results/offline_traditional.png) | ![dl](src/armor_detector/results/offline_deep_learning.png) | ![hybrid](src/armor_detector/results/offline_hybrid.png) |

* 海康相机实机同帧留样（`exposure_us=3000.0, gain=8.0, mode=hybrid`）与 `1200 us` 低曝光对比：
  * 现场 `save_sample` 写出坐标：`color=0 (RED)`，`corners=[(619.5000, 521.0000), (1019.2462, 510.9323), (1027.9260, 667.1692), (619.5000, 680.0000)]`，`stamp=1797065364.205313552`。
  * 用 `armor_offline_cli` + `camera_params.yaml` 离线复跑 `src/armor_detector/results/live_3000us_original.png`，输出坐标与现场结果完全一致。

| 实机 `3000 us` 同帧留样标注图 | 实机 `1200 us` 低曝光原图对比 |
| :---: | :---: |
| ![live_3000us](src/armor_detector/results/live_3000us_marked.png) | ![live_1200us](src/armor_detector/results/live_1200us_raw.png) |

## 7. 失效边界与踩坑记录

1. **失效边界 1（超远距离尺度极限）**：距离超过约 10 m 时灯条像素长跌破 `min_light_length`（14 px）且宽度不足 2 px，中间数字笔画混叠，传统模式会在“单灯条筛选”或“内部图案检验”级漏检。
2. **失效边界 2（大角度翻滚 / 倒置）**：实测将装甲板（或相机）倒置 180° 时，红「3」变成倒置形状，深度学习置信度掉到阈值以下漏检（`n=0`）；且纯几何按左右上下排序在滚转角超过约 22° 后容易导致 `0~3` 点序错位。
3. **失效边界 3（过暗导致反射数字不可见）**：在 `3000 us` 短曝光室内暗环境下，实拍 `live_3000us_original.png` 的数字「3」区域平均灰度仅个位数，传统模式在 `geometric_pairs=1` 后于 `pattern_verified=0` 级被拦下；此时 `deep_learning` 与 `hybrid` 仍能稳定检出并精定点（`conf=0.957`）。
4. **实机调试踩坑**：
   * `rqt_image_view` 默认订阅 `/camera/image_raw`，需切到 `/armor_detector/result_image` 才显示识别框。
   * 未加载 `fastdds_shm.xml` 时，1440×1080 大图超过 Fast-DDS 默认 512 KB SHM 限制会退回 UDP 分片，在 `SensorDataQoS` 下出现明显丢帧。
