# 相机标定与装甲板实时位姿解算（第五次作业）

## 1. 简介
基于前次作业的工业相机取流与实时装甲板识别系统（第四讲 上），完成海康工业相机（1440×1080）9×6 棋盘格内参标定、无状态 PnP 位姿解算库及 ROS 2 实时测距节点，并完成四工况卷尺实测对照。

## 2. 工程结构
* `src/armor_interfaces`：自定义消息接口包（在 `Armor` 基础上新增 `ArmorPose.msg`、`ArmorPoseArray.msg`）
* `src/armor_pose_solver`（`pose_core`）：无状态 C++17 核心解算库（`SOLVEPNP_IPPE` + `solvePnPRefineLM` 择优与红蓝重投影绘制），仅依赖 OpenCV，零 ROS 依赖
* `src/armor_pose_solver`（离线工具）：`calibrate_camera_cli`（标定生成 `camera.yml` 并独立评估留出集 RMS）与 `armor_pose_offline_cli`（读取同帧留样离线复算）
* `src/armor_pose_solver`（实时节点）：`armor_pose_node`（时间同步匹配原图，输出 `/armor_pose/poses` 与 `/armor_pose/debug_image`）

## 3. 构建及运行方式

### 3.1 环境依赖
* Ubuntu 22.04 / ROS 2 Humble / OpenCV 4.5 / yaml-cpp / cv_bridge
* 联合运行时需同工作空间下的 `dual_camera_pkg` 与 `armor_detector`（见 [homework4_armor_detector/](../homework4_armor_detector/)）

### 3.2 编译方式
```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select dual_camera_pkg armor_interfaces armor_detector armor_pose_solver --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

### 3.3 运行方式
* 离线相机标定与留出验证（配套 `src/armor_pose_solver/assets/chessboard_9x6_25mm.pdf`，打印实测方格 24.0 mm）：
```bash
./install/armor_pose_solver/lib/armor_pose_solver/calibrate_camera_cli \
  --calib-dir ~/calib_data/train --holdout-dir ~/calib_data/holdout \
  --cols 9 --rows 6 --square-mm 24.0 \
  --out-yaml src/armor_pose_solver/config/camera.yml --out-debug-dir /tmp/calib_debug
```
* 终端 1（一键启动相机 + 识别 + PnP 解算，默认 4 Worker 并行）：
```bash
ros2 launch armor_pose_solver armor_pose_system.launch.py camera:=hik mode:=hybrid exposure_us:=3000.0 gain:=8.0 worker_threads:=4
```
* 终端 2（查看同帧红蓝重投影调试图与位姿数据）：
```bash
export FASTRTPS_DEFAULT_PROFILES_FILE=$(ros2 pkg prefix armor_detector)/share/armor_detector/config/fastdds_shm.xml
ros2 run rqt_image_view rqt_image_view --ros-args -r image:=/armor_pose/debug_image
ros2 topic echo /armor_pose/poses
```
* 同帧留样与离线复算一致校验：
```bash
ros2 service call /armor_pose/save_sample std_srvs/srv/Trigger "{}"
./install/armor_pose_solver/lib/armor_pose_solver/armor_pose_offline_cli \
  --camera-yaml src/armor_pose_solver/config/camera.yml \
  --detections-json src/armor_pose_solver/results/live_cond1_input.json \
  --image src/armor_pose_solver/results/live_cond1_original.png
```

## 4. 坐标系与消息配置
* 实物尺寸：小装甲板 `0.135 m × 0.055 m`，大装甲板 `0.230 m × 0.055 m`（`src/armor_pose_solver/config/pose_params.yaml`）
* 物体系定义：原点在装甲板中心，$X_O$ 向右、$Y_O$ 向下、$Z_O$ 指向板面内侧，四点严格按 `0(TL), 1(TR), 2(BR), 3(BL)` 对应 `(-W/2,-H/2,0) -> (+W/2,-H/2,0) -> (+W/2,+H/2,0) -> (-W/2,+H/2,0)`
* 话题发布：`/armor_pose/poses`（`ArmorPoseArray`，透传原图时间戳与 `frame_id`，无目标发空数组 `poses: []`）；`/armor_pose/debug_image`（同帧红圈实测点、蓝点重投影点与 `X(R)/Y(G)/Z(B)` 三轴）

## 5. 标定参数与实测数据
* **标定板规格与采集范围**：9×6 内角点、打印实测方格 `24.0 mm`；手持标定板在 `0.35 ~ 0.90 m` 距离范围、正对及 Yaw/Pitch ±20°~40°、Roll ±15°~30° 倾斜姿态下覆盖画面中下部及四角采集（`1440×1080`）。
* **重投影误差记录**：标定集有效 `36 / 37` 张，`Calib RMS = 0.3538 px`；独立留出集 `12` 张均值 **`Holdout RMS = 0.3053 px`**（代表帧：`holdout_000: 0.2654 px`、`holdout_003: 0.2834 px`、`holdout_006: 0.4142 px`、`holdout_009: 0.2839 px`）。
* **内参结果（`src/armor_pose_solver/config/camera.yml`）**：`fx = 1796.17`，`fy = 1793.89`，`cx = 743.87`，`cy = 535.52`，畸变系数 `[-0.07594, 0.03008, -0.00058, 0.00352, 0.27524]`。
* **四工况卷尺对照（基准：镜头前端面至装甲板中心，工况 1 离线复算与在线偏差 `0.000000 m`）**：

| 测试工况 | 卷尺实测 | 解算 `Z_c` | 解算 `d` | `d` 相对误差 | 重投影 `RMS` |
| :--- | :--- | :--- | :--- | :--- | :--- |
| 1. 近处正对 | `0.60 m` | `0.603 m` | `0.606 m` | `+1.0%` | `1.27 px` |
| 2. 远处正对 | `1.50 m` | `1.495 m` | `1.506 m` | `+0.4%` | `0.56 px` |
| 3. 画面边缘（右上） | `1.30 m` | `1.283 m` | `1.365 m` | `+5.0%` | `1.26 px` |
| 4. 明显倾斜（~40°旋转） | `1.18 m` | `1.200 m` | `1.242 m` | `+5.2%` | `0.92 px` |

## 6. 标定与实机调试留样
![留出图角点重投影验证](src/armor_pose_solver/results/calib_holdout_debug.jpg)
![工况1近处正对](src/armor_pose_solver/results/live_cond1_near_0.6m.jpg)
![工况2远处正对](src/armor_pose_solver/results/live_cond2_far_1.5m.jpg)
![工况3画面边缘](src/armor_pose_solver/results/live_cond3_edge_1.3m.jpg)
![工况4明显倾斜](src/armor_pose_solver/results/live_cond4_tilt_1.18m.jpg)

## 7. 误差与边界分析
* **基准与光晕偏置**：卷尺贴在镜头外壳前端，PnP 解算原点在镜头内部光心，两者存在固定厘米级基准偏置；近/中距离正对误差均在 1% 以内。
* **画面极端边缘**：工况 3、4 位于画面最右上/上边缘（标定九宫格上行覆盖较少区域），加上手拉卷尺斜向测量偏差，欧氏距离误差约 5%，但重投影 RMS 仍保持 `0.92~1.26 px`，三轴方向无跳变。
* **逆光与色偏**：强逆光下灯条略微过曝发白易导致深度学习颜色误判，现已在混合精修阶段结合窄灯条光晕 `R-B` 投票自动纠偏，不影响四点几何与 PnP 测距精度。
