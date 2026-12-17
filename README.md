# C++ & ROS 2 作业仓库

## 目录说明
- [cpp_lib_demo/](cpp_lib_demo/)：第二次作业（8.1 C++17 与 CMake 统计库及测试）
- [ws/src/length_monitor/](ws/src/length_monitor/)：第二次作业（8.2 ROS 2 长度均值监控节点）
- [homework3_dual_camera_pkg/](homework3_dual_camera_pkg/)：第三次作业（海康与迈德威视工业相机 ROS 2 高帧率轮询取流包及实机留样）
- [homework4_armor_detector/](homework4_armor_detector/)：第四次作业（实时装甲板识别系统：传统规则 / 深度学习 / 混合精定点三模式，多线程并行 + 180° 倒置补检）
- [homework5_armor_pose/](homework5_armor_pose/)：**第五次作业（海康相机 9×6 内参标定、无状态 PnP 位姿解算库、ROS 2 实时测距与四工况实测验证）**

---

## 第五次作业速览（`homework5_armor_pose/`）
详见 [homework5_armor_pose/README.md](homework5_armor_pose/README.md)：
- `src/armor_interfaces/`：扩展消息 `ArmorPose.msg` / `ArmorPoseArray.msg`
- `src/armor_pose_solver/`：无状态 `pose_core` + 标定/离线复算 CLI + `armor_pose_node` + 标定参数与四工况卷尺对照结果

## 第四次作业速览（`homework4_armor_detector/`）
详见 [homework4_armor_detector/README.md](homework4_armor_detector/README.md)：
- `src/armor_interfaces/`：自定义消息 `Armor.msg` / `ArmorArray.msg`
- `src/armor_detector/`：无状态核心检测库 `armor_core`（零 ROS 依赖）+ 离线 CLI + 多线程 `armor_detector_node` + 三模式与吞吐/鲁棒性实测数据
- `src/dual_camera_pkg/`：接入海康 / 迈德威视相机的 ROS 2 独立线程轮询取流节点

## 第二次作业说明与运行备忘（§8.1 ~ §8.3）
### 8.1 C++ / CMake 构建与测试
```bash
cd cpp_lib_demo
cmake -B build && cmake --build build && ./build/run_tests
```

### 8.2 ROS 2 节点运行（每个终端先执行 `export ROS_LOCALHOST_ONLY=1`）
```bash
source /opt/ros/humble/setup.bash
cd ws && colcon build && source install/setup.bash
ros2 run length_monitor pub_lengths_node
ros2 run length_monitor calc_mean_node
```

### 8.3 节点接口、输入输出与问题记录
* **节点与话题**：发布节点 `pub_lengths_node` 每秒向 `/input_lengths`（`example_interfaces/msg/Float64MultiArray`）发送一批数据；计算节点 `calc_mean_node` 订阅该话题并调用 `meanLength()`，有效时向 `/length_mean`（`example_interfaces/msg/Float64`）发布均值，空数组仅打印 WARN 日志且**不发布**。
* **四组轮询输入与输出对照**：
  * `[1.0, 2.0, 3.0]` → `/length_mean` 发布 `2.0000`
  * `[]`（空数组） → 跳过发布（控制台告警 `Received empty array; skipping publish.`）
  * `[4.0, 6.0]` → `/length_mean` 发布 `5.0000`
  * `[10.0, 10.0, 10.0]` → `/length_mean` 发布 `10.0000`
* **为何空数组不能返回 `0`**：长度单位下 `0.0` 是一个合法的实际几何值；若用 `0` 代表“无数据”，下游无法区分“真实均值为 0”和“空输入”，因此 8.1 库函数用 `std::optional<double>`（空则返回 `std::nullopt`）与业务结果语义隔离，节点端也严禁补发 `0` 或复发上一次旧值。
* **遇到的问题与解决**：测试初期同局域网存在其它节点重名话题导致干扰，通过每终端设置 `export ROS_LOCALHOST_ONLY=1` 隔离本机 DDS 通信解决；并在 `main.cpp` 补充空数组与刚好等于阈值 `10.0` 的边界单测确保 `>=` 判断无偏差。
