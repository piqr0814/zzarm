# C++ & ROS 2 作业仓库

## 目录说明
- [cpp_lib_demo/](cpp_lib_demo/)：第二次作业（8.1 C++17 与 CMake 统计库及测试）
- [ws/src/length_monitor/](ws/src/length_monitor/)：第二次作业（8.2 ROS 2 长度均值监控节点）
- [homework3_dual_camera_pkg/](homework3_dual_camera_pkg/)：第三次作业（海康与迈德威视工业相机 ROS 2 取流功能包及实机留样）
- [homework4_armor_detector/](homework4_armor_detector/)：第四次作业（实时装甲板识别系统：传统规则 / 深度学习 / 混合精定点三模式，含独立接口包与相机实机测试）
- [homework5_armor_pose/](homework5_armor_pose/)：**第五次作业（海康相机 9×6 内参标定、无状态 PnP 位姿解算库、ROS 2 实时测距与四工况实测验证）**

---

## 第五次作业速览（`homework5_armor_pose/`）
详见 [homework5_armor_pose/README.md](homework5_armor_pose/README.md)：
- `src/armor_interfaces/`：扩展消息 `ArmorPose.msg` / `ArmorPoseArray.msg`
- `src/armor_pose_solver/`：无状态 `pose_core` + 标定/离线复算 CLI + `armor_pose_node` + 标定参数与四工况卷尺对照结果

## 第四次作业速览（`homework4_armor_detector/`）
详见 [homework4_armor_detector/README.md](homework4_armor_detector/README.md)：
- `src/armor_interfaces/`：自定义消息 `Armor.msg` / `ArmorArray.msg`
- `src/armor_detector/`：无状态核心检测库 `armor_core`（零 ROS 依赖）+ 离线 CLI + ROS 2 实时节点 + 三模式实现与实机测试数据
- `src/dual_camera_pkg/`：接入海康 / 迈德威视相机的 ROS 2 取流节点

## 第二次作业构建与运行备忘
### 8.1 C++ / CMake
```bash
cd cpp_lib_demo
cmake -B build && cmake --build build && ./build/run_tests
```

### 8.2 ROS 2 节点（每个终端先执行 `export ROS_LOCALHOST_ONLY=1`）
```bash
source /opt/ros/humble/setup.bash
cd ws && colcon build && source install/setup.bash
ros2 run length_monitor pub_lengths_node
ros2 run length_monitor calc_mean_node
```
