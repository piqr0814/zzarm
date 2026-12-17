cmake_minimum_required(VERSION 3.8)
project(dual_camera_pkg)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# 查找 ROS 2 依赖
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)

# ==================== 1. 海康 MVS SDK 驱动节点 ====================
set(HIK_SDK_DIR "/opt/MVS" CACHE PATH "Path to Hikrobot MVS SDK")
if(EXISTS "${HIK_SDK_DIR}/include/MvCameraControl.h")
  add_executable(hik_camera_node src/hik_camera_node.cpp)
  target_include_directories(hik_camera_node PRIVATE "${HIK_SDK_DIR}/include")
  target_link_directories(hik_camera_node PRIVATE "${HIK_SDK_DIR}/lib/64")
  ament_target_dependencies(hik_camera_node rclcpp sensor_msgs)
  target_link_libraries(hik_camera_node MvCameraControl)
  install(TARGETS hik_camera_node DESTINATION lib/${PROJECT_NAME})
else()
  message(WARNING "Hikrobot MVS SDK not found at ${HIK_SDK_DIR}; skipping hik_camera_node.")
endif()

# ==================== 2. 迈德威视 SDK 驱动节点 ====================
# 默认从当前用户下载目录寻找，可通过 -DMV_SDK_DIR=... 覆盖
set(MV_SDK_DIR "$ENV{HOME}/Downloads/mindvision_sdk" CACHE PATH "Path to MindVision Linux SDK")
if(EXISTS "${MV_SDK_DIR}/include/CameraApi.h")
  add_executable(mv_camera_node src/mv_camera_node.cpp)
  target_include_directories(mv_camera_node PRIVATE "${MV_SDK_DIR}/include")
  target_link_directories(mv_camera_node PRIVATE "${MV_SDK_DIR}/lib/x64")
  ament_target_dependencies(mv_camera_node rclcpp sensor_msgs)
  target_link_libraries(mv_camera_node MVSDK)
  install(TARGETS mv_camera_node DESTINATION lib/${PROJECT_NAME})
else()
  message(WARNING "MindVision SDK not found at ${MV_SDK_DIR}; skipping mv_camera_node.")
endif()

ament_package()
