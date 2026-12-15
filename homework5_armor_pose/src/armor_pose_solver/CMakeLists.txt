cmake_minimum_required(VERSION 3.8)
project(armor_pose_solver)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(OpenCV REQUIRED)
find_package(yaml-cpp REQUIRED)

# ==================== 1. 无状态纯 C++ 核心解算库（零 ROS 依赖） ====================
add_library(pose_core SHARED
  src/core/camera_model.cpp
  src/core/pnp_solver.cpp
  src/core/pose_visualizer.cpp
)

target_include_directories(pose_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${OpenCV_INCLUDE_DIRS}
)
target_link_libraries(pose_core PUBLIC ${OpenCV_LIBS})

# ==================== 2. 无 ROS 依赖离线工具（标定 & 位姿复算） ====================
add_executable(calibrate_camera_cli src/calibrate_camera_cli.cpp)
target_link_libraries(calibrate_camera_cli PRIVATE pose_core)

add_executable(armor_pose_offline_cli src/pose_offline_main.cpp)
target_link_libraries(armor_pose_offline_cli PRIVATE pose_core yaml-cpp)

# ==================== 3. ROS 2 实时位姿节点 ====================
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(armor_interfaces REQUIRED)

add_executable(armor_pose_node src/armor_pose_node.cpp)
ament_target_dependencies(armor_pose_node
  rclcpp
  sensor_msgs
  std_srvs
  cv_bridge
  armor_interfaces
)
target_link_libraries(armor_pose_node pose_core yaml-cpp)

install(TARGETS
  pose_core
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(TARGETS
  calibrate_camera_cli
  armor_pose_offline_cli
  armor_pose_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY config launch assets scripts
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
