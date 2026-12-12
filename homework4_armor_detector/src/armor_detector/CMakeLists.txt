cmake_minimum_required(VERSION 3.8)
project(armor_detector)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(OpenCV REQUIRED)
find_package(yaml-cpp REQUIRED)

# ONNX Runtime C++ SDK（与 ROS 完全解耦，支持多路径自动探测）
set(ONNXRUNTIME_ROOT "" CACHE PATH "Path to ONNX Runtime SDK")
if(NOT ONNXRUNTIME_ROOT)
  if(DEFINED ENV{ONNXRUNTIME_ROOT} AND EXISTS "$ENV{ONNXRUNTIME_ROOT}/include/onnxruntime_cxx_api.h")
    set(ONNXRUNTIME_ROOT "$ENV{ONNXRUNTIME_ROOT}")
  else()
    foreach(_cand
      "${CMAKE_CURRENT_SOURCE_DIR}/../../third_party/onnxruntime"
      "$ENV{HOME}/ros2_work/third_party/onnxruntime"
      "/opt/onnxruntime"
      "/usr/local")
      if(EXISTS "${_cand}/include/onnxruntime_cxx_api.h")
        set(ONNXRUNTIME_ROOT "${_cand}")
        break()
      endif()
    endforeach()
  endif()
endif()

if(NOT EXISTS "${ONNXRUNTIME_ROOT}/include/onnxruntime_cxx_api.h")
  message(FATAL_ERROR
    "ONNX Runtime SDK not found. Download onnxruntime-linux-x64-1.20+ (or v1.32.0) "
    "to <ws>/third_party/onnxruntime or pass -DONNXRUNTIME_ROOT=/path/to/onnxruntime.")
endif()
message(STATUS "Using ONNX Runtime SDK: ${ONNXRUNTIME_ROOT}")

set(ONNXRUNTIME_INCLUDE_DIR "${ONNXRUNTIME_ROOT}/include")
set(ONNXRUNTIME_LIB_DIR "${ONNXRUNTIME_ROOT}/lib")

# ==================== 1. 无状态核心检测库 armor_core（严禁依赖 ROS / cv_bridge） ====================
add_library(armor_core SHARED
  src/core/config.cpp
  src/core/traditional_detector.cpp
  src/core/dl_detector.cpp
  src/core/armor_detector.cpp
  src/core/visualizer.cpp
)

target_include_directories(armor_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${OpenCV_INCLUDE_DIRS}
  ${ONNXRUNTIME_INCLUDE_DIR}
)

target_link_directories(armor_core PUBLIC ${ONNXRUNTIME_LIB_DIR})
target_link_libraries(armor_core PUBLIC
  ${OpenCV_LIBS}
  yaml-cpp
  onnxruntime
)
set_target_properties(armor_core PROPERTIES
  BUILD_RPATH "${ONNXRUNTIME_LIB_DIR}"
  INSTALL_RPATH "${ONNXRUNTIME_LIB_DIR};\$ORIGIN"
)

# ==================== 2. 独立离线测试程序（不依赖 ROS） ====================
add_executable(armor_offline_cli src/offline_main.cpp)
target_link_libraries(armor_offline_cli PRIVATE armor_core)
set_target_properties(armor_offline_cli PROPERTIES
  BUILD_RPATH "${ONNXRUNTIME_LIB_DIR}"
  INSTALL_RPATH "${ONNXRUNTIME_LIB_DIR};${CMAKE_INSTALL_PREFIX}/lib"
)

# ==================== 3. ROS 2 外层接入节点 ====================
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(armor_interfaces REQUIRED)

add_executable(armor_detector_node src/armor_detector_node.cpp)
ament_target_dependencies(armor_detector_node
  rclcpp
  sensor_msgs
  std_srvs
  cv_bridge
  armor_interfaces
)
target_link_libraries(armor_detector_node armor_core)
set_target_properties(armor_detector_node PROPERTIES
  BUILD_RPATH "${ONNXRUNTIME_LIB_DIR}"
  INSTALL_RPATH "${ONNXRUNTIME_LIB_DIR};${CMAKE_INSTALL_PREFIX}/lib"
)

add_executable(mock_camera_node src/mock_camera_node.cpp)
ament_target_dependencies(mock_camera_node
  rclcpp
  sensor_msgs
)
target_link_libraries(mock_camera_node ${OpenCV_LIBS})

install(TARGETS
  armor_core
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(TARGETS
  armor_offline_cli
  armor_detector_node
  mock_camera_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY config models launch data scripts
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
