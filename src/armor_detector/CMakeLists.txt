cmake_minimum_required(VERSION 3.10)
project(armor_detector)

# 设置 C++ 标准
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# 编译选项
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -O3)
endif()

# ==================== 0. 外部库开关与宏定义 ====================
option(ARMOR_DETECTOR_USE_MVSDK "Use MindVision Industrial Camera SDK" OFF)

# ==================== 1. 查找所有依赖 ====================
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED)
find_package(std_msgs REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(ament_index_cpp REQUIRED)

# ==================== 2. 编译自定义消息 (ArmorTarget.msg) ====================
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/ArmorTarget.msg"
  DEPENDENCIES std_msgs sensor_msgs
)

# 获取rosidl类型支持目标
rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} "rosidl_typesupport_cpp")

# ==================== 3. 编译 camera_node ====================
add_executable(camera_node 
  src/node/camera_node.cpp
  src/armor_camera_capture.cpp
)

ament_target_dependencies(camera_node 
  rclcpp 
  sensor_msgs 
  cv_bridge 
  OpenCV
)

target_link_libraries(camera_node Eigen3::Eigen)

# 添加rosidl依赖
add_dependencies(camera_node ${cpp_typesupport_target})

if(ARMOR_DETECTOR_USE_MVSDK)
  target_compile_definitions(camera_node PRIVATE ARMOR_DETECTOR_USE_MVSDK)
  target_link_libraries(camera_node MVSDK) 
  message(STATUS ">>>> [Building with MindVision SDK Support] <<<<")
else()
  message(STATUS ">>>> [Building with Video File / USB Camera Support] <<<<")
endif()

target_include_directories(camera_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  ${OpenCV_INCLUDE_DIRS}
)

# ==================== 4. 编译 detect_node ====================
add_executable(detect_node 
  src/node/detect_node.cpp 
  src/detector/armor_detector.cpp 
  src/detector/armor_detector_preprocess.cpp 
  src/detector/armor_detector_core.cpp 
  src/detector/armor_yolo.cpp
  src/detector/armor_detector_lightbar.cpp
  src/detector/armor_detector_matching.cpp
  src/visualizer/armor_detector_visualization.cpp 
  src/tracker/armor_detector_tracking.cpp
  src/node/uart_protocol.cpp 
  src/node/uart_work.cpp
  src/tracker/armor_ekf.cpp
  src/solver/trajectory_solver.cpp
  src/detector/pnp_solver.cpp
)

ament_target_dependencies(detect_node 
  rclcpp 
  sensor_msgs 
  cv_bridge 
  OpenCV 
  std_msgs
  tf2_ros
  tf2_geometry_msgs
  visualization_msgs
  geometry_msgs
  ament_index_cpp
)

target_link_libraries(detect_node Eigen3::Eigen)

if(TARGET ${cpp_typesupport_target})
  target_link_libraries(detect_node "${cpp_typesupport_target}")
endif()

target_include_directories(detect_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<BUILD_INTERFACE:${CMAKE_CURRENT_BINARY_DIR}/rosidl_generator_cpp>
)

# ==================== 5. 安装与打包 ====================
install(TARGETS
  camera_node
  detect_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch model
  DESTINATION share/${PROJECT_NAME}
)

ament_export_dependencies(rosidl_default_runtime)

ament_package()
