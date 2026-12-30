cmake_minimum_required(VERSION 3.8)
project(driver_npu_perception)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# 分层归属：L2-HAL 预留
# 约束（docs/00-接口裁决.md D6）：include/.../perception_core.hpp 纯 C++（不 include rclcpp）；
# src/node 只做 ROS 壳。rknn 推理库后续在此追加（本骨架先不链接，保持可独立编译）。
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(robot_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)

# perception_core 为 header-only 纯逻辑核心。

# ROS 壳节点（订阅图像 → 发检测结果；推理部分后续接 rknn）
add_executable(npu_perception_node
  src/node/npu_perception_node.cpp
)
target_include_directories(npu_perception_node PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include)
ament_target_dependencies(npu_perception_node rclcpp robot_msgs sensor_msgs)

install(TARGETS npu_perception_node
  DESTINATION lib/${PROJECT_NAME}
)

# 单元测试
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_perception_core test/test_perception_core.cpp)
  target_include_directories(test_perception_core PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include)
  ament_target_dependencies(test_perception_core rclcpp robot_msgs)
endif()

ament_package()
