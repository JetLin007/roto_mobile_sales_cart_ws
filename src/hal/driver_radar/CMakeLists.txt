cmake_minimum_required(VERSION 3.8)
project(driver_radar)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# 分层归属：L2-HAL
# 约束（docs/00-接口裁决.md D6）：radar_core.hpp 纯 C++（不 include rclcpp）；node 只做 ROS 壳。
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(robot_msgs REQUIRED)
find_package(std_msgs REQUIRED)

# radar_core 为 header-only 纯逻辑核心。

# ROS 壳节点
add_executable(radar_node
  src/node/radar_node.cpp
)
target_include_directories(radar_node PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
ament_target_dependencies(radar_node rclcpp robot_msgs std_msgs)

install(TARGETS radar_node
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_radar_core test/test_radar_core.cpp)
  target_include_directories(test_radar_core PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
  ament_target_dependencies(test_radar_core rclcpp robot_msgs)
endif()

ament_package()
