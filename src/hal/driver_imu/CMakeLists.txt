cmake_minimum_required(VERSION 3.8)
project(driver_imu)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# 分层归属：L2-HAL
# 约束（docs/00-接口裁决.md D6）：imu_core.hpp 纯 C++（不 include rclcpp）；node 只做 ROS 壳。
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(robot_msgs REQUIRED)

# imu_core 为 header-only 纯逻辑核心。

# ROS 壳节点
add_executable(imu_node
  src/node/imu_node.cpp
)
target_include_directories(imu_node PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
ament_target_dependencies(imu_node rclcpp sensor_msgs std_msgs robot_msgs)

install(TARGETS imu_node
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_imu_core test/test_imu_core.cpp)
  target_include_directories(test_imu_core PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
  ament_target_dependencies(test_imu_core rclcpp sensor_msgs)
endif()

ament_package()
