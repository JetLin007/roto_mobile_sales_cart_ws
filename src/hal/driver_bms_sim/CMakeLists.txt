cmake_minimum_required(VERSION 3.8)
project(driver_bms_sim)
# 分层归属：L2-HAL（模拟实现，仅用于无外设的云端联调）

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(robot_msgs REQUIRED)

add_executable(driver_bms_sim
  src/bms_sim_node.cpp
)
ament_target_dependencies(driver_bms_sim rclcpp robot_msgs)

install(TARGETS driver_bms_sim
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
