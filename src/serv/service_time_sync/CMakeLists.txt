cmake_minimum_required(VERSION 3.8)
project(service_time_sync)
# 分层归属：L4-Service（车端全局时间同步，与状态机解耦）

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(robot_msgs REQUIRED)

add_executable(time_sync_node
  src/time_sync_node.cpp
)
ament_target_dependencies(time_sync_node rclcpp robot_msgs)

install(TARGETS time_sync_node
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
