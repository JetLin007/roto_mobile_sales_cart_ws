cmake_minimum_required(VERSION 3.8)
project(app_alarm_warn)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(robot_msgs REQUIRED)
find_package(std_msgs REQUIRED)

add_executable(app_alarm_warn_node
  alarm_warn_node.cpp
)
ament_target_dependencies(app_alarm_warn_node rclcpp robot_msgs std_msgs)

# 联调专用：PC 端经 cmd/device 远程开/关模拟异常告警
add_executable(sim_alarm_control_node
  src/sim_alarm_control_node.cpp
)
ament_target_dependencies(sim_alarm_control_node rclcpp robot_msgs)

install(TARGETS app_alarm_warn_node sim_alarm_control_node
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()