cmake_minimum_required(VERSION 3.8)
project(driver_rtk)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(robot_msgs REQUIRED)

include_directories(include)

# ---- ROS 壳节点（串口收发 + topic 发布）----
add_executable(rtk_node src/node/rtk_node.cpp)
ament_target_dependencies(rtk_node rclcpp std_msgs sensor_msgs robot_msgs)

install(TARGETS rtk_node
  DESTINATION lib/${PROJECT_NAME})

# ---- gtest：纯逻辑核心（不链接 rclcpp）----
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_nmea_core test/test_nmea_core.cpp)
  target_include_directories(test_nmea_core PRIVATE include)
endif()

ament_package()
