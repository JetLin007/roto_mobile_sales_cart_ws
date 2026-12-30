cmake_minimum_required(VERSION 3.8)
project(app_auto_nav)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(robot_msgs REQUIRED)
find_package(std_msgs REQUIRED)

# auto_nav_logic 为 header-only 纯逻辑核心（include/app_auto_nav/auto_nav_logic.hpp），
# 不单独建库；节点与测试直接 include 该头。

# ROS 壳节点
add_executable(app_auto_nav_node
  src/node/auto_nav_node.cpp
)
target_include_directories(app_auto_nav_node PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include)
ament_target_dependencies(app_auto_nav_node rclcpp robot_msgs std_msgs)

install(TARGETS app_auto_nav_node
  DESTINATION lib/${PROJECT_NAME}
)

# 单元测试
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_auto_nav_logic test/test_auto_nav_logic.cpp)
  target_include_directories(test_auto_nav_logic PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include)
  ament_target_dependencies(test_auto_nav_logic rclcpp robot_msgs std_msgs)
endif()

ament_package()
