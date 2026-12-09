cmake_minimum_required(VERSION 3.8)
project(service_logger)
# 分层归属：L3-Service
# 约束（docs/00-接口裁决.md D6）：src/core 纯 C++（不 include rclcpp）；src/node 只做 ROS 壳

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(robot_msgs REQUIRED)

include_directories(include)

# 日志分级落盘节点：core 写盘/轮转 + node ROS 壳
add_executable(service_logger_node
  src/core/log_sink.cpp
  src/node/logger_node.cpp
)
ament_target_dependencies(service_logger_node rclcpp robot_msgs)

install(TARGETS service_logger_node
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/
  DESTINATION include
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_log_sink
    test/test_log_sink.cpp
    src/core/log_sink.cpp
  )
  ament_target_dependencies(test_log_sink robot_msgs)
endif()

ament_package()
