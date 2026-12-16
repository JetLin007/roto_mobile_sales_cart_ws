cmake_minimum_required(VERSION 3.8)
project(service_config)
# 分层归属：L3-Service
# 约束（docs/00-接口裁决.md D6）：src/core 纯 C++（不 include rclcpp）；src/node 只做 ROS 壳

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(robot_msgs REQUIRED)
find_package(nlohmann_json REQUIRED)

include_directories(include)

# 配置热更新节点：core 纯逻辑（校验/持久化/回滚）+ node ROS 壳
add_executable(service_config_node
  src/core/config_manager.cpp
  src/node/config_node.cpp
)
ament_target_dependencies(service_config_node rclcpp robot_msgs nlohmann_json)

install(TARGETS service_config_node
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/
  DESTINATION include
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_config_manager
    test/test_config_manager.cpp
    src/core/config_manager.cpp
  )
  ament_target_dependencies(test_config_manager robot_msgs)
endif()

ament_package()
