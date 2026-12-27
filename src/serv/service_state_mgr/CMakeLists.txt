cmake_minimum_required(VERSION 3.8)
project(service_state_mgr)
# 分层归属：L3-Service
# 约束（docs/00-接口裁决.md D6）：src/core 纯 C++（不 include rclcpp）；src/node 只做 ROS 壳

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(robot_msgs REQUIRED)
find_package(std_msgs REQUIRED)

include_directories(include)

# 整车状态机节点：core 纯逻辑 + node ROS 壳
add_executable(state_mgr_node
  src/core/state_machine.cpp
  src/core/motion_arbiter.cpp
  src/node/state_mgr_node.cpp
)
ament_target_dependencies(state_mgr_node rclcpp robot_msgs std_msgs)

install(TARGETS state_mgr_node
  DESTINATION lib/${PROJECT_NAME}
)

# 导出 core 头文件，供单测或其他包复用
install(DIRECTORY include/
  DESTINATION include
)

# core 层契约单测（L1 回归：状态转移表 / 自检 / 心跳降级）
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_state_machine
    test/test_state_machine.cpp
    src/core/state_machine.cpp
  )
  ament_target_dependencies(test_state_machine robot_msgs)
  # 运动仲裁器契约单测（L1 回归：优先级 / 过期 / 多源覆盖）
  ament_add_gtest(test_motion_arbiter
    test/test_motion_arbiter.cpp
    src/core/motion_arbiter.cpp
  )
  ament_target_dependencies(test_motion_arbiter robot_msgs)
endif()

ament_package()
