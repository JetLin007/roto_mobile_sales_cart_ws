cmake_minimum_required(VERSION 3.8)
project(app_order_task)
# 分层归属：L3-App
# 约束（docs/00-接口裁决.md D6）：src/core 纯 C++（不 include rclcpp）；src/node 只做 ROS 壳

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(robot_msgs REQUIRED)

include_directories(include)

# 订单/任务编排节点：core 纯逻辑（账本+执行器）+ node ROS 壳
add_executable(app_order_task_node
  src/core/order_book.cpp
  src/core/action_executor.cpp
  src/node/order_task_node.cpp
)
ament_target_dependencies(app_order_task_node rclcpp robot_msgs)

install(TARGETS app_order_task_node
  DESTINATION lib/${PROJECT_NAME}
)

# 导出 core 头文件，供单测复用
install(DIRECTORY include/
  DESTINATION include
)

# core 层契约单测（L1 回归：账本裁决 + 数量恒等 + 执行器状态推进）
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_order_book
    test/test_order_book.cpp
    src/core/order_book.cpp
  )
  ament_target_dependencies(test_order_book robot_msgs)

  ament_add_gtest(test_action_executor
    test/test_action_executor.cpp
    src/core/action_executor.cpp
  )
  ament_target_dependencies(test_action_executor robot_msgs)
endif()

ament_package()
