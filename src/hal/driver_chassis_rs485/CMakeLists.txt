cmake_minimum_required(VERSION 3.8)
project(driver_chassis_rs485)
# 分层归属：L2-HAL 底盘
# 约束（docs/00-接口裁决.md D6）：src/core 纯 C++（不 include rclcpp）；ROS 壳在 src/

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(robot_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

include_directories(include)

# 导出 core 头文件（纯逻辑层，供 node 层与单测复用）
install(DIRECTORY include/
  DESTINATION include
)

# ---- 驱动库：ROS 壳基类 + 纯逻辑层（hw/stub 子类链接此库）----
add_library(chassis_driver_base_lib STATIC
  src/chassis_driver_base.cpp
  src/core/chassis_controller.cpp
  src/core/modbus_rtu.cpp
  src/core/ymodem_sender.cpp
)
target_include_directories(chassis_driver_base_lib PUBLIC include)
ament_target_dependencies(chassis_driver_base_lib rclcpp robot_msgs)

# ---- stub 可执行（无真实硬件，跑通 ROS 控制环）----
add_executable(driver_chassis_stub src/chassis_stub_impl.cpp)
target_link_libraries(driver_chassis_stub chassis_driver_base_lib)
ament_target_dependencies(driver_chassis_stub rclcpp robot_msgs)

# ---- hw 可执行（真实硬件：termios + Modbus RTU 主站）----
add_executable(driver_chassis_hw src/chassis_hw_impl.cpp)
target_link_libraries(driver_chassis_hw chassis_driver_base_lib)
ament_target_dependencies(driver_chassis_hw rclcpp robot_msgs)

install(TARGETS driver_chassis_stub driver_chassis_hw
  DESTINATION lib/${PROJECT_NAME}
)

# ---- 单测 ----
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  # Step A：Modbus RTU 编解码契约（不拉起 ROS 节点）
  ament_add_gtest(test_modbus_rtu
    test/test_modbus_rtu.cpp
    src/core/modbus_rtu.cpp
  )
  target_include_directories(test_modbus_rtu PRIVATE include)

  # Step B：底盘安全控制器契约（模式机/看门狗/限幅/在线）
  ament_add_gtest(test_chassis_controller
    test/test_chassis_controller.cpp
    src/core/chassis_controller.cpp
  )
  target_include_directories(test_chassis_controller PRIVATE include)

  # Step C：YMODEM 发送协议契约（fake 对端回环）
  ament_add_gtest(test_ymodem_sender
    test/test_ymodem_sender.cpp
    src/core/ymodem_sender.cpp
  )
  target_include_directories(test_ymodem_sender PRIVATE include)
endif()

ament_package()
