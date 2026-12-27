cmake_minimum_required(VERSION 3.8)
project(driver_remote_24g)
# 分层归属：L2-HAL 输入（2.4G 遥控）
# 约束（docs/00-接口裁决.md D6）：src/core 纯 C++（不 include rclcpp）；ROS 壳在 src/
# 与 driver_chassis_rs485 解耦：本包自带 core/modbus_rtu，不依赖底盘包。

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(robot_msgs REQUIRED)
find_package(std_msgs REQUIRED)

include_directories(include)

# 导出 core 头文件（纯逻辑层，供 node 层与单测复用）
install(DIRECTORY include/
  DESTINATION include
)

# ---- 驱动库：ROS 壳基类 + 纯逻辑层（hw/stub 子类链接此库）----
add_library(remote_driver_base_lib STATIC
  src/remote_driver_base.cpp
  src/core/remote_controller.cpp
  src/core/modbus_rtu.cpp
)
target_include_directories(remote_driver_base_lib PUBLIC include)
ament_target_dependencies(remote_driver_base_lib rclcpp robot_msgs std_msgs)

# ---- stub 可执行（无真实硬件，跑通 ROS 发布链路）----
add_executable(driver_remote_stub src/remote_stub_impl.cpp)
target_link_libraries(driver_remote_stub remote_driver_base_lib)
ament_target_dependencies(driver_remote_stub rclcpp robot_msgs std_msgs)

# ---- hw 可执行（真实硬件：termios + Modbus RTU 主站）----
add_executable(driver_remote_hw src/remote_hw_impl.cpp)
target_link_libraries(driver_remote_hw remote_driver_base_lib)
ament_target_dependencies(driver_remote_hw rclcpp robot_msgs std_msgs)

install(TARGETS driver_remote_stub driver_remote_hw
  DESTINATION lib/${PROJECT_NAME}
)

# ---- 单测 ----
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  # Modbus RTU 编解码契约（不拉起 ROS 节点）
  ament_add_gtest(test_modbus_rtu
    test/test_modbus_rtu.cpp
    src/core/modbus_rtu.cpp
  )
  target_include_directories(test_modbus_rtu PRIVATE include)

  # 遥控安全映射器契约（按键解析/档位/限幅/急停/通讯丢失）
  ament_add_gtest(test_remote_controller
    test/test_remote_controller.cpp
    src/core/remote_controller.cpp
  )
  target_include_directories(test_remote_controller PRIVATE include)
endif()

ament_package()
