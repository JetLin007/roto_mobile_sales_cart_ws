cmake_minimum_required(VERSION 3.8)
project(driver_bms)

# 分层归属：L2-HAL 交互（架构裁决 D6）
#   src/core 纯 C++：PYLON HEX-ASCII 帧编解码 + 0x42 DATAINFO 解析 + termios 主站
#                     （不 include rclcpp，可在 x86 构建机直接 gtest）
#   src/node 只做 ROS 壳：worker 线程事务、1Hz 保活发布、兜底数据、告警边沿

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(robot_msgs REQUIRED)

# ---- core 静态库：协议 + 解析 + 串口主站（无 ROS 依赖）----
add_library(bms_core STATIC
  src/core/pylon_codec.cpp
  src/core/bms_analog.cpp
  src/core/pylon_master.cpp
)
target_include_directories(bms_core PUBLIC
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
)

# ---- ROS 节点 ----
add_executable(driver_bms_node
  src/node/driver_bms_node.cpp
)
target_link_libraries(driver_bms_node bms_core)
ament_target_dependencies(driver_bms_node rclcpp robot_msgs)

install(TARGETS driver_bms_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

ament_export_include_directories(include)

# ---- 单元测试：协议金标准 + DATAINFO 解析（x86 可跑，无硬件/ROS 依赖）----
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_pylon_codec
    test/test_pylon_codec.cpp
    src/core/pylon_codec.cpp
  )
  target_include_directories(test_pylon_codec PRIVATE include)

  ament_add_gtest(test_bms_analog
    test/test_bms_analog.cpp
    src/core/bms_analog.cpp
    src/core/pylon_codec.cpp
  )
  target_include_directories(test_bms_analog PRIVATE include)
endif()

ament_package()
