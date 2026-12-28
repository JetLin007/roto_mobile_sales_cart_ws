cmake_minimum_required(VERSION 3.8)
project(driver_gps)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(robot_msgs REQUIRED)
find_package(std_msgs REQUIRED)

# ---- core 静态库：ZL-GPS-012 Modbus-RTU 编解码/解析/串口主站（无 ROS 依赖）----
add_library(gps_core STATIC
  src/core/modbus_rtu.cpp
  src/core/gps_codec.cpp
  src/core/gps_master.cpp
)
target_include_directories(gps_core PUBLIC
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
)

# ---- 公共头 ----
include_directories(include)

# ---- STUB 实现（仿真，无需硬件）----
add_executable(driver_gps_stub
  src/gps_driver_base.cpp
  src/gps_stub_impl.cpp
)
ament_target_dependencies(driver_gps_stub rclcpp robot_msgs std_msgs)

# ---- HARDWARE 实现（ZL-GPS-012 RS485 Modbus-RTU）----
add_executable(driver_gps_hw
  src/gps_driver_base.cpp
  src/gps_hw_impl.cpp
)
target_link_libraries(driver_gps_hw gps_core)
ament_target_dependencies(driver_gps_hw rclcpp robot_msgs std_msgs)

install(TARGETS driver_gps_stub driver_gps_hw
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

ament_export_include_directories(include)

# ---- 单元测试：CRC/帧编解码 + 寄存器块解码（x86 可跑，无硬件/ROS 依赖）----
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_gps_codec
    test/test_gps_codec.cpp
  )
  target_link_libraries(test_gps_codec gps_core)
endif()

ament_package()
