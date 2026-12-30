cmake_minimum_required(VERSION 3.8)
project(driver_ultrasonic)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(robot_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)

include_directories(include)

# 自包含 Modbus-RTU 主站（hw / stub 共用）
add_library(ultrasonic_modbus STATIC
  src/ultrasonic_modbus.cpp
)
target_include_directories(ultrasonic_modbus PUBLIC include)
ament_target_dependencies(ultrasonic_modbus rclcpp)

add_executable(driver_ultrasonic_hw
  src/ultrasonic_driver_base.cpp
  src/ultrasonic_hw_impl.cpp
)
target_link_libraries(driver_ultrasonic_hw ultrasonic_modbus)
ament_target_dependencies(driver_ultrasonic_hw rclcpp robot_msgs std_msgs sensor_msgs)

install(TARGETS driver_ultrasonic_hw
  DESTINATION lib/${PROJECT_NAME}
)

# ---- 单测（纯逻辑，不连 ROS/串口/硬件）----
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  # Modbus-RTU 帧拼装 / CRC16 / 应答解析契约（金标准来自实机探测 E08 模组）
  ament_add_gtest(test_modbus_crc
    test/test_modbus_crc.cpp
    src/ultrasonic_modbus.cpp
  )
  target_include_directories(test_modbus_crc PRIVATE include)
  ament_target_dependencies(test_modbus_crc rclcpp)
endif()

ament_package()
