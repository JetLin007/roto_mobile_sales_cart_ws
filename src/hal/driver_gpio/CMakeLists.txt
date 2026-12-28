cmake_minimum_required(VERSION 3.8)
project(driver_gpio)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(robot_msgs REQUIRED)

# ---- core 静态库：Modbus RTU 编解码/主站 + 门锁软件脉冲逻辑（无 ROS 依赖）----
add_library(gpio_core STATIC
  src/core/modbus_rtu.cpp
  src/core/modbus_master.cpp
  src/core/gpio_lock_controller.cpp
)
target_include_directories(gpio_core PUBLIC
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
)

include_directories(include)

# ---- STUB 实现（仿真，无需硬件）----
add_executable(driver_gpio_stub
  src/gpio_driver_base.cpp
  src/gpio_stub_impl.cpp
)
target_link_libraries(driver_gpio_stub gpio_core)
ament_target_dependencies(driver_gpio_stub rclcpp robot_msgs)

# ---- HARDWARE 实现（汇控 HK-8DO-8DI RS485 Modbus RTU）----
add_executable(driver_gpio_hw
  src/gpio_driver_base.cpp
  src/gpio_hw_impl.cpp
)
target_link_libraries(driver_gpio_hw gpio_core)
ament_target_dependencies(driver_gpio_hw rclcpp robot_msgs)

install(TARGETS driver_gpio_stub driver_gpio_hw
  DESTINATION lib/${PROJECT_NAME}
)

# ---- 单元测试：帧编解码/CRC + 门锁映射与软件脉冲（x86 可跑，无硬件/ROS）----
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_gpio_core
    test/test_gpio_core.cpp
  )
  target_link_libraries(test_gpio_core gpio_core)
endif()

ament_package()
