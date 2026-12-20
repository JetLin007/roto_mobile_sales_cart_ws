cmake_minimum_required(VERSION 3.8)
project(driver_rfid)
# 分层归属：L2-HAL 交互（接口裁决 D6）
#   src/core 纯 C++：EPCList 解析/集合 diff/核验 + 厂家 so 的 RAII 封装（不 include rclcpp）
#   src/node 只做 ROS 壳：会话状态机、worker 线程、/cloud/rfid 发布

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(robot_msgs REQUIRED)

# 厂家预编译 ARM64 SDK（头文件使用包内 third_party/include 的兼容副本）
set(UHF_VENDOR_INCLUDE "${CMAKE_CURRENT_SOURCE_DIR}/third_party/include")
set(UHF_VENDOR_LIB "${CMAKE_CURRENT_SOURCE_DIR}/third_party/lib/libUHFReader.so")

# ---- core 静态库：纯逻辑 + SDK RAII 封装 ----
add_library(rfid_core STATIC
  src/core/rfid_codec.cpp
  src/core/uhf_sdk_reader.cpp
)
target_include_directories(rfid_core PUBLIC
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  "$<BUILD_INTERFACE:${UHF_VENDOR_INCLUDE}>"
)
target_link_libraries(rfid_core PUBLIC "${UHF_VENDOR_LIB}")
# 构建期让链接器/运行器找到 third_party/lib 下的厂家 so
set_target_properties(rfid_core PROPERTIES
  BUILD_RPATH "${CMAKE_CURRENT_SOURCE_DIR}/third_party/lib"
)

# ---- ROS 节点 ----
add_executable(driver_rfid_node
  src/node/driver_rfid_node.cpp
)
target_link_libraries(driver_rfid_node rfid_core)
ament_target_dependencies(driver_rfid_node rclcpp robot_msgs)
# 安装后厂家 so 与节点同处 lib/driver_rfid/，$ORIGIN 保证运行时可解析
set_target_properties(driver_rfid_node PROPERTIES
  INSTALL_RPATH "$ORIGIN"
  BUILD_RPATH "${CMAKE_CURRENT_SOURCE_DIR}/third_party/lib"
)

install(TARGETS driver_rfid_node
  DESTINATION lib/${PROJECT_NAME}
)

# 关键：厂家预编译 so 必须随安装进入 install/driver_rfid/lib/driver_rfid/，
# 否则 Docker runtime 阶段只 COPY install 目录时镜像内缺少该共享库。
install(FILES "${UHF_VENDOR_LIB}"
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

ament_export_include_directories(include)

# ---- 单元测试：只测纯逻辑（不链接厂家 so，可在 x86 构建机运行）----
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_rfid_codec
    test/test_rfid_codec.cpp
    src/core/rfid_codec.cpp
  )
  target_include_directories(test_rfid_codec PRIVATE include)
endif()

ament_package()
