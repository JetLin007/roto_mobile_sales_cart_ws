cmake_minimum_required(VERSION 3.8)
project(service_cloud_comm)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(robot_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(PahoMqttCpp REQUIRED)

include_directories(include)

# ---------------------------------------------------------------------------
# 协议编解码静态库：纯 C++（无 rclcpp），供云端桥/内网桥/单测共用，
# 避免 task/event 等消息在两端各写一份导致字段口径漂移。
# ---------------------------------------------------------------------------
add_library(roto_codec STATIC
  src/core/ota_codec.cpp
  src/core/cloud_codec.cpp
)
target_include_directories(roto_codec PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(roto_codec robot_msgs nlohmann_json)

install(TARGETS roto_codec
  EXPORT export_roto_codec
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)

ament_export_targets(export_roto_codec HAS_LIBRARY_TARGET)
ament_export_include_directories(include)
ament_export_dependencies(robot_msgs nlohmann_json)

# ---------------------------------------------------------------------------
# 可执行文件
# ---------------------------------------------------------------------------
add_executable(comm_mqtt_cloud
  mqtt_cloud_bridge.cpp
)
ament_target_dependencies(comm_mqtt_cloud rclcpp robot_msgs std_msgs nlohmann_json)
target_link_libraries(comm_mqtt_cloud roto_codec PahoMqttCpp::paho-mqttpp3)

# 注：原 comm_remote_handle（订阅 MQTT remote/joystick 旧格式 x/z）已废弃。
# 远控运动统一走协议 2.2.4 cmd/motion → /motion/command → state_mgr 仲裁 → /cmd_vel。

install(TARGETS comm_mqtt_cloud
  DESTINATION lib/${PROJECT_NAME}
)

# ---------------------------------------------------------------------------
# 契约转换单测（L2 前置：钉住 JSON <-> robot_msgs 的字段口径）
# ---------------------------------------------------------------------------
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_ota_codec test/test_ota_codec.cpp)
  target_link_libraries(test_ota_codec roto_codec)
  ament_target_dependencies(test_ota_codec robot_msgs nlohmann_json)

  ament_add_gtest(test_cloud_codec test/test_cloud_codec.cpp)
  target_link_libraries(test_cloud_codec roto_codec)
  ament_target_dependencies(test_cloud_codec robot_msgs nlohmann_json)
endif()

ament_package()
