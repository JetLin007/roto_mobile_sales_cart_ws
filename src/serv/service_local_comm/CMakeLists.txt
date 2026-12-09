cmake_minimum_required(VERSION 3.8)
project(service_local_comm)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(robot_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(service_cloud_comm REQUIRED)  # 复用 roto_codec（task/event 等编码）
find_package(PahoMqttCpp REQUIRED)

add_executable(comm_mqtt_private
  mqtt_private_bridge.cpp
)
ament_target_dependencies(comm_mqtt_private
  rclcpp robot_msgs std_msgs nlohmann_json service_cloud_comm)
target_link_libraries(comm_mqtt_private PahoMqttCpp::paho-mqttpp3)

install(TARGETS comm_mqtt_private
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()