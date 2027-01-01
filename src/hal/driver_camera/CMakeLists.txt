cmake_minimum_required(VERSION 3.8)
project(driver_camera)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(OpenCV REQUIRED)

include_directories(include)

add_executable(driver_camera_stub
  src/camera_driver_base.cpp
  src/camera_stub_impl.cpp
)
ament_target_dependencies(driver_camera_stub rclcpp sensor_msgs std_msgs)

# 鱼眼 UVC 采集节点（真实硬件）：OpenCV V4L2 抓帧，发布 raw + jpeg compressed
add_executable(driver_camera_hw
  src/camera_hw_impl.cpp
)
ament_target_dependencies(driver_camera_hw rclcpp sensor_msgs std_msgs)
target_link_libraries(driver_camera_hw ${OpenCV_LIBS})

install(TARGETS driver_camera_stub driver_camera_hw
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
