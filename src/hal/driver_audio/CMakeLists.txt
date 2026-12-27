cmake_minimum_required(VERSION 3.8)
project(driver_audio)
# 分层归属：L2-HAL 交互
# 约束（docs/00-接口裁决.md D6）：src/core 纯 C++（不 include rclcpp）；src/node 只做 ROS 壳

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(robot_msgs REQUIRED)

# SQLite 持久化（场景内容 + 全局默认发音人/音量/串口配置）
# 构建镜像需 libsqlite3-dev；Runtime 镜像自带 libsqlite3-0。
find_package(PkgConfig REQUIRED)
pkg_check_modules(SQLITE3 REQUIRED sqlite3)

include_directories(include)

# 导出 core 头文件（纯逻辑层，供 node 层与单测复用）
install(DIRECTORY include/
  DESTINATION include
)

# 语音播报节点：core 纯逻辑（SQLite 存储 + RS485 TTS）+ node ROS 壳
add_executable(driver_audio_node
  src/core/voice_store.cpp
  src/core/tts_rs485.cpp
  src/node/driver_audio_node.cpp
)
ament_target_dependencies(driver_audio_node rclcpp robot_msgs)
target_include_directories(driver_audio_node PRIVATE ${SQLITE3_INCLUDE_DIRS})
target_link_libraries(driver_audio_node ${SQLITE3_LIBRARIES})
target_compile_options(driver_audio_node PRIVATE ${SQLITE3_CFLAGS_OTHER})

install(TARGETS driver_audio_node
  DESTINATION lib/${PROJECT_NAME}
)

# ---- 单测 ----
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  # Step A：BY-E001 帧拼装契约（iconv UTF-8→GB2312 + [mN]/[vN] 标记），字节金标准
  ament_add_gtest(test_tts_rs485
    test/test_tts_rs485.cpp
    src/core/tts_rs485.cpp
  )
  target_include_directories(test_tts_rs485 PRIVATE include)

  # VoiceStore：UPDATE 部分字段合并 + find_item 持久化契约
  ament_add_gtest(test_voice_store
    test/test_voice_store.cpp
    src/core/voice_store.cpp
  )
  target_include_directories(test_voice_store PRIVATE include)
  target_include_directories(test_voice_store PRIVATE ${SQLITE3_INCLUDE_DIRS})
  target_link_libraries(test_voice_store ${SQLITE3_LIBRARIES})
endif()

ament_package()
