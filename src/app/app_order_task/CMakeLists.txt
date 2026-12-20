cmake_minimum_required(VERSION 3.8)
project(app_order_task)
# 分层归属：L3-App
# 约束（docs/00-接口裁决.md D6）：src/core 纯 C++（不 include rclcpp）；src/node 只做 ROS 壳

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(robot_msgs REQUIRED)

# SQLite 持久化（架构 §9.1：订单账本崩溃恢复 + cmd/query 对账）
# 构建镜像需 libsqlite3-dev；Runtime 镜像自带 libsqlite3-0。
find_package(PkgConfig REQUIRED)
pkg_check_modules(SQLITE3 REQUIRED sqlite3)

include_directories(include)

# 订单/任务编排节点：core 纯逻辑（账本+执行器+SQLite 持久化）+ node ROS 壳
add_executable(app_order_task_node
  src/core/order_book.cpp
  src/core/action_executor.cpp
  src/core/sqlite_store.cpp
  src/node/order_task_node.cpp
)
ament_target_dependencies(app_order_task_node rclcpp robot_msgs)
target_include_directories(app_order_task_node PRIVATE ${SQLITE3_INCLUDE_DIRS})
target_link_libraries(app_order_task_node ${SQLITE3_LIBRARIES})
target_compile_options(app_order_task_node PRIVATE ${SQLITE3_CFLAGS_OTHER})

install(TARGETS app_order_task_node
  DESTINATION lib/${PROJECT_NAME}
)

# 导出 core 头文件，供单测复用
install(DIRECTORY include/
  DESTINATION include
)

# core 层契约单测（L1 回归：账本裁决 + 数量恒等 + 执行器状态推进）
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_order_book
    test/test_order_book.cpp
    src/core/order_book.cpp
  )
  ament_target_dependencies(test_order_book robot_msgs)

  # RFID FINAL 事后裁决矩阵（全拿/少拿/外单/多拿/矛盾/幂等/降级/终决保护）
  ament_add_gtest(test_order_book_rfid
    test/test_order_book_rfid.cpp
    src/core/order_book.cpp
  )
  ament_target_dependencies(test_order_book_rfid robot_msgs)

  ament_add_gtest(test_action_executor
    test/test_action_executor.cpp
    src/core/action_executor.cpp
  )
  ament_target_dependencies(test_action_executor robot_msgs)

  # SQLite 持久化单测：JSON 序列化往返 + 崩溃恢复 round-trip（需 libsqlite3）
  ament_add_gtest(test_sqlite_store
    test/test_sqlite_store.cpp
    src/core/sqlite_store.cpp
    src/core/order_book.cpp
  )
  ament_target_dependencies(test_sqlite_store robot_msgs)
  target_include_directories(test_sqlite_store PRIVATE ${SQLITE3_INCLUDE_DIRS})
  target_link_libraries(test_sqlite_store ${SQLITE3_LIBRARIES})
endif()

ament_package()
