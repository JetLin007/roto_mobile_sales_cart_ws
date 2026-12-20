#ifndef APP_ORDER_TASK_CORE_SQLITE_STORE_HPP_
#define APP_ORDER_TASK_CORE_SQLITE_STORE_HPP_

#include <memory>
#include <mutex>
#include <string>
#include <unordered_set>
#include <vector>

// 仅引用 robot_msgs 生成头（不含 ROS 运行时，符合接口裁决 D6）
#include "robot_msgs/msg/task_action.hpp"

// 前向声明：TaskRecord 定义在 order_book.hpp，避免头文件循环 include
namespace app_order_task {
namespace core {
struct TaskRecord;
}  // namespace core
}  // namespace app_order_task

struct sqlite3;  // 不在头里 include <sqlite3.h>

namespace app_order_task {
namespace core {

// =============================================================================
// ISqliteStore：订单账本的 SQLite 持久化接口（架构 §9.1）
// -----------------------------------------------------------------------------
// 纯 C++，不含 ROS 运行时。供 OrderBook 构造注入（nullptr = 纯内存模式，
// 现有单测完全不受影响——外部接口零变更）。
//
// 持久化目标：崩溃重启后恢复账本快照 + 墓碑集合，让云端 cmd/query 能查到
// 完整对账（架构 §6.7 "主控查本地持久化账本，返回 task/event 全量"）。
//
// Schema（任务表 + 墓碑表 + 动作授权标签表；actions 数组序列化为手写 JSON）：
//   CREATE TABLE IF NOT EXISTS tasks (
//     task_id TEXT PRIMARY KEY,
//     tombstoned INTEGER NOT NULL DEFAULT 0,
//     event_version INTEGER NOT NULL,
//     expire_at_ms INTEGER NOT NULL,
//     actions_json TEXT NOT NULL,
//     updated_at INTEGER NOT NULL
//   );
//   CREATE TABLE IF NOT EXISTS tombstones (
//     task_id TEXT PRIMARY KEY
//   );
//   CREATE TABLE IF NOT EXISTS action_authorized_tags (
//     task_id TEXT NOT NULL,
//     action_id TEXT NOT NULL,
//     tag TEXT NOT NULL,
//     PRIMARY KEY (task_id, action_id, tag)
//   );
// 授权标签独立成表（而非塞 actions_json）：它来自下单 OrderCommand.params，
// TaskAction.msg 不含该字段；随 upsert_task 在同一事务内全量替换，崩溃恢复后
// RFID FINAL 仍可做标签级裁决，不必退化为 verdict 粗裁。
//
// 并发：内部 mutex + sqlite3 单连接 WAL 模式；所有写走事务
// （BEGIN IMMEDIATE … COMMIT），保证原子性（经验 1231414）。
// =============================================================================
class ISqliteStore {
 public:
  virtual ~ISqliteStore() = default;

  virtual bool open(const std::string & path) = 0;
  virtual void close() = 0;
  virtual bool is_open() const = 0;

  // ---- 写操作 ----
  virtual bool upsert_task(const TaskRecord & r) = 0;
  virtual bool delete_task(const std::string & task_id) = 0;
  virtual bool add_tombstone(const std::string & task_id) = 0;

  // ---- 启动恢复 ----
  virtual bool load_all_tasks(std::vector<TaskRecord> & out_tasks,
                              std::unordered_set<std::string> & out_tombstones) = 0;

  // ---- 只读辅助 ----
  virtual bool has_tombstone(const std::string & task_id) = 0;
  virtual bool find_task(const std::string & task_id, TaskRecord & out) = 0;
};

// 具体实现（基于 libsqlite3）
class SqliteStore : public ISqliteStore {
 public:
  SqliteStore();
  ~SqliteStore() override;

  bool open(const std::string & path) override;
  void close() override;
  bool is_open() const override { return db_ != nullptr; }

  bool upsert_task(const TaskRecord & r) override;
  bool delete_task(const std::string & task_id) override;
  bool add_tombstone(const std::string & task_id) override;

  bool load_all_tasks(std::vector<TaskRecord> & out_tasks,
                      std::unordered_set<std::string> & out_tombstones) override;

  bool has_tombstone(const std::string & task_id) override;
  bool find_task(const std::string & task_id, TaskRecord & out) override;

 private:
  bool init_schema_locked();  // 建表 + WAL + busy_timeout（调用方已持锁）

  // TaskAction 数组 ↔ JSON（手写，避免三方 JSON 库依赖；字段严格对齐
  // robot_msgs/msg/TaskAction.msg，保证反序列化后字段不丢）
  static std::string serialize_actions(const std::vector<robot_msgs::msg::TaskAction> & actions);
  static std::vector<robot_msgs::msg::TaskAction> deserialize_actions(const std::string & json);
  static std::string json_escape(const std::string & s);  // JSON 字符串值转义（序列化内部用）
  static std::string sql_escape(const std::string & s);   // SQL 字面量转义：单引号翻倍

  sqlite3 * db_{nullptr};
  mutable std::mutex mtx_;
};

}  // namespace core
}  // namespace app_order_task

#endif  // APP_ORDER_TASK_CORE_SQLITE_STORE_HPP_
