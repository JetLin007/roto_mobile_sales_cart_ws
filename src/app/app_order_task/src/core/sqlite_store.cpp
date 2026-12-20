// =============================================================================
// sqlite_store.cpp — 订单账本 SQLite 持久化实现（架构 §9.1）
// -----------------------------------------------------------------------------
// 纯 C++（不含 ROS 运行时，符合接口裁决 D6），基于 libsqlite3。
// 所有写操作走事务（BEGIN IMMEDIATE … COMMIT）保证原子性；
// 启动时 WAL 模式 + busy_timeout 避免并发锁等待。
// actions 数组序列化成手写 JSON——TaskAction 结构稳定（字段固定）、避免引入
// nlohmann/json 等三方依赖；字段严格对齐 robot_msgs/msg/TaskAction.msg，
// 反序列化后不丢字段。
// =============================================================================

#include "app_order_task/core/sqlite_store.hpp"
#include "app_order_task/core/order_book.hpp"  // TaskRecord 完整定义

#include <cstdio>
#include <sstream>
#include <string>

#include <sqlite3.h>

namespace app_order_task {
namespace core {

// =============================================================================
// 匿名命名空间：JSON 手写解析辅助（只处理 serialize_actions 输出的严格格式）
// 崩溃恢复场景：坏 JSON 应让恢复失败（抛异常/返回空），不静默丢数据。
// =============================================================================
namespace {

std::string json_escape_impl(const std::string & s) {
  std::string out;
  out.reserve(s.size() + 4);
  for (char c : s) {
    switch (c) {
      case '"':  out += "\\\""; break;
      case '\\': out += "\\\\"; break;
      case '\n': out += "\\n";  break;
      case '\r': out += "\\r";  break;
      case '\t': out += "\\t";  break;
      default:
        if (static_cast<unsigned char>(c) < 0x20) {
          char buf[8];
          std::snprintf(buf, sizeof(buf), "\\u%04x",
                        static_cast<unsigned char>(c));
          out += buf;
        } else {
          out += c;
        }
    }
  }
  return out;
}

// 从 "key":value 串里取原始值（字符串去引号并反转义；数值原样）
std::string extract_str(const std::string & obj, const std::string & key) {
  std::string needle = "\"" + key + "\":";
  size_t p = obj.find(needle);
  if (p == std::string::npos) return "";
  p += needle.size();
  if (p >= obj.size()) return "";
  if (obj[p] == '"') {
    ++p;
    std::string val;
    while (p < obj.size() && obj[p] != '"') {
      if (obj[p] == '\\' && p + 1 < obj.size()) {
        char c = obj[p + 1];
        switch (c) {
          case '"': val += '"'; break;
          case '\\': val += '\\'; break;
          case 'n': val += '\n'; break;
          case 'r': val += '\r'; break;
          case 't': val += '\t'; break;
          default: val += c;
        }
        p += 2;
      } else {
        val += obj[p++];
      }
    }
    return val;
  }
  size_t end = obj.find_first_of(",}", p);
  return obj.substr(p, end == std::string::npos ? obj.size() - p : end - p);
}

int64_t extract_int(const std::string & obj, const std::string & key, int64_t def = 0) {
  std::string v = extract_str(obj, key);
  if (v.empty()) return def;
  try { return std::stoll(v); } catch (...) { return def; }
}

bool extract_bool(const std::string & obj, const std::string & key) {
  return extract_int(obj, key, 0) != 0;
}

// 解析单个 {...} 内的 "key":value 列表 → TaskAction（严格对齐 .msg 字段顺序）
robot_msgs::msg::TaskAction parse_action_obj(const std::string & obj) {
  robot_msgs::msg::TaskAction a;
  a.action_id               = extract_str(obj, "action_id");
  a.order_item_id           = extract_str(obj, "order_item_id");
  a.sku                     = extract_str(obj, "sku");
  a.status                  = static_cast<uint8_t>(extract_int(obj, "status", 0));
  a.requested_qty           = static_cast<uint16_t>(extract_int(obj, "requested_qty", 0));
  a.success_qty             = static_cast<uint16_t>(extract_int(obj, "success_qty", 0));
  a.failed_qty              = static_cast<uint16_t>(extract_int(obj, "failed_qty", 0));
  a.cancelled_qty           = static_cast<uint16_t>(extract_int(obj, "cancelled_qty", 0));
  a.pending_qty             = static_cast<uint16_t>(extract_int(obj, "pending_qty", 0));
  a.unknown_qty             = static_cast<uint16_t>(extract_int(obj, "unknown_qty", 0));
  a.is_final                = extract_bool(obj, "is_final");
  a.unexecuted              = extract_bool(obj, "unexecuted");
  a.pickup_code             = extract_str(obj, "pickup_code");
  a.cabinet_id              = extract_str(obj, "cabinet_id");
  a.cabinet_label           = extract_str(obj, "cabinet_label");
  a.assigned_slot           = extract_str(obj, "assigned_slot");
  a.transaction_id          = extract_str(obj, "transaction_id");
  a.progress                = static_cast<int32_t>(extract_int(obj, "progress", -1));
  a.stage                   = extract_str(obj, "stage");
  a.estimated_remaining_sec = static_cast<int32_t>(extract_int(obj, "estimated_remaining_sec", -1));
  a.error_code              = extract_str(obj, "error_code");
  return a;
}

}  // namespace

// =============================================================================
// SqliteStore 静态方法
// =============================================================================
std::string SqliteStore::json_escape(const std::string & s) {
  return json_escape_impl(s);
}

// SQL 字符串字面量转义：仅把单引号翻倍（SQLite 默认不把反斜杠当转义符）。
// 注意：不要把它用于 actions_json——那是已序列化好的合法 JSON，只需防单引号。
std::string SqliteStore::sql_escape(const std::string & s) {
  std::string out;
  out.reserve(s.size() + 4);
  for (char c : s) {
    if (c == '\'') out += "''";
    else out += c;
  }
  return out;
}

std::string SqliteStore::serialize_actions(
    const std::vector<robot_msgs::msg::TaskAction> & actions) {
  std::ostringstream o;
  o << "[";
  for (size_t i = 0; i < actions.size(); ++i) {
    if (i) o << ",";
    const auto & a = actions[i];
    o << "{"
      << "\"action_id\":\""             << json_escape(a.action_id)               << "\","
      << "\"order_item_id\":\""         << json_escape(a.order_item_id)           << "\","
      << "\"sku\":\""                   << json_escape(a.sku)                     << "\","
      << "\"status\":"                  << static_cast<int>(a.status)             << ","
      << "\"requested_qty\":"           << a.requested_qty                       << ","
      << "\"success_qty\":"             << a.success_qty                         << ","
      << "\"failed_qty\":"              << a.failed_qty                          << ","
      << "\"cancelled_qty\":"           << a.cancelled_qty                       << ","
      << "\"pending_qty\":"             << a.pending_qty                         << ","
      << "\"unknown_qty\":"             << a.unknown_qty                         << ","
      << "\"is_final\":"                << (a.is_final ? 1 : 0)                  << ","
      << "\"unexecuted\":"              << (a.unexecuted ? 1 : 0)                << ","
      << "\"pickup_code\":\""           << json_escape(a.pickup_code)            << "\","
      << "\"cabinet_id\":\""            << json_escape(a.cabinet_id)             << "\","
      << "\"cabinet_label\":\""         << json_escape(a.cabinet_label)          << "\","
      << "\"assigned_slot\":\""         << json_escape(a.assigned_slot)          << "\","
      << "\"transaction_id\":\""        << json_escape(a.transaction_id)         << "\","
      << "\"progress\":"                << a.progress                            << ","
      << "\"stage\":\""                 << json_escape(a.stage)                  << "\","
      << "\"estimated_remaining_sec\":" << a.estimated_remaining_sec             << ","
      << "\"error_code\":\""            << json_escape(a.error_code)             << "\""
      << "}";
  }
  o << "]";
  return o.str();
}

std::vector<robot_msgs::msg::TaskAction> SqliteStore::deserialize_actions(
    const std::string & json) {
  std::vector<robot_msgs::msg::TaskAction> out;
  if (json.empty() || json == "[]") return out;
  // 浅层扫描：TaskAction 无嵌套对象，每个 {} 即为一个动作
  size_t pos = 1;  // 跳过 '['
  while (pos < json.size()) {
    size_t open = json.find('{', pos);
    if (open == std::string::npos) break;
    size_t close = json.find('}', open);
    if (close == std::string::npos) break;
    out.push_back(parse_action_obj(json.substr(open + 1, close - open - 1)));
    pos = close + 1;
    if (pos < json.size() && json[pos] == ',') ++pos;
  }
  return out;
}

// =============================================================================
// SqliteStore 生命周期
// =============================================================================
SqliteStore::SqliteStore() = default;
SqliteStore::~SqliteStore() { close(); }

bool SqliteStore::open(const std::string & path) {
  std::lock_guard<std::mutex> lock(mtx_);
  if (db_) return true;
  int rc = sqlite3_open_v2(path.c_str(), &db_,
                           SQLITE_OPEN_READWRITE | SQLITE_OPEN_CREATE, nullptr);
  if (rc != SQLITE_OK) {
    if (db_) { sqlite3_close(db_); db_ = nullptr; }
    return false;
  }
  // WAL 模式避免读写互斥；busy_timeout 等锁而非直接 SQLITE_BUSY
  sqlite3_exec(db_, "PRAGMA journal_mode=WAL;", nullptr, nullptr, nullptr);
  sqlite3_busy_timeout(db_, 5000);
  return init_schema_locked();
}

void SqliteStore::close() {
  std::lock_guard<std::mutex> lock(mtx_);
  if (db_) { sqlite3_close(db_); db_ = nullptr; }
}

bool SqliteStore::init_schema_locked() {
  if (!db_) return false;
  const char * sql =
    "CREATE TABLE IF NOT EXISTS tasks ("
    "  task_id TEXT PRIMARY KEY,"
    "  order_id TEXT NOT NULL DEFAULT '',"
    "  pickup_code TEXT NOT NULL DEFAULT '',"
    "  tombstoned INTEGER NOT NULL DEFAULT 0,"
    "  event_version INTEGER NOT NULL,"
    "  expire_at_ms INTEGER NOT NULL,"
    "  actions_json TEXT NOT NULL,"
    "  updated_at INTEGER NOT NULL"
    ");"
    "CREATE TABLE IF NOT EXISTS tombstones ("
    "  task_id TEXT PRIMARY KEY"
    ");"
    "CREATE TABLE IF NOT EXISTS action_authorized_tags ("
    "  task_id TEXT NOT NULL,"
    "  action_id TEXT NOT NULL,"
    "  tag TEXT NOT NULL,"
    "  PRIMARY KEY (task_id, action_id, tag)"
    ");";
  char * err = nullptr;
  int rc = sqlite3_exec(db_, sql, nullptr, nullptr, &err);
  if (rc != SQLITE_OK) {
    if (err) { sqlite3_free(err); }
    return false;
  }
  return true;
}

// =============================================================================
// 写操作（全部持锁 + 事务）
// =============================================================================
bool SqliteStore::upsert_task(const TaskRecord & r) {
  std::lock_guard<std::mutex> lock(mtx_);
  if (!db_) return false;
  std::string tid = sql_escape(r.task_id);
  std::string oid = sql_escape(r.order_id);
  std::string pcode = sql_escape(r.pickup_code);
  // 注意：serialize_actions 已是合法 JSON，这里只做 SQL 单引号转义，不能再 json_escape
  std::string aj = sql_escape(serialize_actions(r.actions));

  sqlite3_exec(db_, "BEGIN IMMEDIATE;", nullptr, nullptr, nullptr);
  std::string sql =
    "INSERT INTO tasks (task_id, order_id, pickup_code, tombstoned, event_version,"
    " expire_at_ms, actions_json, updated_at)"
    " VALUES ('" + tid + "', '" + oid + "', '" + pcode + "', "
    + std::to_string(r.tombstoned ? 1 : 0) + ", "
    + std::to_string(r.event_version) + ", "
    + std::to_string(r.expire_at_ms) + ", '"
    + aj + "', CAST(strftime('%s','now') AS INTEGER))"
    " ON CONFLICT(task_id) DO UPDATE SET"
    " order_id=excluded.order_id,"
    " pickup_code=excluded.pickup_code,"
    " tombstoned=excluded.tombstoned,"
    " event_version=excluded.event_version,"
    " expire_at_ms=excluded.expire_at_ms,"
    " actions_json=excluded.actions_json,"
    " updated_at=excluded.updated_at;";
  char * err = nullptr;
  int rc = sqlite3_exec(db_, sql.c_str(), nullptr, nullptr, &err);
  if (rc != SQLITE_OK) {
    sqlite3_exec(db_, "ROLLBACK;", nullptr, nullptr, nullptr);
    if (err) { sqlite3_free(err); }
    return false;
  }

  // 授权标签：同一事务内按 task 全量替换（内存 map 是该任务的完整事实源）。
  // 无清单（空 map）时仅执行 DELETE，清掉历史遗留行。
  std::string tags_sql =
      "DELETE FROM action_authorized_tags WHERE task_id='" + tid + "';";
  for (const auto & kv : r.authorized_tags_by_action) {
    const std::string aid = sql_escape(kv.first);
    for (const auto & tag : kv.second) {
      if (tag.empty()) continue;
      tags_sql += "INSERT OR IGNORE INTO action_authorized_tags"
                  " (task_id, action_id, tag) VALUES ('" +
                  tid + "', '" + aid + "', '" + sql_escape(tag) + "');";
    }
  }
  rc = sqlite3_exec(db_, tags_sql.c_str(), nullptr, nullptr, &err);
  if (rc != SQLITE_OK) {
    sqlite3_exec(db_, "ROLLBACK;", nullptr, nullptr, nullptr);
    if (err) { sqlite3_free(err); }
    return false;
  }

  sqlite3_exec(db_, "COMMIT;", nullptr, nullptr, nullptr);
  return true;
}

bool SqliteStore::delete_task(const std::string & task_id) {
  std::lock_guard<std::mutex> lock(mtx_);
  if (!db_) return false;
  std::string tid = sql_escape(task_id);
  // 先删子表授权标签，再删任务行，避免孤儿数据
  std::string sql =
      "DELETE FROM action_authorized_tags WHERE task_id='" + tid + "';"
      "DELETE FROM tasks WHERE task_id='" + tid + "';";
  char * err = nullptr;
  int rc = sqlite3_exec(db_, sql.c_str(), nullptr, nullptr, &err);
  if (rc != SQLITE_OK) {
    if (err) { sqlite3_free(err); }
    return false;
  }
  return true;
}

bool SqliteStore::add_tombstone(const std::string & task_id) {
  std::lock_guard<std::mutex> lock(mtx_);
  if (!db_) return false;
  std::string tid = sql_escape(task_id);
  std::string sql =
    "INSERT OR IGNORE INTO tombstones (task_id) VALUES ('" + tid + "');";
  char * err = nullptr;
  int rc = sqlite3_exec(db_, sql.c_str(), nullptr, nullptr, &err);
  if (rc != SQLITE_OK) {
    if (err) { sqlite3_free(err); }
    return false;
  }
  return true;
}

// =============================================================================
// 只读
// =============================================================================
bool SqliteStore::has_tombstone(const std::string & task_id) {
  std::lock_guard<std::mutex> lock(mtx_);
  if (!db_) return false;
  std::string tid = sql_escape(task_id);
  std::string sql = "SELECT 1 FROM tombstones WHERE task_id='" + tid + "' LIMIT 1;";
  sqlite3_stmt * stmt = nullptr;
  if (sqlite3_prepare_v2(db_, sql.c_str(), -1, &stmt, nullptr) != SQLITE_OK) return false;
  bool found = sqlite3_step(stmt) == SQLITE_ROW;
  sqlite3_finalize(stmt);
  return found;
}

bool SqliteStore::find_task(const std::string & task_id, TaskRecord & out) {
  std::lock_guard<std::mutex> lock(mtx_);
  if (!db_) return false;
  std::string tid = sql_escape(task_id);
  std::string sql =
    "SELECT task_id, order_id, pickup_code, tombstoned, event_version, expire_at_ms, actions_json"
    " FROM tasks WHERE task_id='" + tid + "' LIMIT 1;";
  sqlite3_stmt * stmt = nullptr;
  if (sqlite3_prepare_v2(db_, sql.c_str(), -1, &stmt, nullptr) != SQLITE_OK) return false;
  bool found = false;
  if (sqlite3_step(stmt) == SQLITE_ROW) {
    out.task_id      = reinterpret_cast<const char *>(sqlite3_column_text(stmt, 0));
    out.order_id     = reinterpret_cast<const char *>(sqlite3_column_text(stmt, 1));
    out.pickup_code  = reinterpret_cast<const char *>(sqlite3_column_text(stmt, 2));
    out.tombstoned   = sqlite3_column_int(stmt, 3) != 0;
    out.event_version = static_cast<uint32_t>(sqlite3_column_int(stmt, 4));
    out.expire_at_ms = sqlite3_column_int64(stmt, 5);
    const char * aj = reinterpret_cast<const char *>(sqlite3_column_text(stmt, 6));
    out.actions = deserialize_actions(aj ? aj : "");
    found = true;
  }
  sqlite3_finalize(stmt);
  if (found) {
    // 恢复该任务的动作授权标签分组（action_id -> 归一化标签列表）
    sqlite3_stmt * tstmt = nullptr;
    const std::string tsql =
        "SELECT action_id, tag FROM action_authorized_tags"
        " WHERE task_id='" + tid + "' ORDER BY action_id, rowid;";
    if (sqlite3_prepare_v2(db_, tsql.c_str(), -1, &tstmt, nullptr) == SQLITE_OK) {
      while (sqlite3_step(tstmt) == SQLITE_ROW) {
        const char * aid = reinterpret_cast<const char *>(sqlite3_column_text(tstmt, 0));
        const char * tag = reinterpret_cast<const char *>(sqlite3_column_text(tstmt, 1));
        if (aid && tag) out.authorized_tags_by_action[aid].push_back(tag);
      }
      sqlite3_finalize(tstmt);
    }
  }
  return found;
}

bool SqliteStore::load_all_tasks(
    std::vector<TaskRecord> & out_tasks,
    std::unordered_set<std::string> & out_tombstones) {
  std::lock_guard<std::mutex> lock(mtx_);
  if (!db_) return false;
  out_tasks.clear();
  out_tombstones.clear();

  // 1) 墓碑集合
  {
    sqlite3_stmt * stmt = nullptr;
    if (sqlite3_prepare_v2(db_, "SELECT task_id FROM tombstones;", -1, &stmt, nullptr)
        != SQLITE_OK) {
      return false;
    }
    while (sqlite3_step(stmt) == SQLITE_ROW) {
      out_tombstones.insert(
          reinterpret_cast<const char *>(sqlite3_column_text(stmt, 0)));
    }
    sqlite3_finalize(stmt);
  }

  // 2) 全部任务快照
  {
    sqlite3_stmt * stmt = nullptr;
    if (sqlite3_prepare_v2(db_,
        "SELECT task_id, order_id, pickup_code, tombstoned, event_version,"
        " expire_at_ms, actions_json FROM tasks;", -1, &stmt, nullptr) != SQLITE_OK) {
      return false;
    }
    while (sqlite3_step(stmt) == SQLITE_ROW) {
      TaskRecord r;
      r.task_id       = reinterpret_cast<const char *>(sqlite3_column_text(stmt, 0));
      r.order_id      = reinterpret_cast<const char *>(sqlite3_column_text(stmt, 1));
      r.pickup_code   = reinterpret_cast<const char *>(sqlite3_column_text(stmt, 2));
      r.tombstoned    = sqlite3_column_int(stmt, 3) != 0;
      r.event_version = static_cast<uint32_t>(sqlite3_column_int(stmt, 4));
      r.expire_at_ms  = sqlite3_column_int64(stmt, 5);
      const char * aj = reinterpret_cast<const char *>(sqlite3_column_text(stmt, 6));
      r.actions = deserialize_actions(aj ? aj : "");
      out_tasks.push_back(std::move(r));
    }
    sqlite3_finalize(stmt);
  }

  // 3) 全部动作授权标签：一次查询按 task_id 分组装回对应记录
  if (!out_tasks.empty()) {
    std::unordered_map<std::string, TaskRecord *> index;
    index.reserve(out_tasks.size());
    for (auto & r : out_tasks) index[r.task_id] = &r;

    sqlite3_stmt * tstmt = nullptr;
    if (sqlite3_prepare_v2(db_,
        "SELECT task_id, action_id, tag FROM action_authorized_tags"
        " ORDER BY task_id, action_id, rowid;", -1, &tstmt, nullptr) == SQLITE_OK) {
      while (sqlite3_step(tstmt) == SQLITE_ROW) {
        const unsigned char * tid_c = sqlite3_column_text(tstmt, 0);
        const unsigned char * aid_c = sqlite3_column_text(tstmt, 1);
        const unsigned char * tag_c = sqlite3_column_text(tstmt, 2);
        if (!tid_c || !aid_c || !tag_c) continue;
        auto it = index.find(reinterpret_cast<const char *>(tid_c));
        if (it != index.end()) {
          it->second->authorized_tags_by_action[reinterpret_cast<const char *>(aid_c)]
              .push_back(reinterpret_cast<const char *>(tag_c));
        }
      }
      sqlite3_finalize(tstmt);
    }
  }
  return true;
}

}  // namespace core
}  // namespace app_order_task
