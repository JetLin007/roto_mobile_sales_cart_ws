// =============================================================================
// voice_store.cpp — 语音库 SQLite 持久化（双设备版 + 旧库幂等迁移）
// -----------------------------------------------------------------------------
// 纯 C++，不含 ROS 运行时（接口裁决 D6），基于 libsqlite3。
// 所有写走事务；启动时自动迁移 v1（单设备 flat config）→ v2（devices 表 + device_index）。
// **迁移禁 DROP TABLE 在启动路径**（经验 1550795）：只在迁移末尾、数据已落新表后 DROP 旧 config。
// =============================================================================

#include "driver_audio/core/voice_store.hpp"

#include <chrono>
#include <cstdio>
#include <cstring>
#include <sstream>
#include <string>
#include <sys/stat.h>
#include <sys/types.h>

#include <sqlite3.h>

namespace driver_audio {
namespace core {

namespace {

int64_t now_ms() {
  return std::chrono::duration_cast<std::chrono::milliseconds>(
             std::chrono::system_clock::now().time_since_epoch())
      .count();
}

void mkdir_p(const std::string & dir) {
  if (dir.empty()) return;
  std::string acc;
  for (size_t i = 0; i <= dir.size(); ++i) {
    if (i == dir.size() || dir[i] == '/') {
      if (!acc.empty() && acc != "/") ::mkdir(acc.c_str(), 0755);
    }
    if (i < dir.size()) acc.push_back(dir[i]);
  }
}

std::string dir_name(const std::string & path) {
  size_t p = path.find_last_of('/');
  return (p == std::string::npos) ? "." : path.substr(0, p);
}

bool exec_sql(sqlite3 * db, const char * sql) {
  char * err = nullptr;
  int rc = sqlite3_exec(db, sql, nullptr, nullptr, &err);
  if (err) sqlite3_free(err);
  return rc == SQLITE_OK;
}

// 检查表是否存在
bool table_exists(sqlite3 * db, const char * name) {
  sqlite3_stmt * stmt = nullptr;
  const char * sql = "SELECT 1 FROM sqlite_master WHERE type='table' AND name=? LIMIT 1;";
  if (sqlite3_prepare_v2(db, sql, -1, &stmt, nullptr) != SQLITE_OK) return false;
  sqlite3_bind_text(stmt, 1, name, -1, SQLITE_TRANSIENT);
  bool exists = (sqlite3_step(stmt) == SQLITE_ROW);
  sqlite3_finalize(stmt);
  return exists;
}

// 检查表是否包含某列
bool column_exists(sqlite3 * db, const char * table, const char * col) {
  sqlite3_stmt * stmt = nullptr;
  std::string sql = std::string("PRAGMA table_info(") + table + ")";
  if (sqlite3_prepare_v2(db, sql.c_str(), -1, &stmt, nullptr) != SQLITE_OK) return false;
  bool found = false;
  while (sqlite3_step(stmt) == SQLITE_ROW) {
    const unsigned char * n = sqlite3_column_text(stmt, 1);
    if (n && std::strcmp(reinterpret_cast<const char *>(n), col) == 0) {
      found = true;
      break;
    }
  }
  sqlite3_finalize(stmt);
  return found;
}

}  // namespace

// =============================================================================
VoiceStore::VoiceStore() = default;
VoiceStore::~VoiceStore() { close(); }

bool VoiceStore::open(const std::string & path) {
  std::lock_guard<std::mutex> lock(mtx_);
  if (db_) return true;
  mkdir_p(dir_name(path));
  int rc = sqlite3_open_v2(path.c_str(), &db_,
                           SQLITE_OPEN_READWRITE | SQLITE_OPEN_CREATE, nullptr);
  if (rc != SQLITE_OK) {
    if (db_) { sqlite3_close(db_); db_ = nullptr; }
    return false;
  }
  exec_sql(db_, "PRAGMA journal_mode=WAL;");
  sqlite3_busy_timeout(db_, 5000);

  // 幂等迁移（v1 → v2）+ 首次建表
  if (!migrate_v1_to_v2_locked()) return false;
  if (!ensure_schema_locked()) return false;
  // 出厂默认语音：仅当 voice_contents 为空时植入，失败不阻塞启动
  seed_default_items_locked();
  return true;
}

void VoiceStore::close() {
  std::lock_guard<std::mutex> lock(mtx_);
  if (db_) { sqlite3_close(db_); db_ = nullptr; }
}

// =============================================================================
// 迁移：v1 flat config → v2 devices 表；voice_contents 加 device_index
// =============================================================================
bool VoiceStore::migrate_v1_to_v2_locked() {
  if (!db_) return false;

  // 1) 已存在 devices 表 → 全部完成（第二启动或全新 v2 库）
  if (table_exists(db_, "devices")) return true;

  // 2) 新库：直接建 devices 表 + 插入默认 device 0，不走迁移
  if (!table_exists(db_, "config")) {
    // 注意：device_index 类型 uint8_t 是 0-255；SQLite INTEGER 够用
    return exec_sql(db_,
        "CREATE TABLE IF NOT EXISTS devices ("
        "  device_index INTEGER PRIMARY KEY,"
        "  name TEXT,"
        "  port TEXT NOT NULL,"
        "  baudrate INTEGER NOT NULL DEFAULT 9600,"
        "  default_speaker INTEGER NOT NULL DEFAULT 3,"
        "  default_volume INTEGER NOT NULL DEFAULT 5,"
        "  timeout REAL NOT NULL DEFAULT 2.0,"
        "  inter_msg_ms INTEGER NOT NULL DEFAULT 300,"
        "  enabled INTEGER NOT NULL DEFAULT 1"
        ");");
  }

  // 3) 旧库：迁移 flat config → device_index=0 行
  exec_sql(db_, "BEGIN IMMEDIATE;");
  exec_sql(db_,
      "CREATE TABLE IF NOT EXISTS devices ("
      "  device_index INTEGER PRIMARY KEY,"
      "  name TEXT,"
      "  port TEXT NOT NULL,"
      "  baudrate INTEGER NOT NULL DEFAULT 9600,"
      "  default_speaker INTEGER NOT NULL DEFAULT 3,"
      "  default_volume INTEGER NOT NULL DEFAULT 5,"
      "  timeout REAL NOT NULL DEFAULT 2.0,"
      "  inter_msg_ms INTEGER NOT NULL DEFAULT 300,"
      "  enabled INTEGER NOT NULL DEFAULT 1"
      ");");

  auto cfg = [&](const char * key, const std::string & def) -> std::string {
    sqlite3_stmt * stmt = nullptr;
    if (sqlite3_prepare_v2(db_, "SELECT value FROM config WHERE key=? LIMIT 1",
                           -1, &stmt, nullptr) != SQLITE_OK) return def;
    sqlite3_bind_text(stmt, 1, key, -1, SQLITE_TRANSIENT);
    std::string out = def;
    if (sqlite3_step(stmt) == SQLITE_ROW) {
      const unsigned char * v = sqlite3_column_text(stmt, 0);
      if (v) out = reinterpret_cast<const char *>(v);
    }
    sqlite3_finalize(stmt);
    return out;
  };
  auto s2i = [&](const std::string & s, int def) -> int {
    try { return std::stoi(s); } catch (...) { return def; }
  };
  auto s2d = [&](const std::string & s, double def) -> double {
    try { return std::stod(s); } catch (...) { return def; }
  };

  // 迁移 flat config 到 device_index=0（保留旧默认值，避免换设备后默认行为突变）
  // 硬件确认：两个语音模块挂在 cart_485_port2（device_index=0）和 cart_485_port3（device_index=1）
  {
    sqlite3_stmt * stmt = nullptr;
    const char * sql =
        "INSERT INTO devices(device_index,name,port,baudrate,default_speaker,"
        " default_volume,timeout,inter_msg_ms,enabled)"
        " VALUES(0,NULL,?,?,?,?,?,?,1)"
        " ON CONFLICT(device_index) DO NOTHING;";
    if (sqlite3_prepare_v2(db_, sql, -1, &stmt, nullptr) == SQLITE_OK) {
      sqlite3_bind_text(stmt, 1, cfg("port", "/dev/cart_485_port2").c_str(), -1, SQLITE_TRANSIENT);
      sqlite3_bind_int(stmt, 2, s2i(cfg("baudrate", "9600"), 9600));
      sqlite3_bind_int(stmt, 3, s2i(cfg("speaker", "3"), 3));
      sqlite3_bind_int(stmt, 4, s2i(cfg("volume", "5"), 5));
      sqlite3_bind_double(stmt, 5, s2d(cfg("timeout", "2"), 2.0));
      sqlite3_bind_int(stmt, 6, s2i(cfg("inter_msg_ms", "300"), 300));
      sqlite3_step(stmt);
      sqlite3_finalize(stmt);
    }
  }

  // 第二路语音设备：固定 device_index=1 → /dev/cart_485_port3
  // 不读旧 config（旧库只有一路），ON CONFLICT DO NOTHING 保证幂等
  exec_sql(db_,
    "INSERT INTO devices(device_index,name,port,baudrate,default_speaker,"
    " default_volume,timeout,inter_msg_ms,enabled)"
    " VALUES(1,NULL,'/dev/cart_485_port3',9600,3,5,2.0,300,1)"
    " ON CONFLICT(device_index) DO NOTHING;");

  // voice_contents 加 device_index 列（NOT NULL DEFAULT 0 — SQLite 3.35+ 支持）
  if (!column_exists(db_, "voice_contents", "device_index")) {
    exec_sql(db_, "ALTER TABLE voice_contents ADD COLUMN device_index INTEGER NOT NULL DEFAULT 0;");
  }

  // 迁移完成，最后才 DROP 旧 config 表（数据已安全落 devices）
  exec_sql(db_, "DROP TABLE IF EXISTS config;");

  if (!exec_sql(db_, "COMMIT;")) {
    exec_sql(db_, "ROLLBACK;");
    return false;
  }
  return true;
}

bool VoiceStore::ensure_schema_locked() {
  if (!db_) return false;
  bool ok = true;
  // 全新库（无现成 voice.db）：迁移路径只建了 devices 表就提前返回，
  // 此处补齐 voice_contents 建表，否则后续建索引失败导致 open() 返回 false
  ok &= exec_sql(db_,
      "CREATE TABLE IF NOT EXISTS voice_contents ("
      "  id INTEGER PRIMARY KEY AUTOINCREMENT,"
      "  scene TEXT NOT NULL,"
      "  text TEXT NOT NULL,"
      "  speaker INTEGER,"
      "  volume INTEGER,"
      "  enabled INTEGER NOT NULL DEFAULT 1,"
      "  sort_order INTEGER NOT NULL DEFAULT 1,"
      "  updated_at INTEGER NOT NULL,"
      "  device_index INTEGER NOT NULL DEFAULT 0"
      ");");
  // devices：迁移已创建；此处确保索引
  ok &= exec_sql(db_, "CREATE UNIQUE INDEX IF NOT EXISTS idx_devices_port ON devices(port);");
  ok &= exec_sql(db_,
      "CREATE INDEX IF NOT EXISTS idx_vc_dev_scene "
      "ON voice_contents(device_index, scene, enabled, sort_order);");
  return ok;
}

// =============================================================================
// 出厂默认语音：仅当 voice_contents 表为空时植入（幂等，不覆盖用户/云端已有数据）
// 售卖车场景：device_index=0 为顾客主路（cart_485_port2），1 为第二路（cart_485_port3）
// speaker/volume 留 NULL → 播报时回退到 devices 表的 default_speaker / default_volume
// =============================================================================
bool VoiceStore::seed_default_items_locked() {
  if (!db_) return false;

  // 已有任意条目（含云端下发 / 用户自建）则跳过，绝不覆盖
  int64_t cnt = 0;
  sqlite3_stmt * cs = nullptr;
  if (sqlite3_prepare_v2(db_, "SELECT COUNT(*) FROM voice_contents", -1, &cs, nullptr) == SQLITE_OK) {
    if (sqlite3_step(cs) == SQLITE_ROW) cnt = sqlite3_column_int64(cs, 0);
    sqlite3_finalize(cs);
  }
  if (cnt > 0) return true;

  struct SeedRow { uint8_t dev; const char * scene; const char * text; int32_t sort; };
  static const SeedRow kSeed[] = {
    // ---- device_index=0：顾客主路（面向顾客） ----
    {0, "boot",          "系统已启动，欢迎使用售卖车",                 1},
    {0, "welcome",       "您好，欢迎光临，请扫码选购",                 1},
    {0, "hustle",        "新鲜美味，现做现卖，欢迎扫码下单",           1},
    {0, "order_success", "下单成功，请稍候，马上为您制作",             1},
    {0, "order_start",   "您的订单已开始制作，请稍候",                 1},
    {0, "pickup",        "您的餐品已制作完成，请取餐，谢谢惠顾",       1},
    {0, "sold_out",      "抱歉，该商品已售罄，请选择其他商品",         1},
    {0, "closing",       "今日营业已结束，感谢惠顾，欢迎下次光临",     1},
    {0, "fault",         "设备出现异常，请联系工作人员处理",           1},
    // ---- device_index=1：第二路（与主路相同的售卖场景，后期按需差异化） ----
    {1, "boot",          "系统已启动，欢迎使用售卖车",                 1},
    {1, "welcome",       "您好，欢迎光临，请扫码选购",                 1},
    {1, "hustle",        "新鲜美味，现做现卖，欢迎扫码下单",           1},
    {1, "order_success", "下单成功，请稍候，马上为您制作",             1},
    {1, "order_start",   "您的订单已开始制作，请稍候",                 1},
    {1, "pickup",        "您的餐品已制作完成，请取餐，谢谢惠顾",       1},
    {1, "sold_out",      "抱歉，该商品已售罄，请选择其他商品",         1},
    {1, "closing",       "今日营业已结束，感谢惠顾，欢迎下次光临",     1},
    {1, "fault",         "设备出现异常，请联系工作人员处理",           1},
  };

  exec_sql(db_, "BEGIN IMMEDIATE;");
  sqlite3_stmt * stmt = nullptr;
  const char * sql =
      "INSERT INTO voice_contents(device_index,scene,text,speaker,volume,"
      " enabled,sort_order,updated_at)"
      " VALUES(?,?,?,NULL,NULL,1,?,?);";
  if (sqlite3_prepare_v2(db_, sql, -1, &stmt, nullptr) != SQLITE_OK) {
    exec_sql(db_, "ROLLBACK;");
    return false;
  }
  bool ok = true;
  const int64_t ts = now_ms();
  for (const auto & r : kSeed) {
    sqlite3_reset(stmt);
    sqlite3_clear_bindings(stmt);
    sqlite3_bind_int(stmt, 1, r.dev);
    sqlite3_bind_text(stmt, 2, r.scene, -1, SQLITE_TRANSIENT);
    sqlite3_bind_text(stmt, 3, r.text, -1, SQLITE_TRANSIENT);
    sqlite3_bind_int(stmt, 4, r.sort);
    sqlite3_bind_int64(stmt, 5, ts);
    if (sqlite3_step(stmt) != SQLITE_DONE) ok = false;
  }
  sqlite3_finalize(stmt);
  if (!ok) { exec_sql(db_, "ROLLBACK;"); return false; }
  exec_sql(db_, "COMMIT;");
  return true;
}

// =============================================================================
// Item-level CRUD
// =============================================================================
int VoiceStore::insert_item(const VoiceLibraryItem & item) {
  std::lock_guard<std::mutex> lock(mtx_);
  if (!db_) return 0;
  int64_t ts = now_ms();
  sqlite3_stmt * stmt = nullptr;
  const char * sql =
      "INSERT INTO voice_contents(device_index,scene,text,speaker,volume,"
      " enabled,sort_order,updated_at)"
      " VALUES(?,?,?,?,?,?,?,?);";
  if (sqlite3_prepare_v2(db_, sql, -1, &stmt, nullptr) != SQLITE_OK) return 0;
  sqlite3_bind_int(stmt, 1, item.device_index);
  sqlite3_bind_text(stmt, 2, item.scene.c_str(), -1, SQLITE_TRANSIENT);
  sqlite3_bind_text(stmt, 3, item.text.c_str(), -1, SQLITE_TRANSIENT);
  if (item.speaker == 0) sqlite3_bind_null(stmt, 4); else sqlite3_bind_int(stmt, 4, item.speaker);
  if (item.volume == 0) sqlite3_bind_null(stmt, 5); else sqlite3_bind_int(stmt, 5, item.volume);
  sqlite3_bind_int(stmt, 6, item.enabled ? 1 : 0);
  sqlite3_bind_int(stmt, 7, item.sort_order);
  sqlite3_bind_int64(stmt, 8, ts);
  sqlite3_step(stmt);
  sqlite3_finalize(stmt);
  return static_cast<int>(sqlite3_last_insert_rowid(db_));
}

bool VoiceStore::find_item(int id, VoiceLibraryItem & out) const {
  std::lock_guard<std::mutex> lock(mtx_);
  if (!db_ || id <= 0) return false;
  sqlite3_stmt * stmt = nullptr;
  const char * sql =
      "SELECT id,device_index,scene,text,speaker,volume,enabled,sort_order,updated_at"
      " FROM voice_contents WHERE id=? LIMIT 1;";
  if (sqlite3_prepare_v2(db_, sql, -1, &stmt, nullptr) != SQLITE_OK) return false;
  sqlite3_bind_int(stmt, 1, id);
  bool found = false;
  if (sqlite3_step(stmt) == SQLITE_ROW) {
    out = read_item_row(stmt);
    found = true;
  }
  sqlite3_finalize(stmt);
  return found;
}

VoiceLibraryItem VoiceStore::merge_item_update(const VoiceLibraryItem & base,
                                               const VoiceLibraryItem & patch,
                                               uint32_t fields_mask) {
  if (fields_mask == 0) return patch;  // 旧调用方未带掩码：保持全量覆盖语义
  VoiceLibraryItem out = base;
  if (fields_mask & item_field::kDeviceIndex) out.device_index = patch.device_index;
  if (fields_mask & item_field::kScene)       out.scene = patch.scene;
  if (fields_mask & item_field::kText)        out.text = patch.text;
  if (fields_mask & item_field::kSpeaker)     out.speaker = patch.speaker;
  if (fields_mask & item_field::kVolume)      out.volume = patch.volume;
  if (fields_mask & item_field::kEnabled)     out.enabled = patch.enabled;
  if (fields_mask & item_field::kSortOrder)   out.sort_order = patch.sort_order;
  return out;
}

bool VoiceStore::update_item(const VoiceLibraryItem & item) {
  std::lock_guard<std::mutex> lock(mtx_);
  if (!db_ || item.id <= 0) return false;
  sqlite3_stmt * stmt = nullptr;
  const char * sql =
      "UPDATE voice_contents SET device_index=?, scene=?, text=?,"
      " speaker=?, volume=?, enabled=?, sort_order=?, updated_at=?"
      " WHERE id=?;";
  if (sqlite3_prepare_v2(db_, sql, -1, &stmt, nullptr) != SQLITE_OK) return false;
  sqlite3_bind_int(stmt, 1, item.device_index);
  sqlite3_bind_text(stmt, 2, item.scene.c_str(), -1, SQLITE_TRANSIENT);
  sqlite3_bind_text(stmt, 3, item.text.c_str(), -1, SQLITE_TRANSIENT);
  if (item.speaker == 0) sqlite3_bind_null(stmt, 4); else sqlite3_bind_int(stmt, 4, item.speaker);
  if (item.volume == 0) sqlite3_bind_null(stmt, 5); else sqlite3_bind_int(stmt, 5, item.volume);
  sqlite3_bind_int(stmt, 6, item.enabled ? 1 : 0);
  sqlite3_bind_int(stmt, 7, item.sort_order);
  sqlite3_bind_int64(stmt, 8, now_ms());
  sqlite3_bind_int(stmt, 9, item.id);
  sqlite3_step(stmt);
  sqlite3_finalize(stmt);
  return sqlite3_changes(db_) > 0;
}

bool VoiceStore::delete_item(int id) {
  std::lock_guard<std::mutex> lock(mtx_);
  if (!db_ || id <= 0) return false;
  sqlite3_stmt * stmt = nullptr;
  if (sqlite3_prepare_v2(db_, "DELETE FROM voice_contents WHERE id=?;",
                         -1, &stmt, nullptr) != SQLITE_OK) return false;
  sqlite3_bind_int(stmt, 1, id);
  sqlite3_step(stmt);
  sqlite3_finalize(stmt);
  return sqlite3_changes(db_) > 0;
}

std::vector<VoiceLibraryItem> VoiceStore::list_all_items() const {
  std::lock_guard<std::mutex> lock(mtx_);
  return do_list_items(nullptr);
}

std::vector<VoiceLibraryItem> VoiceStore::list_items_by_device(uint8_t device_index) const {
  std::lock_guard<std::mutex> lock(mtx_);
  return do_list_items(&device_index);
}

std::vector<VoiceLibraryItem> VoiceStore::get_scene_contents(
    uint8_t device_index, const std::string & scene) const {
  std::lock_guard<std::mutex> lock(mtx_);
  std::vector<VoiceLibraryItem> out;
  if (!db_) return out;
  const char * sql =
      "SELECT id,device_index,scene,text,speaker,volume,enabled,sort_order,updated_at"
      " FROM voice_contents"
      " WHERE device_index=? AND scene=? AND enabled=1"
      " ORDER BY sort_order ASC, id ASC;";
  sqlite3_stmt * stmt = nullptr;
  if (sqlite3_prepare_v2(db_, sql, -1, &stmt, nullptr) != SQLITE_OK) return out;
  sqlite3_bind_int(stmt, 1, device_index);
  sqlite3_bind_text(stmt, 2, scene.c_str(), -1, SQLITE_TRANSIENT);
  while (sqlite3_step(stmt) == SQLITE_ROW) out.push_back(read_item_row(stmt));
  sqlite3_finalize(stmt);
  return out;
}

bool VoiceStore::replace_items(uint8_t device_index,
                               const std::vector<VoiceLibraryItem> & items) {
  std::lock_guard<std::mutex> lock(mtx_);
  if (!db_) return false;
  exec_sql(db_, "BEGIN IMMEDIATE;");

  // 清空：device_index=255 表示全部，否则只清指定设备
  {
    sqlite3_stmt * stmt = nullptr;
    if (device_index == 255) {
      exec_sql(db_, "DELETE FROM voice_contents;");
    } else {
      if (sqlite3_prepare_v2(db_, "DELETE FROM voice_contents WHERE device_index=?;",
                             -1, &stmt, nullptr) == SQLITE_OK) {
        sqlite3_bind_int(stmt, 1, device_index);
        sqlite3_step(stmt);
        sqlite3_finalize(stmt);
      }
    }
  }

  // 全部插入
  bool all_ok = true;
  for (const auto & it : items) {
    sqlite3_stmt * stmt = nullptr;
    const char * sql =
        "INSERT INTO voice_contents(device_index,scene,text,speaker,volume,"
        " enabled,sort_order,updated_at)"
        " VALUES(?,?,?,?,?,?,?,?);";
    if (sqlite3_prepare_v2(db_, sql, -1, &stmt, nullptr) != SQLITE_OK) {
      all_ok = false; continue;
    }
    sqlite3_bind_int(stmt, 1, it.device_index);
    sqlite3_bind_text(stmt, 2, it.scene.c_str(), -1, SQLITE_TRANSIENT);
    sqlite3_bind_text(stmt, 3, it.text.c_str(), -1, SQLITE_TRANSIENT);
    if (it.speaker == 0) sqlite3_bind_null(stmt, 4); else sqlite3_bind_int(stmt, 4, it.speaker);
    if (it.volume == 0) sqlite3_bind_null(stmt, 5); else sqlite3_bind_int(stmt, 5, it.volume);
    sqlite3_bind_int(stmt, 6, it.enabled ? 1 : 0);
    sqlite3_bind_int(stmt, 7, it.sort_order);
    sqlite3_bind_int64(stmt, 8, now_ms());
    sqlite3_step(stmt);
    sqlite3_finalize(stmt);
  }

  if (!exec_sql(db_, "COMMIT;")) { exec_sql(db_, "ROLLBACK;"); return false; }
  return all_ok;
}

// =============================================================================
// Device-level
// =============================================================================
bool VoiceStore::insert_device(const VoiceLibraryDevice & dev) {
  std::lock_guard<std::mutex> lock(mtx_);
  if (!db_) return false;
  sqlite3_stmt * stmt = nullptr;
  const char * sql =
      "INSERT INTO devices(device_index,name,port,baudrate,default_speaker,"
      " default_volume,timeout,inter_msg_ms,enabled) VALUES(?,?,?,?,?,?,?,?,?);";
  if (sqlite3_prepare_v2(db_, sql, -1, &stmt, nullptr) != SQLITE_OK) return false;
  sqlite3_bind_int(stmt, 1, dev.device_index);
  sqlite3_bind_text(stmt, 2, dev.name.empty() ? nullptr : dev.name.c_str(), -1, SQLITE_TRANSIENT);
  sqlite3_bind_text(stmt, 3, dev.port.c_str(), -1, SQLITE_TRANSIENT);
  sqlite3_bind_int(stmt, 4, dev.baudrate);
  sqlite3_bind_int(stmt, 5, dev.default_speaker);
  sqlite3_bind_int(stmt, 6, dev.default_volume);
  sqlite3_bind_double(stmt, 7, dev.timeout);
  sqlite3_bind_int(stmt, 8, dev.inter_msg_ms);
  sqlite3_bind_int(stmt, 9, dev.enabled ? 1 : 0);
  sqlite3_step(stmt);
  sqlite3_finalize(stmt);
  return sqlite3_changes(db_) > 0;
}

VoiceLibraryDevice VoiceStore::merge_device_update(const VoiceLibraryDevice & base,
                                                   const VoiceLibraryDevice & patch,
                                                   uint32_t fields_mask) {
  VoiceLibraryDevice out = base;
  out.device_index = base.device_index;  // PK 不可改
  if (fields_mask == 0) {
    // 全量覆盖兼容：除 port/baudrate（硬件固定映射）外全部取 patch
    out.name = patch.name;
    out.default_speaker = patch.default_speaker;
    out.default_volume = patch.default_volume;
    out.timeout = patch.timeout;
    out.inter_msg_ms = patch.inter_msg_ms;
    out.enabled = patch.enabled;
    return out;
  }
  if (fields_mask & device_field::kName)           out.name = patch.name;
  if (fields_mask & device_field::kDefaultSpeaker) out.default_speaker = patch.default_speaker;
  if (fields_mask & device_field::kDefaultVolume)  out.default_volume = patch.default_volume;
  if (fields_mask & device_field::kTimeout)        out.timeout = patch.timeout;
  if (fields_mask & device_field::kInterMsgMs)     out.inter_msg_ms = patch.inter_msg_ms;
  if (fields_mask & device_field::kEnabled)        out.enabled = patch.enabled;
  return out;
}

bool VoiceStore::update_device(const VoiceLibraryDevice & dev) {
  std::lock_guard<std::mutex> lock(mtx_);
  if (!db_) return false;
  sqlite3_stmt * stmt = nullptr;
  const char * sql =
      "UPDATE devices SET name=?, port=?, baudrate=?, default_speaker=?,"
      " default_volume=?, timeout=?, inter_msg_ms=?, enabled=?"
      " WHERE device_index=?;";
  if (sqlite3_prepare_v2(db_, sql, -1, &stmt, nullptr) != SQLITE_OK) return false;
  sqlite3_bind_text(stmt, 1, dev.name.empty() ? nullptr : dev.name.c_str(), -1, SQLITE_TRANSIENT);
  sqlite3_bind_text(stmt, 2, dev.port.c_str(), -1, SQLITE_TRANSIENT);
  sqlite3_bind_int(stmt, 3, dev.baudrate);
  sqlite3_bind_int(stmt, 4, dev.default_speaker);
  sqlite3_bind_int(stmt, 5, dev.default_volume);
  sqlite3_bind_double(stmt, 6, dev.timeout);
  sqlite3_bind_int(stmt, 7, dev.inter_msg_ms);
  sqlite3_bind_int(stmt, 8, dev.enabled ? 1 : 0);
  sqlite3_bind_int(stmt, 9, dev.device_index);
  sqlite3_step(stmt);
  sqlite3_finalize(stmt);
  return sqlite3_changes(db_) > 0;
}

bool VoiceStore::delete_device(uint8_t device_index) {
  std::lock_guard<std::mutex> lock(mtx_);
  if (!db_) return false;
  exec_sql(db_, "BEGIN IMMEDIATE;");
  // 级联：先删该设备所有 items，再删设备行
  bool ok = true;
  {
    sqlite3_stmt * stmt = nullptr;
    if (sqlite3_prepare_v2(db_, "DELETE FROM voice_contents WHERE device_index=?;",
                           -1, &stmt, nullptr) == SQLITE_OK) {
      sqlite3_bind_int(stmt, 1, device_index);
      sqlite3_step(stmt);
      sqlite3_finalize(stmt);
    }
  }
  {
    sqlite3_stmt * stmt = nullptr;
    if (sqlite3_prepare_v2(db_, "DELETE FROM devices WHERE device_index=?;",
                           -1, &stmt, nullptr) != SQLITE_OK) { ok = false; }
    else {
      sqlite3_bind_int(stmt, 1, device_index);
      sqlite3_step(stmt);
      sqlite3_finalize(stmt);
      if (sqlite3_changes(db_) == 0) ok = false;
    }
  }
  if (!exec_sql(db_, ok ? "COMMIT;" : "ROLLBACK;")) { exec_sql(db_, "ROLLBACK;"); return false; }
  return ok;
}

std::vector<VoiceLibraryDevice> VoiceStore::list_all_devices() const {
  std::lock_guard<std::mutex> lock(mtx_);
  std::vector<VoiceLibraryDevice> out;
  if (!db_) return out;
  const char * sql =
      "SELECT device_index,name,port,baudrate,default_speaker,"
      " default_volume,timeout,inter_msg_ms,enabled FROM devices ORDER BY device_index ASC;";
  sqlite3_stmt * stmt = nullptr;
  if (sqlite3_prepare_v2(db_, sql, -1, &stmt, nullptr) != SQLITE_OK) return out;
  while (sqlite3_step(stmt) == SQLITE_ROW) {
    VoiceLibraryDevice d;
    d.device_index = sqlite3_column_int(stmt, 0);
    const unsigned char * n = sqlite3_column_text(stmt, 1);
    d.name = n ? reinterpret_cast<const char *>(n) : "";
    const unsigned char * p = sqlite3_column_text(stmt, 2);
    d.port = p ? reinterpret_cast<const char *>(p) : "";
    d.baudrate = static_cast<uint32_t>(sqlite3_column_int(stmt, 3));
    d.default_speaker = sqlite3_column_int(stmt, 4);
    d.default_volume = static_cast<uint8_t>(sqlite3_column_int(stmt, 5));
    d.timeout = static_cast<float>(sqlite3_column_double(stmt, 6));
    d.inter_msg_ms = sqlite3_column_int(stmt, 7);
    d.enabled = sqlite3_column_int(stmt, 8) != 0;
    out.push_back(std::move(d));
  }
  sqlite3_finalize(stmt);
  return out;
}

bool VoiceStore::find_device(uint8_t device_index, VoiceLibraryDevice & out) const {
  std::lock_guard<std::mutex> lock(mtx_);
  if (!db_) return false;
  sqlite3_stmt * stmt = nullptr;
  const char * sql =
      "SELECT device_index,name,port,baudrate,default_speaker,"
      " default_volume,timeout,inter_msg_ms,enabled FROM devices WHERE device_index=? LIMIT 1;";
  if (sqlite3_prepare_v2(db_, sql, -1, &stmt, nullptr) != SQLITE_OK) return false;
  sqlite3_bind_int(stmt, 1, device_index);
  bool found = false;
  if (sqlite3_step(stmt) == SQLITE_ROW) {
    out.device_index = sqlite3_column_int(stmt, 0);
    const unsigned char * n = sqlite3_column_text(stmt, 1);
    out.name = n ? reinterpret_cast<const char *>(n) : "";
    const unsigned char * p = sqlite3_column_text(stmt, 2);
    out.port = p ? reinterpret_cast<const char *>(p) : "";
    out.baudrate = static_cast<uint32_t>(sqlite3_column_int(stmt, 3));
    out.default_speaker = sqlite3_column_int(stmt, 4);
    out.default_volume = static_cast<uint8_t>(sqlite3_column_int(stmt, 5));
    out.timeout = static_cast<float>(sqlite3_column_double(stmt, 6));
    out.inter_msg_ms = sqlite3_column_int(stmt, 7);
    out.enabled = sqlite3_column_int(stmt, 8) != 0;
    found = true;
  }
  sqlite3_finalize(stmt);
  return found;
}

// =============================================================================
// 内部辅助（必须在 mtx_ 已持有时调用）
// =============================================================================
std::vector<VoiceLibraryItem> VoiceStore::do_list_items(const uint8_t * dev_filter) const {
  std::vector<VoiceLibraryItem> out;
  if (!db_) return out;
  std::string sql;
  if (dev_filter) {
    sql = "SELECT id,device_index,scene,text,speaker,volume,enabled,sort_order,updated_at"
          " FROM voice_contents WHERE device_index=?"
          " ORDER BY device_index ASC, scene ASC, sort_order ASC, id ASC;";
  } else {
    sql = "SELECT id,device_index,scene,text,speaker,volume,enabled,sort_order,updated_at"
          " FROM voice_contents ORDER BY device_index ASC, scene ASC, sort_order ASC, id ASC;";
  }
  sqlite3_stmt * stmt = nullptr;
  if (sqlite3_prepare_v2(db_, sql.c_str(), -1, &stmt, nullptr) != SQLITE_OK) return out;
  if (dev_filter) sqlite3_bind_int(stmt, 1, *dev_filter);
  while (sqlite3_step(stmt) == SQLITE_ROW) out.push_back(read_item_row(stmt));
  sqlite3_finalize(stmt);
  return out;
}

VoiceLibraryItem VoiceStore::read_item_row(sqlite3_stmt * stmt) const {
  VoiceLibraryItem r;
  r.id = sqlite3_column_int(stmt, 0);
  r.device_index = sqlite3_column_int(stmt, 1);
  const unsigned char * s = sqlite3_column_text(stmt, 2);
  r.scene = s ? reinterpret_cast<const char *>(s) : "";
  const unsigned char * t = sqlite3_column_text(stmt, 3);
  r.text = t ? reinterpret_cast<const char *>(t) : "";
  r.speaker = (sqlite3_column_type(stmt, 4) == SQLITE_NULL) ? 0 : sqlite3_column_int(stmt, 4);
  r.volume = (sqlite3_column_type(stmt, 5) == SQLITE_NULL) ? 0 :
             static_cast<uint8_t>(sqlite3_column_int(stmt, 5));
  r.enabled = sqlite3_column_int(stmt, 6) != 0;
  r.sort_order = sqlite3_column_int(stmt, 7);
  r.updated_at = sqlite3_column_int64(stmt, 8);
  return r;
}

}  // namespace core
}  // namespace driver_audio
