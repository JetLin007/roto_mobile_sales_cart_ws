#ifndef DRIVER_AUDIO_CORE_VOICE_STORE_HPP_
#define DRIVER_AUDIO_CORE_VOICE_STORE_HPP_

#include <cstdint>
#include <mutex>
#include <string>
#include <vector>

struct sqlite3;
struct sqlite3_stmt;

namespace driver_audio {
namespace core {

// =============================================================================
// VoiceLibraryItem / VoiceLibraryDevice — 与 robot_msgs/msg/VoiceLibraryItem.msg /
// VoiceLibraryDevice.msg 字段对齐；node 层做 ↔ ROS 结构体转换（接口裁决 D6）
// =============================================================================
struct VoiceLibraryItem {
  int id = 0;                    // ADD 时 0=车端自增
  uint8_t device_index = 0;      // 归属设备槽位
  std::string scene;
  std::string text;
  int32_t speaker = 0;           // 0=未设置（用设备默认）
  uint8_t volume = 0;            // 0=未设置
  bool enabled = true;
  int32_t sort_order = 1;
  int64_t updated_at = 0;        // 毫秒时间戳
};

struct VoiceLibraryDevice {
  uint8_t device_index = 0;      // 硬件槽位（不可改的 PK）
  std::string name;
  std::string port;
  uint32_t baudrate = 9600;
  int32_t default_speaker = 3;
  uint8_t default_volume = 5;
  float timeout = 2.0f;
  int32_t inter_msg_ms = 300;
  bool enabled = true;
};

// UPDATE 部分字段掩码：与 robot_msgs/msg/VoiceLibraryCommand.msg 的
// ITEM_FIELD_* / DEVICE_FIELD_* 常量数值一致（bit=1 表示云端显式提供了该字段）
namespace item_field {
constexpr uint32_t kDeviceIndex = 1u << 0;
constexpr uint32_t kScene       = 1u << 1;
constexpr uint32_t kText        = 1u << 2;
constexpr uint32_t kSpeaker     = 1u << 3;
constexpr uint32_t kVolume      = 1u << 4;
constexpr uint32_t kEnabled     = 1u << 5;
constexpr uint32_t kSortOrder   = 1u << 6;
}  // namespace item_field
namespace device_field {
constexpr uint32_t kName           = 1u << 0;
constexpr uint32_t kDefaultSpeaker = 1u << 1;
constexpr uint32_t kDefaultVolume  = 1u << 2;
constexpr uint32_t kTimeout        = 1u << 3;
constexpr uint32_t kInterMsgMs     = 1u << 4;
constexpr uint32_t kEnabled        = 1u << 5;
}  // namespace device_field

// =============================================================================
// VoiceStore — 语音库 SQLite 持久化（含旧库迁移）
// -----------------------------------------------------------------------------
// 纯 C++，不含 ROS 运行时（接口裁决 D6）。
//
// **Schema（迁移 v1 → v2）**：
//   旧：voice_contents(id,scene,text,speaker?,volume?,enabled,sort_order,updated_at)
//       config(key TEXT PK, value TEXT)            — 单台默认 speaker/volume/port/...
//   新：devices(device_index PK, name, port, baudrate, default_speaker, default_volume,
//               timeout, inter_msg_ms, enabled)
//       voice_contents(..., device_index NOT NULL DEFAULT 0, ...) — 每条条目归属一台设备
//
// **迁移（幂等，禁 DROP TABLE 在启动路径）**：
//   1) 若 devices 表已存在 → 全部完成（第二启动）
//   2) 若 config 表存在 → 读出旧值 → CREATE devices → INSERT device_index=0
//      行（保留旧默认） → ALTER voice_contents ADD COLUMN device_index
//      NOT NULL DEFAULT 0 → DROP config（安全，数据已迁走）
//   3) 若 config 表不存在 → 直接 CREATE devices + INSERT 默认 device 0
//
// 并发：内部 mutex + sqlite3 单连接 WAL + busy_timeout；写走事务。
// =============================================================================
class VoiceStore {
 public:
  VoiceStore();
  ~VoiceStore();

  bool open(const std::string & path);
  void close();
  bool is_open() const { return db_ != nullptr; }

  // ---------- Item-level ----------
  // 返回新分配的 id（失败返回 0）。device_index=0 表示主设备。
  int insert_item(const VoiceLibraryItem & item);
  bool update_item(const VoiceLibraryItem & item);  // item.id 必填
  bool find_item(int id, VoiceLibraryItem & out) const;
  bool delete_item(int id);
  // 局部更新合并：仅用 patch 中 fields_mask 指定的字段覆盖 base，其余保持原值。
  // fields_mask == 0 表示旧调用方未提供掩码 → 退化为全量覆盖（返回 patch）。
  static VoiceLibraryItem merge_item_update(const VoiceLibraryItem & base,
                                            const VoiceLibraryItem & patch,
                                            uint32_t fields_mask);
  // list_all / list_by_device / list_by_scene — 全量或按 device_index 过滤
  std::vector<VoiceLibraryItem> list_all_items() const;
  std::vector<VoiceLibraryItem> list_items_by_device(uint8_t device_index) const;
  // 播报时取某场景 enabled 条目（用于驱动播报）；按 sort_order ASC, id ASC
  std::vector<VoiceLibraryItem> get_scene_contents(uint8_t device_index,
                                                   const std::string & scene) const;
  // 原子 replace：清空指定 device 所有条目再插入 items[]（同一事务）。
  // device_index=255 表示清空 ALL devices（不常用，但 REPLACE 整库时用）
  bool replace_items(uint8_t device_index, const std::vector<VoiceLibraryItem> & items);

  // ---------- Device-level ----------
  bool insert_device(const VoiceLibraryDevice & dev);  // device_index 必填
  bool update_device(const VoiceLibraryDevice & dev);   // device_index 必填
  // 设备局部更新合并：port/baudrate 为硬件固定映射，永不从 patch 覆盖；
  // fields_mask == 0 表示全量覆盖（patch 的 port/baudrate 仍保留 base 值）。
  static VoiceLibraryDevice merge_device_update(const VoiceLibraryDevice & base,
                                                const VoiceLibraryDevice & patch,
                                                uint32_t fields_mask);
  // 删除设备：先删该设备所有 items（级联）再删设备行
  bool delete_device(uint8_t device_index);
  std::vector<VoiceLibraryDevice> list_all_devices() const;
  bool find_device(uint8_t device_index, VoiceLibraryDevice & out) const;

 private:
  bool migrate_v1_to_v2_locked();   // 幂等迁移（检测 → ALTER → 落新表 → 最后 DROP 旧 config）
  bool ensure_schema_locked();      // 新库建表（只在迁移未做过时走）
  bool seed_default_items_locked(); // 表为空时植入售卖场景出厂默认语音（幂等，不覆盖已有数据）

  // 内部辅助（调用方已持锁）
  std::vector<VoiceLibraryItem> do_list_items(const uint8_t * dev_filter) const;
  VoiceLibraryItem read_item_row(sqlite3_stmt * stmt) const;

  sqlite3 * db_{nullptr};
  mutable std::mutex mtx_;
};

}  // namespace core
}  // namespace driver_audio

#endif  // DRIVER_AUDIO_CORE_VOICE_STORE_HPP_
