# =============================================================================
# VoiceLibraryCommand — 云端对语音库执行 CRUD / 设备管理
# -----------------------------------------------------------------------------
# 大写 action，枚举对齐云端 JSON "action" 字段
#   QUERY       — 取库：device_index 可选，给=只返回该设备内容，不带=全量
#   ADD         — 新增条目：item 必填，id 不传（车端自增）
#   UPDATE      — 更新条目：item.id 必填
#   DELETE      — 删除条目：item.id 必填
#   REPLACE     — 原子替换：items[] 必填；device_index 可选（给=只换该设备，不带=全部清空重灌）
#   ADD_DEVICE  — 新增设备：device 必填，device_index 必填（不允自动分配）
#   UPDATE_DEVICE — 改设备：device.device_index 必填
#   DELETE_DEVICE — 删设备：device.device_index 必填；设备上所有 contents 级联删除
# =============================================================================

string ACTION_QUERY="QUERY"
string ACTION_ADD="ADD"
string ACTION_UPDATE="UPDATE"
string ACTION_DELETE="DELETE"
string ACTION_REPLACE="REPLACE"
string ACTION_ADD_DEVICE="ADD_DEVICE"
string ACTION_UPDATE_DEVICE="UPDATE_DEVICE"
string ACTION_DELETE_DEVICE="DELETE_DEVICE"

# ---- UPDATE 部分字段掩码（bit=1 表示云端 JSON 显式提供该字段）----
# 车载 driver_audio 只覆盖掩码包含的字段，未提供的字段保持库中原值，
# 避免云端只改 enabled 时把 scene/text/device_index 等清空（局部更新按全量覆盖写库的缺陷）。
uint32 ITEM_FIELD_DEVICE_INDEX=1
uint32 ITEM_FIELD_SCENE=2
uint32 ITEM_FIELD_TEXT=4
uint32 ITEM_FIELD_SPEAKER=8
uint32 ITEM_FIELD_VOLUME=16
uint32 ITEM_FIELD_ENABLED=32
uint32 ITEM_FIELD_SORT_ORDER=64

uint32 DEVICE_FIELD_NAME=1
uint32 DEVICE_FIELD_DEFAULT_SPEAKER=2
uint32 DEVICE_FIELD_DEFAULT_VOLUME=4
uint32 DEVICE_FIELD_TIMEOUT=8
uint32 DEVICE_FIELD_INTER_MSG_MS=16
uint32 DEVICE_FIELD_ENABLED=32

ProtocolHeader header

string action                       # 大写 ACTION_* 字符串
string operator_id                 # 操作者标识，云端审计用

# ---- item-level ----
uint8 device_index                  # 可选：QUERY/REPLACE 指定设备范围；ADD 不指定=0
VoiceLibraryItem item               # 单条操作（ADD/UPDATE/DELETE）时携带
VoiceLibraryItem[] items            # REPLACE 时携带完整集（必填）

# ---- device-level ----
VoiceLibraryDevice device           # 设备管理（ADD_DEVICE/UPDATE_DEVICE/DELETE_DEVICE）时携带

string error_message                # 车端处理失败时填；成功为空

# UPDATE / UPDATE_DEVICE 的部分字段掩码（由 bridge 解码 JSON 时按“字段存在”填；
# 为 0 表示旧调用方未提供掩码，车端按全量覆盖兼容处理）
uint32 item_fields_mask
uint32 device_fields_mask
