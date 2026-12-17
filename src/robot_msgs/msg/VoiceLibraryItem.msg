# =============================================================================
# VoiceLibraryItem — 语音库条目（voice_contents 单条）
# -----------------------------------------------------------------------------
# device_index：0-based，对应 /dev/cart_485_portN 的 N（一台 CH9344 多口）。
#               不传 = 0（主 TTS）
# speaker / volume：0 或不传 = NULL → 播报时用所属设备 default_speaker/default_volume
# id：车端自增（ADD 不传；UPDATE/DELETE/REPLACE 里每条必须给）
# updated_at：毫秒时间戳，车端写库时自动填；云端可忽略
# =============================================================================

ProtocolHeader header

int32 id
uint8 device_index
string scene
string text
int32 speaker        # 0=未设置（用设备默认）；BY-E001 合法 {3,51,52,53,54,55}
uint8 volume         # 0=未设置（用设备默认）；范围 1-10
bool enabled
int32 sort_order     # 同 scene 多条的播报顺序（升序）
int64 updated_at     # 毫秒时间戳（车端填，云端忽略）
