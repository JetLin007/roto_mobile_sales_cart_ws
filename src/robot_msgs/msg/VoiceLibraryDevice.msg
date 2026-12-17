# =============================================================================
# VoiceLibraryDevice — 一台 TTS 设备配置（devices 表单行）
# -----------------------------------------------------------------------------
# device_index：0-based 硬件槽位（u  cart_485_portN 的 N），云端显式指定，车端不自增
# port：实际串口路径；由运维按现场接插填
# default_speaker / default_volume：本条设备的全局默认，供该设备上未显式设 speaker/volume 的条目回落
# timeout / inter_msg_ms：设备自己的回复等待 + 同场景多条播报间隔（BY-E001 固定 9600）
# =============================================================================

ProtocolHeader header

uint8 device_index
string name
string port
uint32 baudrate
int32 default_speaker
uint8 default_volume
float32 timeout             # 秒，回复 OK 的等待
int32 inter_msg_ms          # 同场景多条间间隔（毫秒）
bool enabled
