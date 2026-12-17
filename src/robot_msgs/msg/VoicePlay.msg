# /voice_play → driver_audio；节点内按优先级插播（防撞告警最高）
uint8 PRIORITY_ALARM=0
uint8 PRIORITY_HIGH=1
uint8 PRIORITY_NORMAL=2

ProtocolHeader header
uint8 priority
string text                  # TTS 文本
string audio_uri             # 预录音频；空=走 TTS
uint8 volume                 # 0=未设置走车端库默认；BY-E001 范围 1-10
int32 speaker                # 发音人编号（BY-E001：3/51/52/53/54/55）；0=未设置走默认
string scene                 # 场景标识：非空时 driver_audio 忽略 text，查 SQLite 取该场景多条内容顺序播报；空=直传 text（云端 cmd/voice 路径）
uint8 device_index           # 0=主设备（默认）；对应 /dev/cart_485_portN 的 N；
                             # 业务节点（alarm 等）按车端接线确定目标设备；
                             # 云端 cmd/voice 未指定时由 bridge 默认 0（CDR 末尾添加，向后兼容）
