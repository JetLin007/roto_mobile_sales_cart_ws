# =============================================================================
# VoiceLibraryReport — 车端全量上报（每次 QUERY / 每次写库后自动发送）
# -----------------------------------------------------------------------------
# devices[]：当前所有已注册的设备（enabled=true/false 都上，云端判断是否要展示）
# items[]：所有 voice_contents，每条 item 含 device_index 归属
# 云端字段对齐 voice_library payload（由 bridge 直接 encode 成 JSON 发 voice/library）
# =============================================================================

ProtocolHeader header

VoiceLibraryDevice[] devices
VoiceLibraryItem[] items
