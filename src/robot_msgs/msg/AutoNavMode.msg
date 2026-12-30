# 自动驾驶接管/退出请求（算法团队发布，app_auto_nav 订阅）
# 与云端 cmd/device ENTER_REMOTE 互斥：接管期间忽略云端远控；遥控 RC 始终可抢占
uint8 CMD_ARM=1     # 请求接管（进入 ARMING→ACTIVE）
uint8 CMD_DISARM=2  # 请求退出（回 IDLE，发停车）

ProtocolHeader header
uint8 command           # CMD_ARM / CMD_DISARM
string reason           # 可选：请求原因（日志追溯）
