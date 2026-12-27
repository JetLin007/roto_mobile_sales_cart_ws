# 协议 2.2.5 cmd/device
uint8 CMD_SET_TEMPERATURE=0
uint8 CMD_FORCE_UNLOCK=1
uint8 CMD_STOP=2
uint8 CMD_ENTER_REMOTE=3
uint8 CMD_EXIT_REMOTE=4
uint8 CMD_SIM_ALARM_ON=5   # 联调专用：一键开启模拟异常告警（BMS 保护轮换 + 周期自检告警）
uint8 CMD_SIM_ALARM_OFF=6  # 联调专用：一键关闭模拟异常告警（BMS 数据恢复→告警 CLEARED，停发周期告警）
uint8 CMD_PARKING_BRAKE=7  # 驻车：抱闸锁止（底盘禁止运动，需解除驻车后才能控制底盘）
uint8 CMD_PARKING_RELEASE=8 # 解除驻车：抱闸释放（允许控制底盘运动）
uint8 UNIT_C=0
uint8 UNIT_F=1

ProtocolHeader header
string operator_id        # 审计标识，不等于驾驶权
string target             # CHASSIS / COFFEE_MACHINE / MERCHANDISE_CABINET / DRINK_FRIDGE
string module_id
uint8 command             # CMD_*
bool enable               # cmd/device 下发的目标状态：云端 UI 的真实意图（开启=true/关闭=false）。
                          # UI 每次操作会连发 CMD_SIM_ALARM_ON(5)+CMD_SIM_ALARM_OFF(6) 一对，两条 enable 相同，
                          # 设备端须以 enable 为准判断开/关，不能仅凭 command 脉冲。
                          # bridge 解码时若 JSON 缺失 enable，则按 command 推导默认值（5→true / 6→false），兼容旧客户端。
string control_session_id # ENTER_REMOTE 必填
string auth_ref           # ENTER_REMOTE 必填，已授权引用
float32 target_temp       # 0 表示未设置
uint8 unit                # UNIT_*
int64 expire_at_ms        # ENTER_REMOTE 必填；0=不适用
