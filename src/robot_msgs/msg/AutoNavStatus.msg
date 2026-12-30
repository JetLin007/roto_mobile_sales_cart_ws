# 自动驾驶编排节点 app_auto_nav 的运行状态（算法团队订阅此 topic 获知车端是否接管）
# 发布频率 1Hz；状态跳变立即发
uint8 STATE_IDLE=0        # 未接管：算法指令被忽略，底盘由 RC/云端远控/本地业务控制
uint8 STATE_ARMING=1      # 准备接管中（已收到 ARM 请求，等待算法心跳 + 底盘就绪）
uint8 STATE_ACTIVE=2      # 已接管：算法 /auto/cmd_vel 正在下发到底盘
uint8 STATE_FAULT=3       # 异常退出（算法心跳超时/底盘急停/限幅超限），已发停车

ProtocolHeader header
uint8 state               # STATE_*
bool algorithm_heartbeat_ok   # 算法 /auto/heartbeat 是否存活（500ms 看门狗）
bool chassis_ready           # 底盘是否就绪（online && !estop && !parked）
string reason                # 当前状态说明 / FAULT 原因，便于日志追溯
float32 last_linear_x        # 最近下发到底盘的速度（m/s）
float32 last_angular_z        # 最近下发到底盘的角速度（rad/s）
