# 毫米波雷达单个目标（SR71/AFM711，帧ID 0x60B 解析结果）
uint8 DYN_STOPPED=0       # 静止
uint8 DYN_ONCOMING=1      # 迎面来
uint8 DYN_GOING=2         # 同向
uint8 DYN_CROSSING=3      # 横穿

uint8 target_id           # 目标 ID（0~255）
float32 dist_long_m       # 纵向距离 m（分辨率 0.1m，目标在雷达前方为正）
float32 dist_lat_m        # 横向距离 m（分辨率 0.1m，左负右正）
float32 vrel_long_mps     # 纵向相对速度 m/s（分辨率 0.25m/s，靠近为负）
float32 vrel_lat_mps      # 横向相对速度 m/s（分辨率 0.25m/s）
float32 rcs_db            # RCS 反射强度 dBm²（分辨率 0.5）
uint8 dyn_prop            # DYN_* 动态属性
