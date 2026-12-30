# 毫米波雷达一帧输出（driver_radar 发布）
# 发布频率：雷达按测量周期主动推送（典型 10~20Hz）
ProtocolHeader header
string radar_frame              # 来源雷达 frame_id（如 front_radar / rear_radar）
uint32 meas_count              # 循环计数 0~65535（0x60A）
RadarTarget[] targets          # 本帧目标列表（按径向距离由近及远）
uint32 target_count            # 本帧目标数量（与 targets 长度一致，便于调试）
