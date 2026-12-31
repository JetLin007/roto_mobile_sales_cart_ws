# RTK 定位定向板卡（YXT-982V7）状态帧
# 承载 /rtk/fix(NavSatFix) 与 /rtk/heading(Imu) 装不下的 RTK 质量/辅助信息。
# fix_quality 取值对应 NMEA GGA 的 fix quality 字段：
#   0 = 无效
#   1 = 单点定位（GPS）
#   2 = DGPS 差分
#   4 = RTK Fixed（固定解，厘米级）
#   5 = RTK Float（浮点解，分米级）
std_msgs/Header header
uint8 fix_quality          # 见上枚举
uint8 satellites           # 参与定位卫星数（GGA）
float32 hdop               # 水平精度因子
float32 diff_age_sec       # 差分龄期（秒，GGA age 字段；无差分为 0）
uint16 base_station_id     # 基站 ID（GGA 字段）
bool solution_ok           # fix_quality ∈ {1,2,4,5} 时为 true
