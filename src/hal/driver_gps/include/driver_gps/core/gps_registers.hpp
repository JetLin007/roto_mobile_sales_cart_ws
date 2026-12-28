#ifndef DRIVER_GPS_CORE_GPS_REGISTERS_HPP_
#define DRIVER_GPS_CORE_GPS_REGISTERS_HPP_

// ============================================================================
// ZL-GPS-012 GPS/北斗定位模块 Modbus-RTU 寄存器映射（十进制保持寄存器）
// 与 Python 参考测试代码 gps_module.py 完全对齐。
// ============================================================================

#include <cstdint>

namespace driver_gps {
namespace core {

// 串口/从站默认值（真机实测：从站地址 1，波特率寄存器 2 -> 9600）
constexpr uint8_t kDefaultSlaveId = 1;
constexpr uint32_t kDefaultBaudrate = 9600;

// ---- 配置类寄存器（驱动仅读数据，配置类保留常量便于后续工具复用）----
constexpr uint16_t REG_PARAM_SAVE = 100;   // 写 1 生效
constexpr uint16_t REG_DEVICE_ADDR = 102;  // 0-254
constexpr uint16_t REG_BAUDRATE = 107;     // 编码见 BAUDRATE_MAP
constexpr uint16_t REG_DATABITS = 108;     // 0=7, 1=8
constexpr uint16_t REG_STOPBITS = 109;     // 0=1, 1=2
constexpr uint16_t REG_PARITY = 110;       // 0=N, 1=E, 2=O

// ---- 数据类寄存器（只读）----
constexpr uint16_t REG_LAT = 150;          // Float 纬度 (度, ABCD)
constexpr uint16_t REG_LON = 152;          // Float 经度 (度, ABCD)
constexpr uint16_t REG_ALT = 154;          // Float 海拔高度 (米)
constexpr uint16_t REG_SPD = 156;          // Float 速度 (节)
constexpr uint16_t REG_FIX = 158;          // Short 定位状态 0=无定位 1=定位
constexpr uint16_t REG_SV = 159;           // Short 可视卫星数
constexpr uint16_t REG_SU = 160;           // Short 使用卫星数
constexpr uint16_t REG_HOUR = 161;         // Short GMT 时
constexpr uint16_t REG_MIN = 162;          // Short 分
constexpr uint16_t REG_SEC = 163;          // Short 秒
constexpr uint16_t REG_DAY = 164;          // Short 日
constexpr uint16_t REG_MON = 165;          // Short 月
constexpr uint16_t REG_YEAR = 166;         // Short 年（22=2022）
constexpr uint16_t REG_POS_MODE = 167;     // Short 0/1=未定位 2=2D 3=3D
constexpr uint16_t REG_UTC_TS = 168;       // Long UTC 时间戳
constexpr uint16_t REG_LOCAL_TS = 170;     // Long 本地时间戳
constexpr uint16_t REG_HEADING = 172;      // Float 航向角
constexpr uint16_t REG_LAT_D = 174;        // Double 纬度 (度)
constexpr uint16_t REG_LON_D = 178;        // Double 经度 (度)

// 单次读取块长度（与 Python GpsModule.read_all 一致）
constexpr uint16_t kBlock1Count = 18;  // 150..167
constexpr uint16_t kBlock2Count = 4;   // 168..171
constexpr uint16_t kHeadingCount = 2;  // 172..173
constexpr uint16_t kDoubleCount = 4;   // 174..177 / 178..181

}  // namespace core
}  // namespace driver_gps

#endif  // DRIVER_GPS_CORE_GPS_REGISTERS_HPP_
