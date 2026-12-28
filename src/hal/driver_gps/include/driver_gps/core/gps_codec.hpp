#ifndef DRIVER_GPS_CORE_GPS_CODEC_HPP_
#define DRIVER_GPS_CORE_GPS_CODEC_HPP_

// ============================================================================
// ZL-GPS-012 寄存器块解码（纯 C++，无 ROS 依赖）
// 输入为 FC03 读回的 5 组寄存器块，输出 GpsSample 快照。
// ============================================================================

#include <cstdint>
#include <vector>

namespace driver_gps {
namespace core {

struct GpsSample {
  bool valid = false;
  float latitude = 0.0f;         // deg（优先 Double 寄存器，回退 Float）
  float longitude = 0.0f;        // deg
  float altitude_m = 0.0f;       // m
  float speed_knots = 0.0f;      // 节
  float speed_mps = 0.0f;        // m/s
  float heading_deg = 0.0f;      // 0~360
  uint16_t fix = 0;              // 0=无定位 1=定位
  uint16_t visible_sats = 0;     // 可视卫星数
  uint16_t used_sats = 0;        // 使用卫星数
  uint16_t position_mode = 0;    // 0/1=未定位 2=2D 3=3D
  uint16_t hour = 0;
  uint16_t minute = 0;
  uint16_t second = 0;
  uint16_t day = 0;
  uint16_t month = 0;
  uint16_t year = 0;
  uint32_t utc_timestamp = 0;
  uint32_t local_timestamp = 0;
  double latitude_double = 0.0;
  double longitude_double = 0.0;
};

constexpr float kKnotsToMps = 0.514444f;

// 大端寄存器解析（ABCD 字节序）
float regs_to_float_be(const uint16_t * regs);
double regs_to_double_be(const uint16_t * regs);
uint32_t regs_to_uint32_be(const uint16_t * regs);

// 解码 5 组寄存器块；尺寸不足或解码失败返回 false（out 不修改）。
bool decode_sample(const std::vector<uint16_t> & block1,      // 150..167 (18)
                   const std::vector<uint16_t> & block2,      // 168..171 (4)
                   const std::vector<uint16_t> & heading,     // 172..173 (2)
                   const std::vector<uint16_t> & lat_double,  // 174..177 (4)
                   const std::vector<uint16_t> & lon_double,  // 178..181 (4)
                   GpsSample & out);

}  // namespace core
}  // namespace driver_gps

#endif  // DRIVER_GPS_CORE_GPS_CODEC_HPP_
