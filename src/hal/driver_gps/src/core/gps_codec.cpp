#include "driver_gps/core/gps_codec.hpp"

#include <cmath>
#include <cstring>

namespace driver_gps {
namespace core {

namespace {

float bits_to_float(uint32_t bits) {
  float v = 0.0f;
  std::memcpy(&v, &bits, sizeof(v));
  return v;
}

double bits_to_double(uint64_t bits) {
  double v = 0.0;
  std::memcpy(&v, &bits, sizeof(v));
  return v;
}

bool in_lat_range(double v) {
  return std::isfinite(v) && v >= -90.0 && v <= 90.0;
}

bool in_lon_range(double v) {
  return std::isfinite(v) && v >= -180.0 && v <= 180.0;
}

// Double 寄存器优先（精度更高）；若为 0/非法值（模块未填该扩展块）回退 Float
double pick_coord(double d, float f, bool is_lat) {
  const bool d_ok = is_lat ? in_lat_range(d) : in_lon_range(d);
  const bool f_ok = is_lat ? in_lat_range(static_cast<double>(f))
                           : in_lon_range(static_cast<double>(f));
  if (d_ok && d != 0.0) return d;
  if (f_ok) return static_cast<double>(f);
  if (d_ok) return d;
  return 0.0;
}

}  // namespace

float regs_to_float_be(const uint16_t * regs) {
  const uint32_t bits = (static_cast<uint32_t>(regs[0]) << 16) |
                        static_cast<uint32_t>(regs[1]);
  return bits_to_float(bits);
}

double regs_to_double_be(const uint16_t * regs) {
  const uint64_t bits = (static_cast<uint64_t>(regs[0]) << 48) |
                        (static_cast<uint64_t>(regs[1]) << 32) |
                        (static_cast<uint64_t>(regs[2]) << 16) |
                        static_cast<uint64_t>(regs[3]);
  return bits_to_double(bits);
}

uint32_t regs_to_uint32_be(const uint16_t * regs) {
  return (static_cast<uint32_t>(regs[0]) << 16) |
         static_cast<uint32_t>(regs[1]);
}

bool decode_sample(const std::vector<uint16_t> & block1,
                   const std::vector<uint16_t> & block2,
                   const std::vector<uint16_t> & heading,
                   const std::vector<uint16_t> & lat_double,
                   const std::vector<uint16_t> & lon_double,
                   GpsSample & out) {
  if (block1.size() < 18 || block2.size() < 4 || heading.size() < 2 ||
      lat_double.size() < 4 || lon_double.size() < 4) {
    return false;
  }

  GpsSample s;
  const float lat_f = regs_to_float_be(block1.data() + 0);
  const float lon_f = regs_to_float_be(block1.data() + 2);
  const float alt_f = regs_to_float_be(block1.data() + 4);
  const float spd_f = regs_to_float_be(block1.data() + 6);

  s.fix = block1[8];
  s.visible_sats = block1[9];
  s.used_sats = block1[10];
  s.hour = block1[11];
  s.minute = block1[12];
  s.second = block1[13];
  s.day = block1[14];
  s.month = block1[15];
  s.year = block1[16];
  s.position_mode = block1[17];

  s.utc_timestamp = regs_to_uint32_be(block2.data());
  s.local_timestamp = regs_to_uint32_be(block2.data() + 2);

  s.heading_deg = regs_to_float_be(heading.data());
  s.latitude_double = regs_to_double_be(lat_double.data());
  s.longitude_double = regs_to_double_be(lon_double.data());

  const double lat = pick_coord(s.latitude_double, lat_f, true);
  const double lon = pick_coord(s.longitude_double, lon_f, false);
  s.latitude = static_cast<float>(lat);
  s.longitude = static_cast<float>(lon);
  s.altitude_m = std::isfinite(alt_f) ? alt_f : 0.0f;
  s.speed_knots = std::isfinite(spd_f) ? spd_f : 0.0f;
  s.speed_mps = s.speed_knots * kKnotsToMps;
  if (!std::isfinite(s.heading_deg)) {
    s.heading_deg = 0.0f;
  } else {
    float h = std::fmod(s.heading_deg, 360.0f);
    if (h < 0.0f) h += 360.0f;
    s.heading_deg = h;
  }

  // 定位有效判据：定位状态或定位模式任一表明已定位，且经纬度在合法范围
  const bool fix_ok = (s.fix == 1) || (s.position_mode >= 2);
  s.valid = fix_ok && in_lat_range(lat) && in_lon_range(lon);
  out = s;
  return true;
}

}  // namespace core
}  // namespace driver_gps
