// =============================================================================
// nmea_core.hpp — YXT-982V7 RTK 板卡 NMEA-0183 解析纯逻辑核心（L2-HAL）
// -----------------------------------------------------------------------------
// 分层接口裁决 D6：本文件纯 C++、不 include rclcpp，所有切行/checksum/字段换算
// 逻辑可独立 gtest 直测。ROS 壳只负责串口收发与 topic 发布，见 rtk_node.cpp。
//
// 职责：
//   - 跨字节流切出完整 NMEA 句子（\n 结尾、以 $ 起始）
//   - 校验 $...*HH 的 XOR checksum
//   - 解析 GGA / RMC / HDT 三类语句 → 结构化 RtkFix / RmcMotion / RtkHeading
//   - 度分(ddmm.mmmm) → 十进制度(dd.dddd...) 换算
//
// 支持的语句（YXT-982V7，NMEA-0183 + Unicore*）：
//   GNGGA/GPGGA : 经纬度、定位质量(0/1/2/4/5)、卫星数、HDOP、高程、差分龄期、基站ID
//   GNRMC/GPRMC : UTC 时间、有效标志、速度(节)、航迹向
//   GPHDT/GBHDT : 双天线真航向(度，正北 0)
// =============================================================================
#ifndef DRIVER_RTK_NMEA_CORE_HPP_
#define DRIVER_RTK_NMEA_CORE_HPP_

#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

namespace driver_rtk {
namespace core {

namespace {
inline uint8_t HexToNibble(char c) {
  if (c >= '0' && c <= '9') return static_cast<uint8_t>(c - '0');
  if (c >= 'A' && c <= 'F') return static_cast<uint8_t>(c - 'A' + 10);
  if (c >= 'a' && c <= 'f') return static_cast<uint8_t>(c - 'a' + 10);
  return 0xFF;
}
}  // namespace

// ---- 定位质量（GGA quality 字段）----
enum class FixQuality : uint8_t {
  kInvalid = 0,      // 0 = 无效
  kSingle = 1,       // 1 = 单点定位
  kDgps = 2,         // 2 = DGPS 差分
  kRtkFloat = 5,    // 5 = RTK 浮点解
  kRtkFixed = 4,    // 4 = RTK 固定解
  kUnknown = 0xFF,
};

// ---- GGA 解析结果 ----
struct RtkFix {
  bool valid = false;              // checksum 通过且字段齐全
  double latitude_deg = 0.0;      // 十进制度
  double longitude_deg = 0.0;
  float altitude_m = 0.0;
  FixQuality quality = FixQuality::kInvalid;
  uint8_t satellites = 0;
  float hdop = 0.0;
  float diff_age_sec = 0.0f;     // 无差分 → 0
  uint16_t base_station_id = 0;
};

// ---- RMC 运动解析结果 ----
struct RmcMotion {
  bool valid = false;
  bool active = false;             // A=有效 / V=警告
  float speed_mps = 0.0f;         // 节 → m/s（1 节 = 0.514444 m/s）
  float course_deg = 0.0f;         // 航迹向，正北 0
};

// ---- HDT 双天线真航向 ----
struct RtkHeading {
  bool valid = false;
  float heading_deg = 0.0f;        // 真航向，正北 0
};

// ---- 句子切分器：把串口字节流喂进来，吐出一条条完整句子（不含 \r\n）----
class NmeaLineBuffer {
 public:
  // 追加原始字节；返回本次补全的完整句子（可能多条）
  std::vector<std::string> Feed(const char* data, std::size_t len) {
    std::vector<std::string> lines;
    for (std::size_t i = 0; i < len; ++i) {
      const char c = data[i];
      if (c == '\n') {
        if (!buf_.empty()) {
          // 去掉结尾可能的 '\r'
          if (buf_.back() == '\r') buf_.pop_back();
          if (!buf_.empty() && buf_.front() == '$') {
            lines.push_back(buf_);
          }
          buf_.clear();
        }
      } else if (c == '$') {
        buf_.clear();
        buf_.push_back('$');
      } else if (!buf_.empty()) {
        buf_.push_back(c);
      }
      // 其它（无 $ 前的噪声）直接丢弃
    }
    return lines;
  }

 private:
  std::string buf_;
};

// ---- 句子 XOR checksum 校验：'$' 与 '*' 之间所有字符逐字节 XOR，应等于 '*HH' ----
// 返回 true 表示 checksum 通过；sentence 形如 "$GNGGA,...*4F"
inline bool VerifyChecksum(const std::string& sentence) {
  const std::size_t star = sentence.find('*');
  // 需要 '*' 后紧跟 2 个 hex 字符：即 star+2 < size
  if (star == std::string::npos || star + 2 >= sentence.size()) return false;
  uint8_t x = 0;
  for (std::size_t i = 1; i < star; ++i) x ^= static_cast<uint8_t>(sentence[i]);
  const uint8_t hi = HexToNibble(sentence[star + 1]);
  const uint8_t lo = HexToNibble(sentence[star + 2]);
  if (hi == 0xFF || lo == 0xFF) return false;
  return x == static_cast<uint8_t>((hi << 4) | lo);
}

// ---- 把 "$xxx" 或 "$gnxxx" 的语句头转成大写关键词（GNGGA/GPGGA/...）----
inline std::string SentenceKey(const std::string& sentence) {
  // 去掉 talker 前缀（GN/GP/GB/GA/GL/BD），保留 GGA/RMC/HDT
  const std::size_t comma = sentence.find(',');
  if (comma == std::string::npos) return "";
  std::string head = sentence.substr(1, comma - 1);  // 去掉 $
  // 去掉 2 字符 talker（如 GP/GN/GB/GA/GL/BD）
  if (head.size() > 3) head = head.substr(head.size() - 3);
  return head;
}

// ---- 度分 → 十进制度：ddmm.mmmm → dd + mm.mmmm/60 ----
// latitude 例 "3110.1234" → 31°10.1234' = 31.168723°
inline double DmmToDeg(const std::string& dmm, const std::string& hemi) {
  if (dmm.empty()) return 0.0;
  const double v = std::stod(dmm);
  double deg = 0.0, min = 0.0;
  if (hemi == "N" || hemi == "S") {
    // 纬度：2 位度
    deg = std::floor(v / 100.0);
    min = v - deg * 100.0;
  } else {
    // 经度：3 位度
    deg = std::floor(v / 100.0);
    min = v - deg * 100.0;
  }
  double out = deg + min / 60.0;
  if (hemi == "S" || hemi == "W") out = -out;
  return out;
}

// ---- 字段切分：按 ',' 拆分，返回第 idx 个字段（越界返回空串）----
inline std::string Field(const std::string& sentence, int idx) {
  int cur = 0;
  std::size_t start = 0;
  while (true) {
    std::size_t end = sentence.find(',', start);
    if (cur == idx) {
      if (end == std::string::npos) return sentence.substr(start);
      return sentence.substr(start, end - start);
    }
    if (end == std::string::npos) return "";
    start = end + 1;
    ++cur;
  }
}

// 安全浮点转换：空/非法返回 def
inline float ToFloat(const std::string& s, float def = 0.0f) {
  if (s.empty()) return def;
  try { return std::stof(s); } catch (...) { return def; }
}
inline double ToDouble(const std::string& s, double def = 0.0) {
  if (s.empty()) return def;
  try { return std::stod(s); } catch (...) { return def; }
}
inline uint8_t ToU8(const std::string& s, uint8_t def = 0) {
  if (s.empty()) return def;
  try { return static_cast<uint8_t>(std::stoi(s)); } catch (...) { return def; }
}
inline uint16_t ToU16(const std::string& s, uint16_t def = 0) {
  if (s.empty()) return def;
  try { return static_cast<uint16_t>(std::stoi(s)); } catch (...) { return def; }
}

// ---- 解析 GGA（校验通过后调用）----
// $GNGGA,hhmmss.ss,llll.ll,a,yyyyy.yy,a,q,nn,h.h,a.a,M,g.g,M,age,refid*HH
inline RtkFix ParseGga(const std::string& s) {
  RtkFix f;
  // 字段索引：0=$GxGGA 1=utc 2=lat 3=N/S 4=lon 5=E/W 6=quality
  //          7=sat 8=hdop 9=alt 10=M 11=geoid 12=M 13=diffAge 14=refid
  const std::string lat = Field(s, 2);
  const std::string ns = Field(s, 3);
  const std::string lon = Field(s, 4);
  const std::string ew = Field(s, 5);
  if (lat.empty() || lon.empty()) return f;

  f.latitude_deg = DmmToDeg(lat, ns);
  f.longitude_deg = DmmToDeg(lon, ew);
  f.altitude_m = ToFloat(Field(s, 9));
  const uint8_t q = ToU8(Field(s, 6), 0);
  switch (q) {
    case 1: f.quality = FixQuality::kSingle; break;
    case 2: f.quality = FixQuality::kDgps; break;
    case 4: f.quality = FixQuality::kRtkFixed; break;
    case 5: f.quality = FixQuality::kRtkFloat; break;
    default: f.quality = FixQuality::kInvalid; break;
  }
  f.satellites = ToU8(Field(s, 7));
  f.hdop = ToFloat(Field(s, 8));
  f.diff_age_sec = ToFloat(Field(s, 13));
  f.base_station_id = ToU16(Field(s, 14));
  f.valid = true;
  return f;
}

// ---- 解析 RMC ----
// $GNRMC,hhmmss.ss,A,llll.ll,a,yyyyy.yy,a,spd.cog,date*HH
inline RmcMotion ParseRmc(const std::string& s) {
  RmcMotion m;
  // 1=utc 2=status(A/V) 3=lat 4=ns 5=lon 6=ew 7=speed(knots) 8=cog
  const std::string status = Field(s, 2);
  m.active = (status == "A");
  const float knots = ToFloat(Field(s, 7));
  m.speed_mps = knots * 0.514444f;   // 节 → m/s
  m.course_deg = ToFloat(Field(s, 8));
  m.valid = true;
  return m;
}

// ---- 解析航向（HDT / THS 兼容）----
//   HDT: $GPHDT,ttt.t,T*HH        （field1=heading, field2='T'）
//   THS: $GBTHS,heading,status*HH （field1=heading, field2=A=有效/V=无效）
inline RtkHeading ParseHdt(const std::string& s) {
  RtkHeading h;
  const std::string hdg = Field(s, 1);
  if (hdg.empty()) return h;            // 无航向数据（未定位）→ invalid
  // THS 的 field2 为状态：V → 无效；HDT 的 field2 恒为 'T'，不受影响
  const std::string st = Field(s, 2);
  if (st == "V") return h;
  h.heading_deg = ToFloat(hdg);
  h.valid = true;
  return h;
}

// ---- 顶层分发：喂入一条完整且 checksum 已校验的句子，返回其类型 ----
// 由调用方决定是否更新对应成员。这里仅做路由判断，不存状态。
// 注意：真机 YXT-982V7 航向语句为 $GBTHS（True Heading + Status），
//       去 talker 后是 "THS"，不是 "HDT"；两者都要认（不同板卡固件叫法不一）。
enum class SentenceType { kGga, kRmc, kHdt, kOther };
inline SentenceType RouteType(const std::string& sentence) {
  const std::string key = SentenceKey(sentence);
  if (key == "GGA") return SentenceType::kGga;
  if (key == "RMC") return SentenceType::kRmc;
  if (key == "HDT" || key == "THS") return SentenceType::kHdt;
  return SentenceType::kOther;
}

}  // namespace core
}  // namespace driver_rtk

#endif  // DRIVER_RTK_NMEA_CORE_HPP_
