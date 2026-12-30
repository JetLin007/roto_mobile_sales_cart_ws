#ifndef DRIVER_RADAR_RADAR_CORE_HPP_
#define DRIVER_RADAR_RADAR_CORE_HPP_

#include <array>
#include <cstdint>
#include <vector>

// =============================================================================
// RadarCore：SR71/AFM711 毫米波雷达 COM 帧的纯逻辑解析（D6 合规：不 include rclcpp）
// -----------------------------------------------------------------------------
// COM 帧格式（协议 2.②）：AA AA [帧ID_H 帧ID_L] [数据 8 字节] 55 55
//   - 帧ID 0x60A：目标列表头（含目标数量 NofObjects + 循环计数 MeasCount）
//   - 帧ID 0x60B：单目标基本信息（位置+速度+RCS，按 bit 位域布局，表8）
//
// 位域解析（little-endian 8 字节 → 64bit）：
//   Objects_ID   start 0  len 8
//   DistLong     start 19 len 13 offset -500 res 0.1 m
//   DistLat      start 24 len 11 offset -102.3 res 0.1 m
//   VrelLong     start 46 len 10 offset -128 res 0.25 m/s
//   DynProp      start 48 len 3
//   VrelLat      start 53 len 9 offset -64 res 0.25 m/s
//   RCS          start 56 len 8 offset -64 res 0.5 dBm²
//
// 明确不做：串口收发、ROS 发布（node 壳负责）。
// =============================================================================
namespace driver_radar {
namespace core {

// 帧类型
constexpr uint16_t FRAME_ID_STATUS = 0x201;
constexpr uint16_t FRAME_ID_TARGET_LIST = 0x60A;
constexpr uint16_t FRAME_ID_TARGET = 0x60B;
constexpr uint16_t FRAME_ID_HEARTBEAT = 0x700;

// 解析后的单目标
struct RadarTargetOut {
  uint8_t target_id{0};
  float dist_long_m{0.0f};
  float dist_lat_m{0.0f};
  float vrel_long_mps{0.0f};
  float vrel_lat_mps{0.0f};
  float rcs_db{0.0f};
  uint8_t dyn_prop{0};
};

// 从 8 字节数据按 little-endian 拼成 64bit
inline uint64_t le64(const uint8_t* d) {
  uint64_t v = 0;
  for (int i = 0; i < 8; ++i) v |= static_cast<uint64_t>(d[i]) << (8 * i);
  return v;
}

// 按 bit 偏移提取无符号整数
inline uint64_t bits(uint64_t v, int start, int len) {
  uint64_t mask = (len == 64) ? ~0ULL : ((1ULL << len) - 1);
  return (v >> start) & mask;
}

// 解析 0x60B 单目标 8 字节数据
inline RadarTargetOut parse_target(const uint8_t* d) {
  uint64_t v = le64(d);
  RadarTargetOut o;
  o.target_id = static_cast<uint8_t>(bits(v, 0, 8));
  // 物理值 = raw * res + offset
  o.dist_long_m = static_cast<float>(bits(v, 19, 13)) * 0.1f - 500.0f;
  o.dist_lat_m = static_cast<float>(bits(v, 24, 11)) * 0.1f - 102.3f;
  o.vrel_long_mps = static_cast<float>(bits(v, 46, 10)) * 0.25f - 128.0f;
  o.dyn_prop = static_cast<uint8_t>(bits(v, 48, 3));
  o.vrel_lat_mps = static_cast<float>(bits(v, 53, 9)) * 0.25f - 64.0f;
  o.rcs_db = static_cast<float>(bits(v, 56, 8)) * 0.5f - 64.0f;
  return o;
}

// 解析 0x60A 目标列表头：返回 (目标数量, 循环计数)
inline void parse_list_header(const uint8_t* d, uint8_t& num_objects,
                              uint16_t& meas_count) {
  uint64_t v = le64(d);
  num_objects = static_cast<uint8_t>(bits(v, 0, 8));
  meas_count = static_cast<uint16_t>(bits(v, 16, 16));
}

// 帧边界检测：判断 buf 中是否包含一个完整 COM 帧（AA AA ... 55 55）
// 返回完整帧长度（含头尾）；0 表示当前 buf 不足一个完整帧
inline size_t find_frame_len(const uint8_t* buf, size_t len) {
  // COM 帧总长 = 2(头) + 2(帧ID) + 8(数据) + 2(尾) = 14
  constexpr size_t FRAME_TOTAL = 14;
  if (len < FRAME_TOTAL) return 0;
  if (buf[0] == 0xAA && buf[1] == 0xAA && buf[12] == 0x55 && buf[13] == 0x55) {
    return FRAME_TOTAL;
  }
  return 0;
}

// 从完整帧（已通过 find_frame_len）提取帧ID 与数据指针
inline uint16_t frame_id_of(const uint8_t* frame) {
  // 帧ID 在 字节2-3，little-endian
  return static_cast<uint16_t>(frame[2]) | (static_cast<uint16_t>(frame[3]) << 8);
}
inline const uint8_t* frame_data_of(const uint8_t* frame) {
  return frame + 4;  // 数据从字节4开始
}

}  // namespace core
}  // namespace driver_radar

#endif  // DRIVER_RADAR_RADAR_CORE_HPP_
