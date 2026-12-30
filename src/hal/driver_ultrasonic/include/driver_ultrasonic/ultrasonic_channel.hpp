#ifndef DRIVER_ULTRASONIC_CHANNEL_HPP_
#define DRIVER_ULTRASONIC_CHANNEL_HPP_

#include <cstdint>
#include <string>
#include <unordered_map>
#include <vector>

namespace driver_ultrasonic {

// ============================================================================
// 超声波阵列通道定义（10 通道，3 个独立 485 口）
// ----------------------------------------------------------------------------
// 拓扑（2026-12-30 确认）：
//   前组 A05（/dev/cart_485_us_front）：4 探头扇形朝前，Modbus-RTU 9600 slave=1
//   后组 A05（/dev/cart_485_us_back） ：4 探头扇形朝后，Modbus-RTU 9600 slave=1
//   左右 E08（/dev/cart_485_us_side） ：接口1=左 A24A，接口2=右 A24A，Modbus-RTU 9600 slave=1
//
// 帧率（选项 A）：
//   前后组 A05 读满 4 探头 ≈400ms/轮 → 2Hz（poll_period_ms=500）
//   左右 E08 读 2 接口 ≈165ms/轮 → 4Hz（poll_period_ms=250）
//
// A05 寄存器：0x0106~0x0109 = 探头1~4，连续读一次拿全 4 个值（固件内部分时触发）
// E08 寄存器：0x0106=接口1, 0x0107=接口2，连续读 2 个（同时触发 2 接口，左右方向相反不串扰）
// ============================================================================

// 通道状态机枚举
enum class UsChannelState : uint8_t {
  IDLE,            // 空闲，等待 poll_period 到期
  SEND_REQUEST,    // 已组装 Modbus 读帧，待写入串口
  WAIT_RESPONSE,   // 已发帧，等待从机应答
  DONE,            // 收到完整帧 + CRC 校验通过
  TIMEOUT,         // response_timeout_ms 内无完整应答
  FAULT_OFFLINE,   // 连续失败达阈值，通道离线
};

// 单探头映射配置
struct UsProbeMap {
  std::string probe_id;      // "ul_f_1" ... "ul_r"
  uint16_t    reg_offset;    // 相对 read_reg_start 的偏移（0~3）
  std::string frame_id;      // "us_front_1" ... "us_right"
  float       yaw_deg;       // 相对 base_link 正北的朝向角（标定值）
};

// 通道静态配置（来自 YAML / launch parameters）
struct UsChannelConfig {
  std::string name;           // "us_front" / "us_back" / "us_side"
  std::string serial_port;    // "/dev/cart_485_us_front"
  int     baudrate;           // 9600
  uint8_t slave_addr;         // 0x01
  uint16_t read_reg_start;    // 0x0106
  uint16_t read_count;        // 4 (前后) / 2 (左右)
  std::vector<UsProbeMap> probes;
  float range_min_m;
  float range_max_m;
  int   poll_period_ms;       // 500 (前后) / 250 (左右)
};

// 通道运行时上下文（状态机实例）
struct UsChannelCtx {
  UsChannelState state{UsChannelState::IDLE};

  // 时序（steady_clock 毫秒）
  int64_t poll_deadline_ms{0};   // 下次发起读取的时刻
  int64_t send_time_ms{0};      // SEND_REQUEST 时刻
  int64_t last_done_ms{0};      // 最近一次 DONE 时刻

  // 故障计数
  uint8_t consecutive_failures{0};
  uint8_t offline_recover_count{0};

  // 最近测量结果（probe_id → 米，NaN=无效）
  std::unordered_map<std::string, float> latest_range_m;
  bool online{true};
};

}  // namespace driver_ultrasonic

#endif  // DRIVER_ULTRASONIC_CHANNEL_HPP_
