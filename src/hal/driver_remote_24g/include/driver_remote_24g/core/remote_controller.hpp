#ifndef DRIVER_REMOTE_24G_CORE_REMOTE_CONTROLLER_HPP_
#define DRIVER_REMOTE_24G_CORE_REMOTE_CONTROLLER_HPP_

#include <cstdint>
#include <string>
#include <vector>

namespace driver_remote_24g {

// ============================================================================
// 2.4G 遥控安全映射器（纯 C++，D6 合规，可独立单测）
//
// 职责（架构 v1.2 §4.4 / §6.2，协议 v1.3 §2.2.4）：
//   1. 寄存器位 → 按键状态解析
//   2. 方向键 → (linear_x, angular_z)，加速/减速键边沿换档
//   3. 安全联锁（任一触发 → enable=false 停车，速度置零）：
//        - 急停键拍下
//        - 通讯丢失（comm_ok=0 / 读失败 / 超过 comm_timeout_ms 无新帧）
//        - 心跳计数器失速（超过 hb_stall_ms 不变化）
//   4. 速度限幅：linear_x ∈ [-1.39, 1.39]，angular_z 限幅
//
// 不碰串口、不碰 rclcpp；时间由外部注入 now_ms（与 chassis_controller 同约定）。
// 输出 CmdVel 的 source 由 ROS 壳填 SRC_RC；本层只产出速度与使能。
// ============================================================================

// 解析后的按键状态（hw 层从寄存器填充，或单测直接构造）
struct RemoteKeys {
  bool estop = false;
  bool up = false;
  bool down = false;
  bool left = false;
  bool right = false;
  bool speed_up = false;
  bool speed_down = false;
  bool start = false;
  bool door_a = false;
  bool door_b = false;
  bool door_c = false;
  bool door_d = false;
  bool spare_1 = false;  // W2 bit3 备用1（驻车按钮）
  bool comm_ok = false;
  uint8_t heartbeat_raw = 0;  // 低 7 位心跳计数器（每 100ms 自加 1）
};

// 从 3 个寄存器值解析按键（纯函数）
RemoteKeys parse_keys(uint16_t word1, uint16_t word2, uint16_t word3);

// 一个速度档位：(线速度上限 m/s, 角速度上限 rad/s)
struct Gear {
  float linear = 0.0f;
  float angular = 0.0f;
};

struct RemoteControllerConfig {
  float max_linear = 1.39f;        // 协议 v1.3 §2.2.4 硬限幅
  float max_angular = 1.5708f;     // ~90°/s
  int64_t comm_timeout_ms = 500;   // 无新帧 → 停车
  int64_t hb_stall_ms = 1000;      // 心跳不变化 → 视为信号丢失
  int default_gear = 1;
  std::vector<Gear> gears = {
      {0.30f, 0.60f},   // 0: 低速
      {0.70f, 1.00f},   // 1: 中速（默认）
      {1.20f, 1.40f},   // 2: 高速
      {1.39f, 1.57f},   // 3: 极速（协议上限）
  };
};

class RemoteController {
 public:
  // 驻车按键事件（边沿触发）：备用1 → 驻车，START → 解除驻车
  enum class ParkingCmd : uint8_t {
    NONE = 0,
    ENGAGE = 1,
    RELEASE = 2,
  };

  struct Decision {
    float linear_x = 0.0f;
    float angular_z = 0.0f;
    bool enable = false;        // false=停车（仲裁层据此发 enable=false）
    bool estop_active = false;  // 急停键被拍下
    bool comm_ok = false;       // 本次通讯是否健康
    int gear = 1;
    bool gear_changed = false;  // 本周期是否换档（用于日志/状态广播）
    ParkingCmd parking_cmd = ParkingCmd::NONE;  // 本周期驻车/解除驻车按键事件
    uint8_t door_events = 0;    // 门键边沿事件位图：bit0=A(通道1)..bit3=D(通道4)
    std::string reason;         // 停车/急停原因（空=正常行驶）
  };

  explicit RemoteController(RemoteControllerConfig cfg = {});

  // 每周期调用：keys 为本次读到的按键；read_ok 表示本次 Modbus 读是否成功
  Decision tick(int64_t now_ms, const RemoteKeys &keys, bool read_ok);

  // 复位到初始状态（重新上电/急停释放后调用）
  void reset();

  int gear() const { return gear_; }
  const RemoteControllerConfig &config() const { return cfg_; }

 private:
  RemoteControllerConfig cfg_;
  int gear_;
  bool prev_speed_up_ = false;
  bool prev_speed_down_ = false;
  bool prev_spare_1_ = false;  // 备用1（驻车）边沿检测
  bool prev_start_ = false;    // START（解除驻车）边沿检测
  bool prev_door_[4] = {false, false, false, false};  // A/B/C/D 门键边沿检测

  // 健康追踪
  int64_t last_ok_ms_ = -1;            // 最近一次成功读取时间
  uint8_t last_hb_raw_ = 0xFF;         // 哨兵：与合法值 0~127 都不同，强制首帧变化
  int64_t last_hb_change_ms_ = -1;     // 心跳最近一次变化时间

  int clamp_gear(int g) const;
};

}  // namespace driver_remote_24g

#endif  // DRIVER_REMOTE_24G_CORE_REMOTE_CONTROLLER_HPP_
