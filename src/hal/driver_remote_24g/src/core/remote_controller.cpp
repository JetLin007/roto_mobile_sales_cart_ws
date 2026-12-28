// ============================================================================
// 2.4G 遥控安全映射器实现（纯 C++，无 rclcpp，D6 合规）
// ============================================================================

#include "driver_remote_24g/core/remote_controller.hpp"

#include <algorithm>

#include "driver_remote_24g/core/remote_registers.hpp"

namespace driver_remote_24g {

RemoteKeys parse_keys(uint16_t w1, uint16_t w2, uint16_t w3) {
  RemoteKeys k;
  k.estop      = (w1 & BIT_ESTOP) != 0;
  k.up         = (w1 & BIT_UP) != 0;
  k.down       = (w1 & BIT_DOWN) != 0;
  k.left       = (w1 & BIT_LEFT) != 0;
  k.right      = (w1 & BIT_RIGHT) != 0;
  k.speed_up   = (w1 & BIT_SPEED_UP) != 0;
  k.speed_down = (w1 & BIT_SPEED_DN) != 0;
  k.door_a     = (w1 & BIT_DOOR_A) != 0;
  k.heartbeat_raw = static_cast<uint8_t>(w1 & MASK_HEARTBEAT);
  k.comm_ok    = (w1 & BIT_COMM_OK) != 0;

  k.door_b = (w2 & BIT_DOOR_B) != 0;
  k.door_c = (w2 & BIT_DOOR_C) != 0;
  k.door_d = (w2 & BIT_DOOR_D) != 0;
  k.spare_1 = (w2 & BIT_SPARE_1) != 0;

  k.start = (w3 & BIT_START) != 0;
  return k;
}

RemoteController::RemoteController(RemoteControllerConfig cfg) : cfg_(cfg) {
  gear_ = clamp_gear(cfg_.default_gear);
  if (cfg_.gears.empty()) {
    cfg_.gears.push_back({0.30f, 0.60f});
    gear_ = 0;
  }
}

int RemoteController::clamp_gear(int g) const {
  if (cfg_.gears.empty()) return 0;
  return std::max(0, std::min(static_cast<int>(cfg_.gears.size()) - 1, g));
}

void RemoteController::reset() {
  gear_ = clamp_gear(cfg_.default_gear);
  prev_speed_up_ = false;
  prev_speed_down_ = false;
  prev_spare_1_ = false;
  prev_start_ = false;
  for (bool & d : prev_door_) d = false;
  last_ok_ms_ = -1;
  last_hb_raw_ = 0xFF;
  last_hb_change_ms_ = -1;
}

RemoteController::Decision RemoteController::tick(int64_t now_ms,
                                                  const RemoteKeys &keys,
                                                  bool read_ok) {
  Decision d;
  d.gear = gear_;
  d.comm_ok = read_ok && keys.comm_ok;

  // 1) 刷新健康时间戳与心跳变化（仅在通讯健康时）
  if (read_ok && keys.comm_ok) {
    last_ok_ms_ = now_ms;
    if (keys.heartbeat_raw != last_hb_raw_) {
      last_hb_raw_ = keys.heartbeat_raw;
      last_hb_change_ms_ = now_ms;
    }
  }

  // 2) 驻车按键边沿（仅通讯健康时有效）：备用1 → 驻车，START → 解除驻车
  //    同帧同时按下时驻车优先（安全侧）。
  if (d.comm_ok) {
    if (keys.spare_1 && !prev_spare_1_) {
      d.parking_cmd = ParkingCmd::ENGAGE;
    } else if (keys.start && !prev_start_) {
      d.parking_cmd = ParkingCmd::RELEASE;
    }
  }
  prev_spare_1_ = keys.spare_1;
  prev_start_ = keys.start;

  // 2.5) 门键边沿（A/B/C/D → 通道 1~4 开锁事件，仅通讯健康时有效）
  //      门锁与行驶安全解耦：急停/静止期间仍允许开门，故放在急停返回之前。
  {
    const bool doors[4] = {keys.door_a, keys.door_b, keys.door_c, keys.door_d};
    for (int i = 0; i < 4; ++i) {
      if (d.comm_ok && doors[i] && !prev_door_[i]) {
        d.door_events = static_cast<uint8_t>(d.door_events | (1u << i));
      }
      prev_door_[i] = doors[i];
    }
  }

  // 3) 急停跟随（仅通讯健康时可信；信号丢失时所有位清零，不会误触发）
  const bool estop_pressed = d.comm_ok && keys.estop;
  d.estop_active = estop_pressed;

  // 4) 安全判定：信号丢失 / 心跳失速
  bool signal_lost = !read_ok || !keys.comm_ok;
  if (last_ok_ms_ < 0 || (now_ms - last_ok_ms_) > cfg_.comm_timeout_ms) {
    signal_lost = true;
  }
  if (last_hb_change_ms_ >= 0 &&
      (now_ms - last_hb_change_ms_) > cfg_.hb_stall_ms) {
    signal_lost = true;
  }

  if (estop_pressed) {
    d.enable = false;
    d.linear_x = 0.0f;
    d.angular_z = 0.0f;
    d.reason = "estop_pressed";
    // 急停期间不换档，但同步边沿状态，避免释放瞬间误换档
    prev_speed_up_ = keys.speed_up;
    prev_speed_down_ = keys.speed_down;
    return d;
  }
  if (signal_lost) {
    d.enable = false;
    d.linear_x = 0.0f;
    d.angular_z = 0.0f;
    d.reason = !read_ok ? "read_fail"
                        : (!keys.comm_ok ? "comm_lost" : "hb_or_frame_timeout");
    prev_speed_up_ = keys.speed_up;
    prev_speed_down_ = keys.speed_down;
    return d;
  }

  // 5) 正常：加速/减速 边沿换档
  if (keys.speed_up && !prev_speed_up_) {
    const int ng = clamp_gear(gear_ + 1);
    if (ng != gear_) { gear_ = ng; d.gear_changed = true; }
  }
  if (keys.speed_down && !prev_speed_down_) {
    const int ng = clamp_gear(gear_ - 1);
    if (ng != gear_) { gear_ = ng; d.gear_changed = true; }
  }
  prev_speed_up_ = keys.speed_up;
  prev_speed_down_ = keys.speed_down;
  d.gear = gear_;

  // 6) 方向 → 速度（档位上限再受全局硬限幅约束）
  const Gear &g = cfg_.gears[gear_];
  const float lin_cap = std::min(std::abs(g.linear), std::abs(cfg_.max_linear));
  const float ang_cap = std::min(std::abs(g.angular), std::abs(cfg_.max_angular));

  float linear = 0.0f;
  if (keys.up) linear += lin_cap;
  if (keys.down) linear -= lin_cap;
  float angular = 0.0f;
  if (keys.left) angular += ang_cap;
  if (keys.right) angular -= ang_cap;

  // 全局硬限幅（协议 v1.3）
  d.linear_x = std::max(-std::abs(cfg_.max_linear),
                        std::min(std::abs(cfg_.max_linear), linear));
  d.angular_z = std::max(-std::abs(cfg_.max_angular),
                         std::min(std::abs(cfg_.max_angular), angular));
  d.enable = true;
  return d;
}

}  // namespace driver_remote_24g
