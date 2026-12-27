// ============================================================================
// 底盘安全控制器实现（纯 C++，无 rclcpp，D6 合规）
// ============================================================================

#include "driver_chassis_rs485/core/chassis_controller.hpp"

#include <algorithm>

#include "driver_chassis_rs485/core/chassis_registers.hpp"

namespace driver_chassis_rs485 {

ChassisController::ChassisController(Config cfg) : cfg_(cfg) {}

// ----------------------------------------------------------------------------
// 速度限幅
// ----------------------------------------------------------------------------
float ChassisController::clamp_linear(float v) const {
  return std::max(-cfg_.max_linear, std::min(cfg_.max_linear, v));
}
float ChassisController::clamp_angular(float v) const {
  return std::max(-cfg_.max_angular, std::min(cfg_.max_angular, v));
}

// ----------------------------------------------------------------------------
// /cmd_vel 输入
// ----------------------------------------------------------------------------
void ChassisController::on_cmd_vel(int64_t now_ms, float linear_x, float angular_z,
                                   bool enable) {
  last_cmd_ms_ = now_ms;
  // 驻车期间忽略使能指令（不解除急停锁存），tick 恒 ESTOP
  if (parked_) {
    last_cmd_enable_ = false;
    last_linear_ = 0.0f;
    last_angular_ = 0.0f;
    return;
  }
  last_cmd_enable_ = enable;
  last_linear_ = linear_x;
  last_angular_ = angular_z;
  // NORMAL 下收到有效使能指令 → 清除看门狗急停锁存
  if (mode_ == ChassisMode::NORMAL && enable) {
    estop_latched_ = false;
  }
}

// ----------------------------------------------------------------------------
// 每周期决策
// ----------------------------------------------------------------------------
ChassisController::Decision ChassisController::tick(int64_t now_ms) {
  Decision d;

  // FAULT：持续急停，直到 clear_fault / exit_ota(force)
  if (mode_ == ChassisMode::FAULT) {
    estop_latched_ = true;
    d.action = Action::ESTOP;
    return d;
  }

  // OTA：暂停运动控制（20ms 轮询挂起），不发速度帧
  if (mode_ == ChassisMode::OTA) {
    d.action = Action::IDLE;
    return d;
  }

  // 驻车：恒急停，禁止一切运动（解除驻车后还需新的有效指令才恢复）
  if (parked_) {
    estop_latched_ = true;
    d.action = Action::ESTOP;
    return d;
  }

  // NORMAL：看门狗判定
  bool cmd_valid = last_cmd_enable_ && last_cmd_ms_ >= 0 &&
                   (now_ms - last_cmd_ms_) <= cfg_.cmd_timeout_ms;

  if (!cmd_valid) {
    estop_latched_ = true;
    d.action = Action::ESTOP;
    return d;
  }

  estop_latched_ = false;
  d.action = Action::WRITE_VELOCITY;
  d.linear_reg = vel_to_reg(clamp_linear(last_linear_));
  d.angular_reg = vel_to_reg(clamp_angular(last_angular_));
  return d;
}

// ----------------------------------------------------------------------------
// 模式切换
// ----------------------------------------------------------------------------
bool ChassisController::enter_ota(int64_t now_ms, std::string &err) {
  (void)now_ms;
  if (mode_ != ChassisMode::NORMAL) {
    err = "not in NORMAL (current=" + std::to_string(static_cast<int>(mode_)) + ")";
    return false;
  }
  // 先停车：置位急停锁存，下一 tick 不再发速度（OTA 下 tick 返回 IDLE）
  estop_latched_ = true;
  last_cmd_enable_ = false;
  mode_ = ChassisMode::OTA;
  return true;
}

bool ChassisController::exit_ota(bool force, int64_t now_ms, std::string &err) {
  (void)now_ms;
  if (force) {
    // 强制复位：清故障、回 NORMAL、清急停锁存（上层应确认硬件安全）
    fault_code_ = 0;
    fault_reason_.clear();
    estop_latched_ = false;
    last_cmd_enable_ = false;
    last_cmd_ms_ = -1;
    mode_ = ChassisMode::NORMAL;
    return true;
  }
  if (mode_ == ChassisMode::FAULT) {
    err = "in FAULT, use force=true to reset";
    return false;
  }
  if (mode_ != ChassisMode::OTA) {
    err = "not in OTA (current=" + std::to_string(static_cast<int>(mode_)) + ")";
    return false;
  }
  mode_ = ChassisMode::NORMAL;
  return true;
}

// ----------------------------------------------------------------------------
// 驻车联锁
// ----------------------------------------------------------------------------
bool ChassisController::set_parked(bool on, int64_t now_ms, std::string &err) {
  (void)now_ms;
  if (mode_ == ChassisMode::OTA) {
    err = "in OTA mode, parking rejected";
    return false;
  }
  parked_ = on;
  // 清空指令缓存并锁存急停：解除驻车后必须等新的有效 /cmd_vel 才运动
  last_cmd_enable_ = false;
  last_cmd_ms_ = -1;
  last_linear_ = 0.0f;
  last_angular_ = 0.0f;
  estop_latched_ = true;
  return true;
}

// ----------------------------------------------------------------------------
// 反馈
// ----------------------------------------------------------------------------
void ChassisController::mark_feedback_ok(int64_t now_ms) {
  last_feedback_ms_ = now_ms;
  first_fail_ms_ = -1;
  ++heartbeat_;
  // 反馈恢复：若 FAULT 仅因反馈离线(0x0101)，自动回 NORMAL；
  // 硬件类故障不自动恢复，需人工 clear_fault / exit_ota(force)。
  // 恢复后清看门狗，等新的有效 /cmd_vel 再运动，避免误恢复瞬间窜车。
  if (mode_ == ChassisMode::FAULT && fault_code_ == 0x0101) {
    fault_code_ = 0;
    fault_reason_.clear();
    mode_ = ChassisMode::NORMAL;
    estop_latched_ = false;
    last_cmd_enable_ = false;
    last_cmd_ms_ = -1;
  }
}

void ChassisController::mark_feedback_fail(int64_t now_ms) {
  if (last_feedback_ms_ < 0) {
    // 从未成功过：记录首次失败时间，给真实 offline_timeout 宽限。
    // 修复前代码写 last_feedback_ms_ = now - offline - 1，导致第一次读失败
    // 立即满足 (now - last) > offline → 永久锁存 FAULT，启动期一次抖动就锁死。
    if (first_fail_ms_ < 0) first_fail_ms_ = now_ms;
    if (now_ms - first_fail_ms_ > cfg_.offline_timeout_ms) {
      mark_fault(0x0101, "chassis feedback offline > " +
                             std::to_string(cfg_.offline_timeout_ms) + "ms");
    }
    return;
  }
  if ((now_ms - last_feedback_ms_) > cfg_.offline_timeout_ms) {
    mark_fault(0x0101, "chassis feedback offline > " +
                           std::to_string(cfg_.offline_timeout_ms) + "ms");
  }
}

void ChassisController::mark_fault(uint32_t code, const std::string &reason) {
  if (mode_ == ChassisMode::FAULT && fault_code_ == code) {
    fault_reason_ = reason;  // 更新原因，不重复递增
    return;
  }
  mode_ = ChassisMode::FAULT;
  fault_code_ = code;
  fault_reason_ = reason;
  estop_latched_ = true;
}

void ChassisController::clear_fault() {
  fault_code_ = 0;
  fault_reason_.clear();
  estop_latched_ = false;
  if (mode_ == ChassisMode::FAULT) {
    mode_ = ChassisMode::NORMAL;
    last_cmd_enable_ = false;
    last_cmd_ms_ = -1;
  }
}

// ----------------------------------------------------------------------------
// 状态查询
// ----------------------------------------------------------------------------
bool ChassisController::online(int64_t now_ms) const {
  return last_feedback_ms_ >= 0 &&
         (now_ms - last_feedback_ms_) <= cfg_.online_window_ms;
}

}  // namespace driver_chassis_rs485
