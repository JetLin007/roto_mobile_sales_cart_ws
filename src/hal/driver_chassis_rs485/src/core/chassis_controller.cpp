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
// 反馈
// ----------------------------------------------------------------------------
void ChassisController::mark_feedback_ok(int64_t now_ms) {
  last_feedback_ms_ = now_ms;
  ++heartbeat_;
}

void ChassisController::mark_feedback_fail(int64_t now_ms) {
  if (last_feedback_ms_ < 0) {
    // 从未成功过：给一个启动宽限，超过 offline_timeout 仍失败 → FAULT
    last_feedback_ms_ = now_ms - cfg_.offline_timeout_ms - 1;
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
