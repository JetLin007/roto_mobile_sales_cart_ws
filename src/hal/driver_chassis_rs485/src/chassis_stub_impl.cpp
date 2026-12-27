// =============================================================================
// chassis_stub_impl.cpp — 底盘驱动 stub 硬件实现（无真实硬件）
// -----------------------------------------------------------------------------
// 用途：在没有 STM32/串口的环境下跑通 ROS 控制环，验证：
//   - /cmd_vel → controller 决策 → /chassis/status|mode|io_status 发布链路
//   - 看门狗急停、OTA 服务、模式广播的端到端行为
// 行为：hw_write_velocity 把目标速度缓存为"实际速度"；hw_read_feedback
//       回显该值并报告通信正常；MCU 心跳由 controller 在 mark_feedback_ok
//       时递增。不打开任何串口。
// 硬件版本见 chassis_hw_impl.cpp（Step C）。
// =============================================================================
#include "driver_chassis_rs485/chassis_driver_base.hpp"

#include <mutex>

#include "rclcpp/rclcpp.hpp"

namespace driver_chassis_rs485 {

class ChassisDriverStub : public ChassisDriverBase {
 public:
  ChassisDriverStub() : ChassisDriverBase("chassis_driver_stub") {}

 protected:
  bool hw_open() override {
    RCLCPP_INFO(this->get_logger(), "[stub] hardware open (no serial)");
    return true;
  }

  bool hw_write_velocity(int16_t linear_reg, int16_t angular_reg) override {
    std::lock_guard<std::mutex> lk(mutex_);
    target_linear_ = linear_reg;
    target_angular_ = angular_reg;
    estop_ = false;
    return true;
  }

  bool hw_write_estop() override {
    std::lock_guard<std::mutex> lk(mutex_);
    target_linear_ = 0;
    target_angular_ = 0;
    estop_ = true;
    return true;
  }

  bool hw_write_brake(bool lock) override {
    std::lock_guard<std::mutex> lk(mutex_);
    brake_locked_ = lock;
    if (lock) {
      target_linear_ = 0;
      target_angular_ = 0;
    }
    return true;
  }

  bool hw_read_feedback(ChassisFeedback &fb) override {
    std::lock_guard<std::mutex> lk(mutex_);
    // stub：目标即实际（驻车锁止时实际速度恒 0）
    fb.actual_linear = brake_locked_ ? 0 : target_linear_;
    fb.actual_angular = brake_locked_ ? 0 : target_angular_;
    fb.left_status = 0;
    fb.right_status = 0;
    fb.comm_ok = true;
    // stub 模式硬件永远不会真的急停：fb.estop 恒 false，
    // 由 controller 的 estop_latched_ 单独控制上报（避免看门狗锁死 fb.estop 后无法解除）
    fb.estop = false;
    fb.fault_code = 0;
    return true;
  }

  bool hw_flash_ota(const std::string & /*firmware_path*/,
                    uint32_t /*baudrate*/, const FlashProgressFn & /*progress*/,
                    std::string &err) override {
    err = "stub has no serial; chassis OTA only on hw build";
    return false;
  }

 private:
  std::mutex mutex_;
  int16_t target_linear_ = 0;
  int16_t target_angular_ = 0;
  bool estop_ = false;
  bool brake_locked_ = false;
};

}  // namespace driver_chassis_rs485

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<driver_chassis_rs485::ChassisDriverStub>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
