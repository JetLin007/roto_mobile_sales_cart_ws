#ifndef DRIVER_GPIO_BASE_HPP_
#define DRIVER_GPIO_BASE_HPP_

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "driver_gpio/core/gpio_lock_controller.hpp"
#include "rclcpp/rclcpp.hpp"
#include "robot_msgs/msg/gpio_status.hpp"
#include "robot_msgs/srv/gpio_lock.hpp"

namespace driver_gpio {

// ============================================================================
// GpioDriverBase — 数字量 IO / 多路门锁驱动 ROS 壳基类
// ----------------------------------------------------------------------------
// 设备：汇控电子 HK-8DO-8DI（RS485 Modbus RTU，默认 /dev/cart_485_port7，
//       38400 8N1 从站 1），4 路门锁：通道 1~4 对应遥控器 A/B/C/D 门键。
// 职责：
//   - 服务 /gpio/lock：按 module_id(channel_modules 配置表) / channel 开锁，
//     软件脉冲（写 1 → hold_ms 后写 0）；来自云端 FORCE_UNLOCK / 订单
//     ACTION_UNLOCK（app_order_task）与遥控 A/B/C/D（state_mgr）。
//   - 周期轮询输出保持寄存器 0x0000.. 与 DI 位图 0x0032..0x0034，
//     发布 /gpio/status 供 state_mgr 上报 door_status。
// 分层（D6）：core/ 纯 C++ 可单测；本类仅参数/服务/定时器编排；*_impl 实现
//             硬件 Modbus 或内存桩。
// ============================================================================
class GpioDriverBase : public rclcpp::Node {
 public:
  explicit GpioDriverBase(const std::string & node_name);
  ~GpioDriverBase() override = default;

 protected:
  // ---- 硬件接口（子类实现）----
  virtual bool hw_open(std::string & err) = 0;
  virtual void hw_close() = 0;
  virtual bool hw_write_channel(uint8_t channel, bool on, std::string & err) = 0;
  virtual bool hw_read_io(uint16_t & output_mask, uint16_t & input_mask,
                          std::string & err) = 0;

  // ---- 周期回调 / 服务回调 ----
  void tick_cb();
  void on_lock_request(const std::shared_ptr<robot_msgs::srv::GpioLock::Request> req,
                       std::shared_ptr<robot_msgs::srv::GpioLock::Response> res);

  bool ensure_open();
  void publish_status(bool force = false);
  int64_t now_ms() const;
  static int64_t steady_now_ms();
  std::string gen_msg_id();

  // ---- 参数 ----
  std::string serial_port_;
  std::string cart_id_;
  std::string protocol_version_;
  int baudrate_{38400};
  int slave_id_{1};
  int channel_count_{8};
  int pulse_ms_{1000};
  int poll_period_ms_{200};
  int reconnect_interval_ms_{3000};
  int reconnect_max_interval_ms_{15000};
  int boot_delay_ms_{5000};
  std::vector<std::string> channel_modules_;

  std::unique_ptr<core::GpioLockController> ctrl_;

 private:
  rclcpp::Publisher<robot_msgs::msg::GpioStatus>::SharedPtr pub_status_;
  rclcpp::Service<robot_msgs::srv::GpioLock>::SharedPtr srv_lock_;
  rclcpp::TimerBase::SharedPtr tick_timer_;

  bool opened_{false};
  bool online_{false};
  uint16_t output_mask_{0};
  uint16_t input_mask_{0};
  int64_t last_open_try_ms_{-1};
  int64_t current_backoff_ms_{-1};
  int64_t boot_base_ms_{-1};
  int64_t last_poll_ms_{-1};
  int64_t last_status_pub_ms_{-1};
  int64_t last_err_log_ms_{-1};
  int consecutive_fail_{0};

  bool last_pub_online_{false};
  uint16_t last_pub_out_{0};
  uint16_t last_pub_in_{0};
  uint64_t msg_seq_{0};
};

}  // namespace driver_gpio

#endif  // DRIVER_GPIO_BASE_HPP_
