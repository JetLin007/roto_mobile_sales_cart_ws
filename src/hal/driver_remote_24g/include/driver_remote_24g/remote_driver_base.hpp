#ifndef DRIVER_REMOTE_24G_REMOTE_DRIVER_BASE_HPP_
#define DRIVER_REMOTE_24G_REMOTE_DRIVER_BASE_HPP_

#include <atomic>
#include <memory>
#include <string>

#include "driver_remote_24g/core/remote_controller.hpp"
#include "rclcpp/rclcpp.hpp"
#include "robot_msgs/msg/cmd_vel.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/u_int8.hpp"

namespace driver_remote_24g {

// ============================================================================
// 2.4G 遥控驱动 ROS 壳基类（架构 v1.2 §4.4 / §6.2）
//
// 职责：
//   - 周期（默认 20ms / 50Hz）读取 Q1200 遥控器寄存器
//   - 经 RemoteController 映射为 (linear_x, angular_z, enable)
//   - 发布 robot_msgs/CmdVel 到 output_topic（默认 /remote/cmd），source=SRC_RC
//   - 安全：急停 / 通讯丢失 / 心跳失速 → 持续发布 enable=false 的停车指令
//
// 分层（对齐 driver_chassis_rs485）：
//   core/   纯 C++ 可单测（modbus 编解码、寄存器映射、映射/安全逻辑）
//   本类    rclcpp 壳 + 周期调度 + 话题发布
//   *_impl  hw/stub 各自实现串口读写
//
// 输出话题说明：
//   默认 /remote/cmd —— 由指令仲裁节点（app 层）消费后与云端/本地指令
//   优先级合并，输出 /cmd_vel 给底盘。台架单设备验证时可把 output_topic
//   设为 /cmd_vel 直通底盘（此时系统中不应有其他 /cmd_vel 发布者）。
// ============================================================================

class RemoteDriverBase : public rclcpp::Node {
 public:
  explicit RemoteDriverBase(const std::string &node_name);
  ~RemoteDriverBase() override;

 protected:
  // ---- 硬件接口（子类实现）----
  virtual bool hw_open() = 0;
  virtual void hw_close() = 0;
  // 读 4 个保持寄存器（W1~W3 + 1 保留），成功返回 true 并填充 words
  virtual bool hw_read_remote(uint16_t words[4]) = 0;

  // ---- 周期回调 ----
  void poll_timer_cb();
  void publish_cmd(const RemoteController::Decision &d, int64_t now_ms);

  int64_t now_ms() const { return this->now().nanoseconds() / 1'000'000; }
  std::string gen_msg_id() { return std::to_string(++msg_seq_); }

  // ---- 参数 ----
  std::string serial_port_;
  int baudrate_;
  int slave_id_;
  int poll_period_ms_;
  float max_linear_;
  float max_angular_;
  int comm_timeout_ms_;
  int hb_stall_ms_;
  std::string output_topic_;
  std::string parking_topic_;  // 驻车按键事件（Bool: true=驻车 false=解除驻车）
  std::string door_topic_;     // 门键事件（UInt8: 1~4 = A/B/C/D 门 → 门锁通道 1~4）
  std::string cart_id_;
  std::string protocol_version_;

  // ---- 资源 ----
  rclcpp::Publisher<robot_msgs::msg::CmdVel>::SharedPtr pub_cmd_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr pub_parking_;
  rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr pub_door_;
  rclcpp::TimerBase::SharedPtr poll_timer_;
  std::unique_ptr<RemoteController> controller_;

  bool hw_opened_ = false;
  uint64_t msg_seq_ = 0;
  uint32_t cmd_seq_ = 0;  // CmdVel.seq 会话内递增序号
  // 状态变化节流日志
  bool last_enable_ = false;
  int last_gear_ = -1;
  int64_t last_heartbeat_log_ms_ = -1;
};

}  // namespace driver_remote_24g

#endif  // DRIVER_REMOTE_24G_REMOTE_DRIVER_BASE_HPP_
