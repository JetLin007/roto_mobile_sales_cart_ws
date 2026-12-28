// ============================================================================
// remote_driver_base.cpp — 2.4G 遥控驱动 ROS 壳基类实现
// ============================================================================
#include "driver_remote_24g/remote_driver_base.hpp"

#include <chrono>
#include <utility>

#include "driver_remote_24g/core/remote_registers.hpp"

using robot_msgs::msg::CmdVel;

namespace driver_remote_24g {

RemoteDriverBase::RemoteDriverBase(const std::string &node_name)
    : rclcpp::Node(node_name) {
  // ---- 参数 ----
  this->declare_parameter("serial_port", std::string("/dev/ttyCH9344USB5"));
  this->declare_parameter("baudrate", 9600);
  this->declare_parameter("slave_id", 5);
  this->declare_parameter("poll_period_ms", 20);
  this->declare_parameter("max_linear", 1.39);
  this->declare_parameter("max_angular", 1.5708);
  this->declare_parameter("comm_timeout_ms", 500);
  this->declare_parameter("hb_stall_ms", 1000);
  this->declare_parameter("output_topic", std::string("/remote/cmd"));
  this->declare_parameter("parking_topic", std::string("/remote/parking"));
  this->declare_parameter("door_topic", std::string("/remote/door"));
  this->declare_parameter("cart_id", std::string("cart-0000001"));
  this->declare_parameter("protocol_version", std::string("1.3"));

  serial_port_ = this->get_parameter("serial_port").as_string();
  baudrate_ = this->get_parameter("baudrate").as_int();
  slave_id_ = this->get_parameter("slave_id").as_int();
  poll_period_ms_ = this->get_parameter("poll_period_ms").as_int();
  max_linear_ = static_cast<float>(this->get_parameter("max_linear").as_double());
  max_angular_ = static_cast<float>(this->get_parameter("max_angular").as_double());
  comm_timeout_ms_ = this->get_parameter("comm_timeout_ms").as_int();
  hb_stall_ms_ = this->get_parameter("hb_stall_ms").as_int();
  output_topic_ = this->get_parameter("output_topic").as_string();
  parking_topic_ = this->get_parameter("parking_topic").as_string();
  door_topic_ = this->get_parameter("door_topic").as_string();
  cart_id_ = this->get_parameter("cart_id").as_string();
  protocol_version_ = this->get_parameter("protocol_version").as_string();

  // ---- 核心映射器 ----
  RemoteControllerConfig cfg;
  cfg.max_linear = max_linear_;
  cfg.max_angular = max_angular_;
  cfg.comm_timeout_ms = static_cast<int64_t>(comm_timeout_ms_);
  cfg.hb_stall_ms = static_cast<int64_t>(hb_stall_ms_);
  controller_ = std::make_unique<RemoteController>(cfg);

  // ---- 发布器 ----
  const auto qos = rclcpp::QoS(10);
  pub_cmd_ = this->create_publisher<CmdVel>(output_topic_, qos);
  pub_parking_ = this->create_publisher<std_msgs::msg::Bool>(parking_topic_, qos);
  pub_door_ = this->create_publisher<std_msgs::msg::UInt8>(door_topic_, qos);

  // ---- 轮询定时器 ----
  poll_timer_ = this->create_wall_timer(
      std::chrono::milliseconds(poll_period_ms_),
      std::bind(&RemoteDriverBase::poll_timer_cb, this));

  RCLCPP_INFO(this->get_logger(),
              "driver_remote_24g ready: port=%s baud=%d slave=%d "
              "period=%dms out=%s limit=(%.2f,%.2f) comm_to=%dms hb_stall=%dms",
              serial_port_.c_str(), baudrate_, slave_id_, poll_period_ms_,
              output_topic_.c_str(), max_linear_, max_angular_,
              comm_timeout_ms_, hb_stall_ms_);
}

RemoteDriverBase::~RemoteDriverBase() {
  // 不在基类析构调用纯虚 hw_close()：此时派生类已析构，虚调用会落到基类
  // 纯虚版本（UB）。串口等资源由派生类析构自行释放
  // （RemoteDriverHw::~RemoteDriverHw 已 close_serial）。
}

// ---------------------------------------------------------------------------
// 周期轮询
// ---------------------------------------------------------------------------
void RemoteDriverBase::poll_timer_cb() {
  const int64_t now = now_ms();

  // 硬件懒打开（失败每周期重试）
  if (!hw_opened_) {
    if (hw_open()) {
      hw_opened_ = true;
      RCLCPP_INFO(this->get_logger(), "remote hardware opened: %s",
                  serial_port_.c_str());
    }
  }

  uint16_t words[4] = {0, 0, 0, 0};
  bool read_ok = false;
  if (hw_opened_) {
    read_ok = hw_read_remote(words);
  }

  RemoteKeys keys;
  if (read_ok) {
    keys = parse_keys(words[0], words[1], words[2]);
  }

  const auto d = controller_->tick(now, keys, read_ok);
  publish_cmd(d, now);
  // 驻车按键事件：备用1 → 驻车（true），START → 解除驻车（false）
  if (d.parking_cmd != RemoteController::ParkingCmd::NONE) {
    const bool engage = (d.parking_cmd == RemoteController::ParkingCmd::ENGAGE);
    std_msgs::msg::Bool pm;
    pm.data = engage;
    pub_parking_->publish(pm);
    RCLCPP_INFO(this->get_logger(), "遥控按键 %s → 发布驻车指令 %s",
                engage ? "备用1(驻车)" : "START(解除驻车)",
                engage ? "PARKING_BRAKE" : "PARKING_RELEASE");
  }

  // 门键边沿事件：A/B/C/D → 通道 1~4 开锁（state_mgr 消费并调 /gpio/lock）
  for (int i = 0; i < 4; ++i) {
    if (d.door_events & (1u << i)) {
      std_msgs::msg::UInt8 dm;
      dm.data = static_cast<uint8_t>(i + 1);
      pub_door_->publish(dm);
      RCLCPP_INFO(this->get_logger(), "遥控按键 %c 门 → 发布开锁通道 %d (/remote/door)",
                  static_cast<char>('A' + i), i + 1);
    }
  }

  // ---- 状态变化日志（节流，避免每 20ms 刷屏）----
  if (d.estop_active && !last_enable_) {
    // 急停只在进入时打印
  }
  const bool enable_changed = (d.enable != last_enable_);
  const bool gear_changed = (d.gear != last_gear_);
  if (enable_changed || gear_changed || d.estop_active) {
    if (d.estop_active) {
      RCLCPP_WARN(this->get_logger(), "急停按下 → 发布停车 (enable=false)");
    } else if (!d.enable) {
      RCLCPP_WARN(this->get_logger(), "安全停车: %s (comm_ok=%d)",
                  d.reason.c_str(), static_cast<int>(d.comm_ok));
    } else if (enable_changed) {
      RCLCPP_INFO(this->get_logger(), "恢复控制: gear=%d", d.gear);
    }
    if (gear_changed && d.enable) {
      RCLCPP_INFO(this->get_logger(), "换档 → gear=%d (lin=%.2f ang=%.2f)",
                  d.gear, d.linear_x, d.angular_z);
    }
  }
  last_enable_ = d.enable;
  last_gear_ = d.gear;

  // 心跳：每 2s 打印一次运行状态（仅在使能时）
  if (d.enable && (last_heartbeat_log_ms_ < 0 ||
                   (now - last_heartbeat_log_ms_) >= 2000)) {
    RCLCPP_INFO(this->get_logger(),
                "遥控行驶: gear=%d lin=%.2f ang=%.2f keys=%s%s%s%s",
                d.gear, d.linear_x, d.angular_z,
                keys.up ? "↑" : "", keys.down ? "↓" : "",
                keys.left ? "←" : "", keys.right ? "→" : "");
    last_heartbeat_log_ms_ = now;
  }
}

void RemoteDriverBase::publish_cmd(const RemoteController::Decision &d,
                                   int64_t now_ms) {
  CmdVel m;
  m.header.msg_id = gen_msg_id();
  m.header.timestamp_ms = static_cast<uint64_t>(now_ms);
  m.header.protocol_version = protocol_version_;
  m.header.cart_id = cart_id_;
  m.linear_x = d.linear_x;
  m.linear_y = 0.0f;  // 差速底盘无横移
  m.angular_z = d.angular_z;
  m.source = CmdVel::SRC_RC;  // 2.4G 遥控，仲裁优先级最高
  m.enable = d.enable;
  m.control_session_id = "";  // 遥控无云端会话
  m.seq = ++cmd_seq_;         // 会话内递增序号
  m.expire_at_ms = static_cast<int64_t>(now_ms) + 500;  // 500ms TTL
  m.note = d.reason;          // 仲裁说明（正常为空，停车时带原因）
  pub_cmd_->publish(m);
}

}  // namespace driver_remote_24g
