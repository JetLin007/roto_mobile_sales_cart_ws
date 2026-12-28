// ============================================================================
// gpio_driver_base.cpp — 数字量 IO / 门锁驱动 ROS 壳基类实现
// ============================================================================

#include "gpio_driver_base.hpp"

#include <algorithm>
#include <chrono>
#include <utility>

namespace driver_gpio {

using robot_msgs::msg::GpioStatus;
using robot_msgs::srv::GpioLock;

GpioDriverBase::GpioDriverBase(const std::string & node_name)
: rclcpp::Node(node_name) {
  this->declare_parameter("serial_port", std::string("/dev/cart_485_port7"));
  this->declare_parameter("baudrate", 38400);
  this->declare_parameter("slave_id", 1);
  this->declare_parameter("channel_count", 8);
  this->declare_parameter("pulse_ms", 1000);
  this->declare_parameter("poll_period_ms", 200);
  this->declare_parameter("reconnect_interval_ms", 3000);
  this->declare_parameter("reconnect_max_interval_ms", 15000);
  this->declare_parameter("boot_delay_ms", 5000);
  this->declare_parameter<std::vector<std::string>>(
      "channel_modules",
      std::vector<std::string>{"FRIDGE-01", "MERCH-01", "ICE-01", "COFFEE-01",
                               "", "", "", ""});
  this->declare_parameter("cart_id", std::string("cart-0000001"));
  this->declare_parameter("protocol_version", std::string("1.3"));

  serial_port_ = this->get_parameter("serial_port").as_string();
  baudrate_ = static_cast<int>(this->get_parameter("baudrate").as_int());
  slave_id_ = static_cast<int>(this->get_parameter("slave_id").as_int());
  channel_count_ = static_cast<int>(this->get_parameter("channel_count").as_int());
  pulse_ms_ = static_cast<int>(this->get_parameter("pulse_ms").as_int());
  poll_period_ms_ = static_cast<int>(this->get_parameter("poll_period_ms").as_int());
  reconnect_interval_ms_ =
      static_cast<int>(this->get_parameter("reconnect_interval_ms").as_int());
  reconnect_max_interval_ms_ =
      static_cast<int>(this->get_parameter("reconnect_max_interval_ms").as_int());
  boot_delay_ms_ = static_cast<int>(this->get_parameter("boot_delay_ms").as_int());
  channel_modules_ = this->get_parameter("channel_modules").as_string_array();
  cart_id_ = this->get_parameter("cart_id").as_string();
  protocol_version_ = this->get_parameter("protocol_version").as_string();

  core::GpioLockConfig cfg;
  cfg.channel_count = channel_count_;
  cfg.pulse_ms = pulse_ms_;
  cfg.channel_modules = channel_modules_;
  ctrl_ = std::make_unique<core::GpioLockController>(std::move(cfg));
  channel_modules_ = ctrl_->channel_modules();

  pub_status_ = this->create_publisher<GpioStatus>("/gpio/status", 10);
  srv_lock_ = this->create_service<GpioLock>(
      "/gpio/lock",
      std::bind(&GpioDriverBase::on_lock_request, this, std::placeholders::_1,
                std::placeholders::_2));
  tick_timer_ = this->create_wall_timer(
      std::chrono::milliseconds(50), std::bind(&GpioDriverBase::tick_cb, this));

  std::string map_desc;
  for (int i = 0; i < channel_count_; ++i) {
    if (i) map_desc += ",";
    const auto & m = channel_modules_[static_cast<std::size_t>(i)];
    map_desc += "ch" + std::to_string(i + 1) + "=" + (m.empty() ? "-" : m);
  }
  RCLCPP_INFO(this->get_logger(),
              "driver_gpio ready: port=%s baud=%d slave=%d channels=%d pulse=%dms "
              "poll=%dms map=[%s]",
              serial_port_.c_str(), baudrate_, slave_id_, channel_count_, pulse_ms_,
              poll_period_ms_, map_desc.c_str());
}

int64_t GpioDriverBase::now_ms() const {
  return this->now().nanoseconds() / 1'000'000;
}

int64_t GpioDriverBase::steady_now_ms() {
  return std::chrono::duration_cast<std::chrono::milliseconds>(
             std::chrono::steady_clock::now().time_since_epoch())
      .count();
}

std::string GpioDriverBase::gen_msg_id() {
  return cart_id_ + "-gpio-" + std::to_string(++msg_seq_);
}

bool GpioDriverBase::ensure_open() {
  if (opened_) return true;

  // 启动基准（steady_clock）：节点构造后首次调用时打时间戳
  if (boot_base_ms_ < 0) boot_base_ms_ = steady_now_ms();
  const int64_t rel = steady_now_ms() - boot_base_ms_;  // 相对启动毫秒

  // 启动延迟：容器拉起时模块可能尚未上电稳定，避免一上来就反复 open/超时
  if (boot_delay_ms_ > 0 && rel < boot_delay_ms_) {
    return false;
  }

  // 指数退避重连：首次按 reconnect_interval_ms_，失败后翻倍，封顶 reconnect_max_interval_ms_
  if (current_backoff_ms_ < 0) current_backoff_ms_ = reconnect_interval_ms_;
  if (last_open_try_ms_ >= 0) {
    const int64_t backoff = current_backoff_ms_;
    if ((rel - last_open_try_ms_) < backoff) {
      return false;
    }
  }

  last_open_try_ms_ = rel;
  std::string err;
  if (hw_open(err)) {
    opened_ = true;
    online_ = true;
    consecutive_fail_ = 0;
    current_backoff_ms_ = reconnect_interval_ms_;  // 成功后重置退避
    RCLCPP_INFO(this->get_logger(), "gpio module opened: %s @ %d 8N1 slave=%d",
                serial_port_.c_str(), baudrate_, slave_id_);
    publish_status(true);
    return true;
  }
  online_ = false;
  // open 失败 → 退避翻倍（封顶），给模块更多上电/就绪时间
  current_backoff_ms_ = std::min<int64_t>(current_backoff_ms_ * 2, reconnect_max_interval_ms_);
  if (last_err_log_ms_ < 0 || rel - last_err_log_ms_ >= 5000) {
    RCLCPP_WARN(this->get_logger(), "gpio module open failed: %s (next retry in %lldms)",
                err.c_str(), static_cast<long long>(current_backoff_ms_));
    last_err_log_ms_ = rel;
  }
  publish_status(true);
  return false;
}

void GpioDriverBase::tick_cb() {
  const int64_t now = now_ms();
  if (!ensure_open()) return;

  // 1) 软件脉冲到期 → 写 0 上锁
  for (uint8_t ch : ctrl_->collect_due_off(now)) {
    std::string err;
    if (!hw_write_channel(ch, false, err)) {
      ++consecutive_fail_;
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                           "gpio pulse-off ch%u write failed: %s", ch, err.c_str());
      output_mask_ = ctrl_->active_mask();
      if (consecutive_fail_ >= 3) {
        online_ = false;
        opened_ = false;
        hw_close();
        publish_status(true);
      }
      return;
    }
    output_mask_ = static_cast<uint16_t>(output_mask_ & ~(1u << (ch - 1)));
    RCLCPP_INFO(this->get_logger(), "gpio lock ch%u pulse end -> off", ch);
    publish_status(true);
  }

  // 2) 周期回读输出/DI 状态
  if (last_poll_ms_ < 0 || (now - last_poll_ms_) >= poll_period_ms_) {
    last_poll_ms_ = now;
    uint16_t out = 0, in = 0;
    std::string err;
    if (hw_read_io(out, in, err)) {
      consecutive_fail_ = 0;
      online_ = true;
      // 处于软件脉冲中的通道以 active_mask 为准（避免寄存器回读滞后导致
      // 状态在 ON/OFF 间抖动）
      output_mask_ = static_cast<uint16_t>(out | ctrl_->active_mask());
      input_mask_ = in;
    } else {
      ++consecutive_fail_;
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                           "gpio read state failed (%d): %s",
                           consecutive_fail_, err.c_str());
      if (consecutive_fail_ >= 3) {
        online_ = false;
        opened_ = false;
        hw_close();
        RCLCPP_WARN(this->get_logger(),
                    "gpio module offline after %d failures; will reconnect",
                    consecutive_fail_);
        publish_status(true);
        return;
      }
    }
  }

  publish_status();
}

void GpioDriverBase::on_lock_request(
    const std::shared_ptr<GpioLock::Request> req,
    std::shared_ptr<GpioLock::Response> res) {
  res->accepted = false;
  res->channel = 0;
  res->error_code.clear();
  res->message.clear();

  uint8_t ch = 0;
  std::string code, msg;
  if (!ctrl_->resolve_channel(req->module_id, req->channel, ch, code, msg)) {
    res->error_code = code;
    res->message = msg;
    RCLCPP_WARN(this->get_logger(), "gpio lock rejected (src=%s): %s",
                req->source.c_str(), msg.c_str());
    return;
  }

  if (!ensure_open()) {
    res->error_code = "E_IO";
    res->message = "gpio module offline";
    RCLCPP_WARN(this->get_logger(), "gpio lock ch%u rejected: module offline (src=%s)",
                ch, req->source.c_str());
    return;
  }

  int32_t hold = req->hold_ms > 0 ? req->hold_ms : pulse_ms_;
  if (hold < 50) hold = 50;
  if (hold > 600000) hold = 600000;

  std::string err;
  if (!hw_write_channel(ch, true, err)) {
    ++consecutive_fail_;
    res->error_code = "E_IO";
    res->message = "write channel failed: " + err;
    RCLCPP_WARN(this->get_logger(), "gpio lock ch%u write ON failed: %s",
                ch, err.c_str());
    if (consecutive_fail_ >= 3) {
      online_ = false;
      opened_ = false;
      hw_close();
      publish_status(true);
    }
    return;
  }

  const int64_t now = now_ms();
  ctrl_->trigger(ch, now, hold);
  output_mask_ = static_cast<uint16_t>(output_mask_ | (1u << (ch - 1)));
  consecutive_fail_ = 0;
  online_ = true;

  res->accepted = true;
  res->channel = ch;
  res->message = "lock channel " + std::to_string(ch) + " on for " +
                 std::to_string(hold) + "ms";
  RCLCPP_INFO(this->get_logger(),
              "gpio lock OK: ch=%u module='%s' hold=%dms src=%s",
              ch, req->module_id.c_str(), hold, req->source.c_str());
  publish_status(true);
}

void GpioDriverBase::publish_status(bool force) {
  const int64_t now = now_ms();
  const bool changed = (online_ != last_pub_online_) ||
                       (output_mask_ != last_pub_out_) ||
                       (input_mask_ != last_pub_in_);
  if (!force && !changed && last_status_pub_ms_ >= 0 &&
      (now - last_status_pub_ms_) < 500) {
    return;
  }
  GpioStatus m;
  m.header.msg_id = gen_msg_id();
  m.header.timestamp_ms = now;
  m.header.protocol_version = protocol_version_;
  m.header.cart_id = cart_id_;
  m.online = online_;
  m.output_mask = output_mask_;
  m.input_mask = input_mask_;
  m.channel_modules = channel_modules_;
  pub_status_->publish(m);

  last_status_pub_ms_ = now;
  last_pub_online_ = online_;
  last_pub_out_ = output_mask_;
  last_pub_in_ = input_mask_;
}

}  // namespace driver_gpio
