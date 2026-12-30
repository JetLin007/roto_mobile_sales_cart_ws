#ifndef DRIVER_ULTRASONIC_BASE_HPP_
#define DRIVER_ULTRASONIC_BASE_HPP_

#include "driver_ultrasonic/ultrasonic_channel.hpp"
#include "driver_ultrasonic/ultrasonic_modbus.hpp"

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/range.hpp"

#include <cmath>
#include <map>
#include <memory>
#include <string>
#include <vector>

namespace driver_ultrasonic {

// ============================================================================
// 超声波驱动基类（多通道调度）
// ----------------------------------------------------------------------------
// 拓扑：3 个独立 485 口，每口一个 Modbus 从机实例
//   前组 A05（4 探头）、后组 A05（4 探头）、左右 E08（2 探头）
// 状态机：每通道独立 IDLE→SEND_REQUEST→WAIT_RESPONSE→DONE/TIMEOUT→...
// 发布：每路探头独立 sensor_msgs/Range topic（/sensor/ultrasonic/<probe_id>）
// ============================================================================
class UltrasonicDriverBase : public rclcpp::Node {
 public:
  explicit UltrasonicDriverBase(const std::string& node_name)
      : rclcpp::Node(node_name) {
    // 声明全局参数
    this->declare_parameter("fault_threshold", 3);
    this->declare_parameter("offline_recovery_success", 5);
    this->declare_parameter("topic_prefix", "/sensor/ultrasonic");

    fault_threshold_ = this->get_parameter("fault_threshold").as_int();
    offline_recovery_success_ = this->get_parameter("offline_recovery_success").as_int();
    topic_prefix_ = this->get_parameter("topic_prefix").as_string();

    // 子类（hw/stub）通过 configure_channels() 注册通道后，再 start_scheduler()
  }

  virtual ~UltrasonicDriverBase() = default;

 protected:
  // 子类注册通道配置（hw 从参数读，stub 用默认）
  void configure_channels(std::vector<UsChannelConfig> configs) {
    channel_configs_ = std::move(configs);
    for (const auto& cfg : channel_configs_) {
      UsChannelCtx ctx;
      ctx.poll_deadline_ms = mono_ms();  // 立即发起第一轮
      for (const auto& probe : cfg.probes) {
        ctx.latest_range_m[probe.probe_id] = std::nanf("");
      }
      channel_ctxs_[cfg.name] = ctx;

      // 为每个探头创建 Range publisher
      for (const auto& probe : cfg.probes) {
        std::string topic = topic_prefix_ + "/" + probe.probe_id;
        pubs_[probe.probe_id] =
            this->create_publisher<sensor_msgs::msg::Range>(topic, 10);
        RCLCPP_INFO(this->get_logger(), "  publishing %s (frame=%s)",
                    topic.c_str(), probe.frame_id.c_str());
      }
    }
    RCLCPP_INFO(this->get_logger(), "configured %zu channels, %zu probes total",
                channel_configs_.size(), pubs_.size());
  }

  // 启动调度定时器（hw 用低速 timer，stub 也用同一套调度）
  void start_scheduler(int timer_ms = 100) {
    timer_ = this->create_wall_timer(
        std::chrono::milliseconds(timer_ms),
        std::bind(&UltrasonicDriverBase::scheduler_tick, this));
  }

  // ---- 子类实现：读单个通道的距离值（hw 走 Modbus，stub 返回模拟值）----
  // 返回 true=成功（out 填充寄存器值），false=超时/故障
  virtual bool read_channel(const UsChannelConfig& cfg,
                            std::vector<uint16_t>& out_registers,
                            std::string& err) = 0;

  // ---- 全局参数（子类可在构造时覆盖）----
  int fault_threshold_{3};
  int offline_recovery_success_{5};
  std::string topic_prefix_{"/sensor/ultrasonic"};

 private:
  static int64_t mono_ms() {
    return std::chrono::duration_cast<std::chrono::milliseconds>(
               std::chrono::steady_clock::now().time_since_epoch())
        .count();
  }

  // ---- 调度主循环（每 100ms tick 一次）----
  void scheduler_tick() {
    const int64_t now = mono_ms();

    for (const auto& cfg : channel_configs_) {
      auto& ctx = channel_ctxs_[cfg.name];

      switch (ctx.state) {
        case UsChannelState::IDLE: {
          if (now >= ctx.poll_deadline_ms) {
            // 发起一轮读取
            ctx.state = UsChannelState::SEND_REQUEST;
            ctx.send_time_ms = now;

            std::vector<uint16_t> regs;
            std::string err;
            bool ok = read_channel(cfg, regs, err);

            if (ok) {
              // 成功：解析寄存器 → 发布 Range
              ctx.state = UsChannelState::DONE;
              ctx.last_done_ms = now;
              ctx.consecutive_failures = 0;
              if (!ctx.online) {
                ctx.offline_recover_count++;
                if (ctx.offline_recover_count >= offline_recovery_success_) {
                  ctx.online = true;
                  ctx.offline_recover_count = 0;
                  RCLCPP_WARN(this->get_logger(), "channel %s RECOVERED", cfg.name.c_str());
                }
              }
              publish_ranges(cfg, regs);
            } else {
              // 失败
              ctx.state = UsChannelState::TIMEOUT;
              ctx.consecutive_failures++;
              RCLCPP_WARN(this->get_logger(), "channel %s read failed (%s), failures=%d",
                          cfg.name.c_str(), err.c_str(), ctx.consecutive_failures);
              if (ctx.consecutive_failures >= fault_threshold_ && ctx.online) {
                ctx.online = false;
                RCLCPP_ERROR(this->get_logger(), "channel %s OFFLINE after %d failures",
                             cfg.name.c_str(), ctx.consecutive_failures);
              }
            }

            // 安排下一轮
            ctx.poll_deadline_ms = now + cfg.poll_period_ms;
            ctx.state = UsChannelState::IDLE;
          }
          break;
        }

        default:
          // 简化：同步 read_channel 已完成，状态直接回 IDLE
          ctx.state = UsChannelState::IDLE;
          break;
      }
    }
  }

  // ---- 解析寄存器值并发布 Range ----
  void publish_ranges(const UsChannelConfig& cfg, const std::vector<uint16_t>& regs) {
    auto& ctx = channel_ctxs_[cfg.name];
    rclcpp::Time now = this->now();

    for (const auto& probe : cfg.probes) {
      if (probe.reg_offset >= regs.size()) continue;

      uint16_t raw = regs[probe.reg_offset];
      float range_m = std::nanf("");

      // 错误码判定（E08 协议）
      // 0xFFFF=连续3次超时，0xEEEE=连续3次校验失败
      if (raw != 0xFFFF && raw != 0xEEEE) {
        // A05/A24A 距离单位 mm → m
        range_m = static_cast<float>(raw) / 1000.0f;
      }

      ctx.latest_range_m[probe.probe_id] = range_m;

      // 发布 sensor_msgs/Range
      auto msg = std::make_unique<sensor_msgs::msg::Range>();
      msg->header.stamp = now;
      msg->header.frame_id = probe.frame_id;
      msg->radiation_type = sensor_msgs::msg::Range::ULTRASOUND;
      msg->field_of_view = 1.0f;  // ~60° ≈ 1.0 rad（A05/A24A 典型角度）
      msg->min_range = cfg.range_min_m;
      msg->max_range = cfg.range_max_m;
      msg->range = range_m;  // NaN = 无效

      pubs_[probe.probe_id]->publish(std::move(msg));
    }
  }

  // ---- 成员 ----
  std::vector<UsChannelConfig> channel_configs_;
  std::map<std::string, UsChannelCtx> channel_ctxs_;
  std::map<std::string, rclcpp::Publisher<sensor_msgs::msg::Range>::SharedPtr> pubs_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace driver_ultrasonic

#endif  // DRIVER_ULTRASONIC_BASE_HPP_
