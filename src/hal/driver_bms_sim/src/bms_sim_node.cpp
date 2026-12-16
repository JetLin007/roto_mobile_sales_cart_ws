// =============================================================================
// bms_sim_node.cpp — BMS 模拟节点（无真实电池时的假数据发布器）
// -----------------------------------------------------------------------------
// 用途：在未接电池/BMS 外设的云端联调阶段，持续发布 /battery/status，使：
//   - state_mgr 的 critical_drivers（默认含 "bms"）自检通过 → 可进入 IDLE
//   - state/report（CartState.battery）有逼真数据，供云端后台团队联调
//   - app_alarm_warn 的低电/高温告警逻辑有输入（本节点数据刻意保持健康，
//     不触发误报；如需验证告警链路，可把 soc 调到 < low_soc_threshold）
// 行为：1Hz 发布；SOC 从初始值缓慢下降（最低不低于 21%，高于默认告警阈值
//       20%），电压/温度带微小波动，模拟真实电池观感。真实硬件接入后用
//       driver_bms（生产节点）替换本节点，不在生产 launch 中启动。
// =============================================================================
#include "rclcpp/rclcpp.hpp"
#include "robot_msgs/msg/battery_status.hpp"

#include <cmath>
#include <cstdint>

class BmsSimNode : public rclcpp::Node {
 public:
  BmsSimNode() : Node("driver_bms_sim") {
    this->declare_parameter<double>("publish_hz", 1.0);
    this->declare_parameter<int>("initial_soc", 80);
    this->declare_parameter<int>("min_soc", 21);          // 高于默认低电阈值 20，不误报
    this->declare_parameter<int>("soc_drain_every_n", 60); // 每 N 帧降 1%（1Hz → 每 60s）
    this->declare_parameter<double>("nominal_voltage", 48.0);
    this->declare_parameter<double>("nominal_temp", 25.0);
    this->declare_parameter<double>("discharge_current_a", 5.0);
    this->declare_parameter<bool>("is_charging", false);

    const int init_soc = this->get_parameter("initial_soc").as_int();
    const int min_soc = this->get_parameter("min_soc").as_int();
    soc_ = static_cast<uint8_t>(std::max(0, std::min(100, init_soc)));
    min_soc_ = static_cast<uint8_t>(std::max(0, std::min(100, min_soc)));
    drain_every_n_ = static_cast<int>(
        std::max<int64_t>(1, this->get_parameter("soc_drain_every_n").as_int()));
    nominal_voltage_ = this->get_parameter("nominal_voltage").as_double();
    nominal_temp_ = this->get_parameter("nominal_temp").as_double();
    discharge_current_ = this->get_parameter("discharge_current_a").as_double();
    is_charging_ = this->get_parameter("is_charging").as_bool();

    pub_ = this->create_publisher<robot_msgs::msg::BatteryStatus>("/battery/status", 10);

    const double hz = std::max(0.1, this->get_parameter("publish_hz").as_double());
    const int period_ms = static_cast<int>(1000.0 / hz);
    timer_ = this->create_wall_timer(
        std::chrono::milliseconds(period_ms),
        std::bind(&BmsSimNode::publish, this));

    RCLCPP_INFO(this->get_logger(),
                "driver_bms_sim started: soc=%u%% min=%u%% period=%dms",
                soc_, min_soc_, period_ms);
  }

 private:
  void publish() {
    robot_msgs::msg::BatteryStatus m;
    // SOC 缓慢下降模拟放电（不低于 min_soc_，避免触发低电误报）
    if (frame_count_ > 0 && (frame_count_ % drain_every_n_) == 0 && soc_ > min_soc_) {
      --soc_;
    }
    m.soc = soc_;
    // 电压随 SOC 轻微变化：48V 标称，SOC 每降 1% 约降 0.04V，加微小抖动
    const double soc_drop = static_cast<double>(initial_soc_param() - soc_);
    const float v = static_cast<float>(nominal_voltage_ - soc_drop * 0.04 +
                                        0.02 * std::sin(frame_count_ * 0.3));
    m.voltage = v;
    m.current_a = static_cast<float>(is_charging_ ? -std::fabs(discharge_current_)
                                                   : std::fabs(discharge_current_));
    m.temperature = static_cast<float>(nominal_temp_ + 0.5 * std::sin(frame_count_ * 0.1));
    m.is_charging = is_charging_;
    m.health = 100;
    m.source = robot_msgs::msg::BatteryStatus::SOURCE_BMS;
    pub_->publish(m);
    ++frame_count_;
  }

  int initial_soc_param() const {
    return this->get_parameter("initial_soc").as_int();
  }

  rclcpp::Publisher<robot_msgs::msg::BatteryStatus>::SharedPtr pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  uint8_t soc_{80};
  uint8_t min_soc_{21};
  int drain_every_n_{60};
  double nominal_voltage_{48.0};
  double nominal_temp_{25.0};
  double discharge_current_{5.0};
  bool is_charging_{false};
  uint64_t frame_count_{0};
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<BmsSimNode>());
  rclcpp::shutdown();
  return 0;
}
