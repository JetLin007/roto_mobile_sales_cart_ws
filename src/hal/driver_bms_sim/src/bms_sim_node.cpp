// =============================================================================
// bms_sim_node.cpp — BMS 模拟节点（无真实电池时的假数据发布器）
// -----------------------------------------------------------------------------
// 用途：在未接电池/BMS 外设的云端联调阶段，持续发布 /battery/status，使：
//   - state_mgr 的 critical_drivers（默认含 "bms"）自检通过 → 可进入 IDLE
//   - state/report（CartState.battery）有逼真数据，供云端后台团队联调
//   - app_alarm_warn 的低电/高温等 BMS 保护告警逻辑有输入
//
// 两种模式：
//   1) 健康模式（默认）：SOC 从初始值缓慢下降（不低于 min_soc），电压/温度带
//      微小波动，刻意保持健康不触发误报。
//   2) 故障轮换模式（sim_bms_fault_enabled:=true）：按顺序轮换 6 种 BMS 保护
//      故障（低压/过充过压/过放/过流/短路/过温），每种持续 hold_sec 发布极端
//      数值 → app_alarm_warn 检测到后上行 alarm/notify；随后 recover_sec 恢复
//      正常值 → 触发告警恢复上报（STATUS_CLEARED）。专供云端联调查看 BMS 告警
//      链路，不影响真实硬件（生产用 driver_bms 替换本节点）。
// =============================================================================
#include "rclcpp/rclcpp.hpp"
#include "robot_msgs/msg/battery_status.hpp"

#include <cmath>
#include <cstdint>
#include <string>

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

    // ---- BMS 保护故障轮换模拟（联调用，默认关闭）----
    this->declare_parameter<bool>("sim_bms_fault_enabled", false);
    this->declare_parameter<int>("sim_bms_fault_hold_sec", 20);    // 每个故障持续秒数
    this->declare_parameter<int>("sim_bms_fault_recover_sec", 12); // 故障间恢复正常秒数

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

    sim_bms_fault_enabled_ = this->get_parameter("sim_bms_fault_enabled").as_bool();
    sim_bms_fault_hold_sec_ = static_cast<int>(
        std::max<int64_t>(1, this->get_parameter("sim_bms_fault_hold_sec").as_int()));
    sim_bms_fault_recover_sec_ = static_cast<int>(
        std::max<int64_t>(1, this->get_parameter("sim_bms_fault_recover_sec").as_int()));

    pub_ = this->create_publisher<robot_msgs::msg::BatteryStatus>("/battery/status", 10);

    const double hz = std::max(0.1, this->get_parameter("publish_hz").as_double());
    const int period_ms = static_cast<int>(1000.0 / hz);
    timer_ = this->create_wall_timer(
        std::chrono::milliseconds(period_ms),
        std::bind(&BmsSimNode::publish, this));

    RCLCPP_INFO(this->get_logger(),
                "driver_bms_sim started: soc=%u%% min=%u%% period=%dms%s",
                soc_, min_soc_, period_ms,
                sim_bms_fault_enabled_
                    ? " [BMS FAULT SIM ENABLED: 6-scenario rotation]"
                    : "");
    if (sim_bms_fault_enabled_) {
      RCLCPP_WARN(this->get_logger(),
                  "BMS fault sim: hold=%ds recover=%ds per scenario (undervoltage -> "
                  "overvoltage -> overdischarge -> overcurrent -> short_circuit -> overtemperature)",
                  sim_bms_fault_hold_sec_, sim_bms_fault_recover_sec_);
    }
  }

 private:
  // 6 种 BMS 保护故障场景（顺序即轮换顺序；0=正常不参与轮换）
  enum class FaultScenario : int {
    UNDERVOLTAGE = 1,   // 低压保护
    OVERVOLTAGE,        // 过充/过压保护
    OVERDISCHARGE,      // 过放保护
    OVERCURRENT,        // 过流保护
    SHORT_CIRCUIT,      // 短路保护
    OVERTEMPERATURE,    // 过温保护
  };
  static constexpr int kFaultCount = 6;

  void publish() {
    robot_msgs::msg::BatteryStatus m;
    // ---- 健康基线：SOC 缓慢下降模拟放电（不低于 min_soc_，避免误报）----
    if (frame_count_ > 0 && (frame_count_ % drain_every_n_) == 0 && soc_ > min_soc_) {
      --soc_;
    }
    m.soc = soc_;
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

    // ---- 故障轮换：覆盖对应字段为极端值（其余保持健康基线）----
    // 动态读参数：支持 sim_alarm_control_node 远程 set_parameter 即时开/关，无需重启。
    if (this->get_parameter("sim_bms_fault_enabled").as_bool()) {
      apply_fault_scenario(m);
    }

    pub_->publish(m);
    ++frame_count_;
  }

  // 按 frame_count_（1Hz，等价于秒）计算当前场景与阶段：
  //   周期 cycle = hold + recover；前 hold 帧发故障值，后 recover 帧发正常值。
  //   场景索引 = (frame_count_ / cycle) % 6，顺序轮换 6 种保护。
  void apply_fault_scenario(robot_msgs::msg::BatteryStatus & m) {
    const int cycle = sim_bms_fault_hold_sec_ + sim_bms_fault_recover_sec_;
    if (cycle <= 0) return;
    const int phase = static_cast<int>(frame_count_ % static_cast<uint64_t>(cycle));
    if (phase >= sim_bms_fault_hold_sec_) {
      return;  // recover 期：保持健康基线 → 触发告警恢复上报
    }
    const int idx = static_cast<int>((frame_count_ / static_cast<uint64_t>(cycle)) % kFaultCount);
    switch (static_cast<FaultScenario>(idx + 1)) {
      case FaultScenario::UNDERVOLTAGE:
        m.voltage = 40.0f;          // < low_voltage_threshold(42V)
        break;
      case FaultScenario::OVERVOLTAGE:
        m.voltage = 54.5f;          // > high_voltage_threshold(52V)
        m.is_charging = true;
        m.current_a = -8.0f;        // 充电中
        break;
      case FaultScenario::OVERDISCHARGE:
        m.soc = 3;                  // < overdischarge_soc_threshold(5%)
        m.voltage = 41.0f;
        break;
      case FaultScenario::OVERCURRENT:
        m.current_a = 35.0f;        // ≥ overcurrent(30A) 且 < short(100A)
        break;
      case FaultScenario::SHORT_CIRCUIT:
        m.current_a = 120.0f;       // ≥ short_circuit(100A)
        m.voltage = 30.0f;          // 短路瞬间电压被拉低
        break;
      case FaultScenario::OVERTEMPERATURE:
        m.temperature = 65.0f;      // > high_temp_threshold(60°C)
        break;
    }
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
  bool sim_bms_fault_enabled_{false};
  int sim_bms_fault_hold_sec_{20};
  int sim_bms_fault_recover_sec_{12};
  uint64_t frame_count_{0};
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<BmsSimNode>());
  rclcpp::shutdown();
  return 0;
}
