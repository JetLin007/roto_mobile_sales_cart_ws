#include "rclcpp/rclcpp.hpp"
#include "robot_msgs/msg/battery_status.hpp"
#include "robot_msgs/msg/chassis_status.hpp"
#include "robot_msgs/msg/alarm_event.hpp"
#include "std_msgs/msg/u_int8.hpp"

#include <cmath>
#include <map>
#include <set>
#include <string>
#include <vector>

/**
 * @brief 告警管理节点
 *
 * 监控电池/底盘/超声波状态，异常时发布 AlarmEvent 到 /alarm
 */
class AlarmWarnNode : public rclcpp::Node {
public:
  AlarmWarnNode() : Node("app_alarm_warn") {
    this->declare_parameter("low_soc_threshold", 20);
    this->declare_parameter("high_temp_threshold", 60.0f);  // °C
    this->declare_parameter("ultrasonic_warn_cm", 30);
    this->declare_parameter<std::string>("cart_id", "cart-0000001");
    // ---- BMS 保护告警阈值（48V 系统；与 bms_sim 故障场景的极端值对齐）----
    this->declare_parameter<int>("overdischarge_soc_threshold", 5);   // SOC 低于此 → 过放保护 1005
    this->declare_parameter<double>("low_voltage_threshold", 42.0);   // V 低于此 → 低压保护 1003
    this->declare_parameter<double>("high_voltage_threshold", 52.0);  // V 高于此 → 过充/过压保护 1004
    this->declare_parameter<double>("overcurrent_threshold_a", 30.0); // |I| ≥ 此且 < 短路阈值 → 过流保护 1006
    this->declare_parameter<double>("short_circuit_current_a", 100.0);// |I| ≥ 此 → 短路保护 1007
    // 是否启用基于 BatteryStatus 数值的 1001~1007 阈值告警。
    // 真实板端由 driver_bms 上报协议原生 bitfield 保护告警（BMS_* 语义码），
    // launch_board 置 false 避免同一故障双发；仿真/无 BMS 原生驱动场景保持 true。
    this->declare_parameter<bool>("enable_bms_threshold_alarms", true);
    cart_id_ = this->get_parameter("cart_id").as_string();

    sub_bms_ = this->create_subscription<robot_msgs::msg::BatteryStatus>(
      "/battery/status", 10,
      std::bind(&AlarmWarnNode::bms_callback, this, std::placeholders::_1));

    sub_chassis_ = this->create_subscription<robot_msgs::msg::ChassisStatus>(
      "/chassis/status", 10,
      std::bind(&AlarmWarnNode::chassis_callback, this, std::placeholders::_1));

    sub_ultrasonic_front_ = this->create_subscription<std_msgs::msg::UInt8>(
      "/ultrasonic/front", 10,
      std::bind(&AlarmWarnNode::ultrasonic_front_callback, this, std::placeholders::_1));

    sub_ultrasonic_rear_ = this->create_subscription<std_msgs::msg::UInt8>(
      "/ultrasonic/rear", 10,
      std::bind(&AlarmWarnNode::ultrasonic_rear_callback, this, std::placeholders::_1));

    pub_alarm_ = this->create_publisher<robot_msgs::msg::AlarmEvent>("/alarm", 10);

    // ---- 模拟告警（联调期让 alarm/notify 通道活跃可见；生产环境置 false）----
    // 定时器始终创建，回调内动态读 sim_alarm_enabled：false 时跳过不发。
    // 支持 sim_alarm_control_node 远程 set_parameter 即时开/关，无需重启节点。
    this->declare_parameter<bool>("sim_alarm_enabled", true);
    this->declare_parameter<int>("sim_alarm_interval_sec", 60);
    // SIM_ALARM_ON 时一次性注入全部 BMS 保护告警（burst 模式）：让云端立即看到完整电源异常面板
    this->declare_parameter<bool>("sim_bms_burst", false);
    {
      int interval = this->get_parameter("sim_alarm_interval_sec").as_int();
      if (interval < 5) interval = 5;  // 防抖窗口 5s，间隔不得小于此
      sim_alarm_timer_ = this->create_wall_timer(
          std::chrono::seconds(interval),
          std::bind(&AlarmWarnNode::publish_sim_alarm, this));
      RCLCPP_INFO(this->get_logger(), "sim_alarm timer every %ds (sim_alarm_enabled controls output)", interval);
    }

    // ---- 模拟异常开启时，按固定频率持续重发当前激活告警 ----
    // 让云端持续收到上报（而非仅 ON/OFF 瞬间各一次）；默认 10s 一次，可远程调参。
    this->declare_parameter<int>("sim_bms_republish_interval_ms", 10000);
    create_republish_timer(this->get_parameter("sim_bms_republish_interval_ms").as_int());

    // sim_bms_burst 参数回调：远程开关 BMS 全量告警注入（由 sim_alarm_control_node 触发）
    param_cb_handle_ = this->add_on_set_parameters_callback(
        [this](const std::vector<rclcpp::Parameter> & params) {
          rcl_interfaces::msg::SetParametersResult result;
          result.successful = true;
          for (const auto & p : params) {
            if (p.get_name() == "sim_bms_burst") {
              bool on = p.as_bool();
              if (on != burst_active_) {
                burst_active_ = on;
                burst_bms_alarms(on);
              }
            }
            if (p.get_name() == "sim_bms_republish_interval_ms") {
              if (republish_timer_) republish_timer_->cancel();
              create_republish_timer(p.as_int());
            }
          }
          return result;
        });

    RCLCPP_INFO(this->get_logger(), "app_alarm_warn started");
  }

private:
  // BMS 保护告警：覆盖低电/过温/低压/过压/过放/过流/短路 7 种。
  // 用 active_bms_alarms_ 跟踪当前激活的告警：条件满足且未激活 → 发 ACTIVE；
  // 条件消除且曾激活 → 发 CLEARED 恢复上报（绕过防抖，立即通知云端解除）。
  // 区间互斥避免语义重叠：低电=[od,low_soc)、过放=[0,od)；过流=[oc,sc)、短路=[sc,∞)。
  void bms_callback(const robot_msgs::msg::BatteryStatus::SharedPtr msg) {
    if (burst_active_) return;  // burst 模式下由 burst 统一管理 BMS 告警，跳过数据驱动避免重复
    // 板端真实 BMS 由 driver_bms 协议原生 bitfield 告警负责，关闭数值阈值段防双发
    if (!this->get_parameter("enable_bms_threshold_alarms").as_bool()) return;
    using A = robot_msgs::msg::AlarmEvent;
    const int low_soc = get_parameter("low_soc_threshold").as_int();
    const int od_soc = get_parameter("overdischarge_soc_threshold").as_int();
    const double high_temp = get_parameter("high_temp_threshold").as_double();
    const double low_v = get_parameter("low_voltage_threshold").as_double();
    const double high_v = get_parameter("high_voltage_threshold").as_double();
    const double oc_a = get_parameter("overcurrent_threshold_a").as_double();
    const double sc_a = get_parameter("short_circuit_current_a").as_double();

    const bool temp_valid = msg->temperature > -127.0f;
    const double cur = std::fabs(static_cast<double>(msg->current_a));

    struct Cond {
      const char * code; uint8_t level; bool active; std::string text;
    };
    const std::vector<Cond> conds = {
      {"1001", A::LEVEL_WARNING,
       (msg->soc >= od_soc && msg->soc < low_soc),
       "低电量: " + std::to_string(msg->soc) + "%"},
      {"1002", A::LEVEL_CRITICAL,
       (temp_valid && msg->temperature > high_temp),
       "过温保护: " + std::to_string(msg->temperature) + "C"},
      {"1003", A::LEVEL_CRITICAL,
       (msg->voltage < low_v),
       "低压保护: " + std::to_string(msg->voltage) + "V"},
      {"1004", A::LEVEL_CRITICAL,
       (msg->voltage > high_v),
       "过充/过压保护: " + std::to_string(msg->voltage) + "V"},
      {"1005", A::LEVEL_CRITICAL,
       (msg->soc < od_soc),
       "过放保护: SOC=" + std::to_string(msg->soc) + "%"},
      {"1006", A::LEVEL_CRITICAL,
       (cur >= oc_a && cur < sc_a),
       "过流保护: " + std::to_string(cur) + "A"},
      {"1007", A::LEVEL_CRITICAL,
       (cur >= sc_a),
       "短路保护: " + std::to_string(cur) + "A"},
    };

    for (const auto & c : conds) {
      if (c.active) {
        if (active_bms_alarms_.insert(c.code).second) {  // 新触发
          publish_alarm(c.code, c.level, "driver_rs485_dev", c.text,
                        A::STATUS_ACTIVE, /*debounce=*/true);
        }
      } else if (active_bms_alarms_.erase(c.code) > 0) {  // 刚恢复
        publish_alarm(c.code, c.level, "driver_rs485_dev", c.text + " 已恢复",
                      A::STATUS_CLEARED, /*debounce=*/false);
      }
    }
  }

  // BMS 全量注入告警表（code / 级别 / ACTIVE 文案 / CLEARED 文案），
  // message 带 当前值/阈值/保护动作/处置建议；burst 注入与周期重发共用此表。
  struct BurstItem { const char * code; uint8_t level; const char * active; const char * cleared; };
  static const std::vector<BurstItem> & burst_items() {
    using A = robot_msgs::msg::AlarmEvent;
    static const std::vector<BurstItem> items = {
      {"1001", A::LEVEL_WARNING,
       "低电量提醒：SOC=12%，低于预警阈值 20%，请及时补能",
       "低电量已解除：SOC 恢复至正常区间"},
      {"1002", A::LEVEL_CRITICAL,
       "过温保护触发：电池温度 65.0°C > 阈值 60.0°C，已降功率运行，请立即通风散热",
       "过温保护已解除：电池温度恢复正常"},
      {"1003", A::LEVEL_CRITICAL,
       "低压保护触发：当前电压 38.5V < 阈值 42.0V，已切断放电回路，请立即充电",
       "低压保护已解除：母线电压恢复正常"},
      {"1004", A::LEVEL_CRITICAL,
       "过充/过压保护触发：当前电压 54.5V > 阈值 52.0V，已切断充电回路，请检查充电器",
       "过压保护已解除：母线电压恢复正常"},
      {"1005", A::LEVEL_CRITICAL,
       "过放保护触发：SOC=3% < 阈值 5%，已禁止放电输出，请立即充电",
       "过放保护已解除：SOC 恢复正常"},
      {"1006", A::LEVEL_CRITICAL,
       "过流保护触发：电流 35.0A ≥ 阈值 30.0A，已启动限流，请检查负载是否短路",
       "过流保护已解除：电流恢复正常"},
      {"1007", A::LEVEL_CRITICAL,
       "短路保护触发：电流 120.0A ≥ 阈值 100.0A，已紧急切断输出，请排查线束与负载",
       "短路保护已解除：回路电流恢复正常"},
    };
    return items;
  }

  // 创建/重建周期重发定时器（ms）；下限 200ms 防刷爆。
  void create_republish_timer(int ms) {
    if (ms < 200) ms = 200;
    republish_timer_ = this->create_wall_timer(
        std::chrono::milliseconds(ms),
        std::bind(&AlarmWarnNode::republish_active_alarms, this));
    RCLCPP_INFO(this->get_logger(),
                "sim_bms republish timer every %dms (only emits while sim_bms_burst=true)", ms);
  }

  // 模拟异常开启期间，按固定频率重发当前激活的 BMS 告警（ACTIVE），
  // 让云端持续收到上报（而非仅 ON/OFF 瞬间各一次）。debounce=false 绕过 5s 防抖。
  void republish_active_alarms() {
    if (!burst_active_) return;
    using A = robot_msgs::msg::AlarmEvent;
    for (const auto & it : burst_items()) {
      if (active_bms_alarms_.count(it.code) == 0) continue;  // 仅重发仍激活的
      publish_alarm(it.code, it.level, "driver_rs485_dev",
                    it.active, A::STATUS_ACTIVE, /*debounce=*/false);
    }
  }

  // SIM 模式：一次性注入/清除全部 BMS 保护告警。
  // 由 sim_alarm_control_node 通过 sim_bms_burst 参数远程触发，让云端立即看到完整电源异常面板；
  // 注入后由 republish_active_alarms 按 sim_bms_republish_interval_ms 持续重发。
  void burst_bms_alarms(bool on) {
    using A = robot_msgs::msg::AlarmEvent;
    const auto & items = burst_items();
    if (on) {
      active_bms_alarms_.clear();  // burst 接管，重置数据驱动的跟踪态
      for (const auto & it : items) {
        active_bms_alarms_.insert(it.code);
        publish_alarm(it.code, it.level, "driver_rs485_dev",
                      it.active, A::STATUS_ACTIVE, /*debounce=*/false);
      }
      RCLCPP_WARN(this->get_logger(), "SIM BMS burst ON: %zu 条电源告警已注入 (ACTIVE)", items.size());
    } else {
      for (const auto & it : items) {
        if (active_bms_alarms_.erase(it.code) > 0) {
          publish_alarm(it.code, it.level, "driver_rs485_dev",
                        it.cleared, A::STATUS_CLEARED, /*debounce=*/false);
        }
      }
      RCLCPP_INFO(this->get_logger(), "SIM BMS burst OFF: 电源告警已清除，数据驱动检测恢复");
    }
  }

  void chassis_callback(const robot_msgs::msg::ChassisStatus::SharedPtr msg) {
    if (msg->mode == robot_msgs::msg::ChassisStatus::MODE_FAULT) {
      publish_alarm("2003", robot_msgs::msg::AlarmEvent::LEVEL_CRITICAL,
        "driver_chassis_rs485", "Chassis FAULT, code=" + std::to_string(msg->fault_code));
    }
  }

  void ultrasonic_front_callback(const std_msgs::msg::UInt8::SharedPtr msg) {
    int warn_cm = static_cast<int>(get_parameter("ultrasonic_warn_cm").as_int());
    if (msg->data > 0 && msg->data < static_cast<uint8_t>(warn_cm)) {
      publish_alarm("2001", robot_msgs::msg::AlarmEvent::LEVEL_WARNING,
        "driver_chassis_rs485", "Front obstacle: " + std::to_string(msg->data) + "cm");
    }
  }

  void ultrasonic_rear_callback(const std_msgs::msg::UInt8::SharedPtr msg) {
    int warn_cm = static_cast<int>(get_parameter("ultrasonic_warn_cm").as_int());
    if (msg->data > 0 && msg->data < static_cast<uint8_t>(warn_cm)) {
      publish_alarm("2002", robot_msgs::msg::AlarmEvent::LEVEL_WARNING,
        "driver_chassis_rs485", "Rear obstacle: " + std::to_string(msg->data) + "cm");
    }
  }

  void publish_alarm(const std::string & code, uint8_t level,
                     const std::string & module_id, const std::string & msg,
                     uint8_t status = robot_msgs::msg::AlarmEvent::STATUS_ACTIVE,
                     bool debounce = true)
  {
    using A = robot_msgs::msg::AlarmEvent;
    // 防抖：相同告警 5s 内不重复（恢复上报 STATUS_CLEARED 绕过防抖，立即通知云端解除）
    if (debounce) {
      uint64_t key = (static_cast<uint64_t>(std::hash<std::string>{}(code)) << 32) | level;
      auto now = this->now().nanoseconds();
      auto it = last_alarm_time_.find(key);
      if (it != last_alarm_time_.end() && (now - it->second) < 5000000000LL) {
        return;  // 5s 内不重复
      }
      last_alarm_time_[key] = now;
    }

    robot_msgs::msg::AlarmEvent alarm;
    alarm.header.timestamp_ms = static_cast<int64_t>(this->now().seconds() * 1000);
    alarm.header.protocol_version = "1.3";
    alarm.header.cart_id = cart_id_;
    alarm.header.msg_id = cart_id_ + "-alarm-" + std::to_string(this->now().nanoseconds());
    alarm.alarm_id = code + "_" + std::to_string(this->now().nanoseconds());
    alarm.module_id = module_id;
    alarm.level = level;
    alarm.code = code;
    alarm.status = status;
    alarm.message = msg;
    pub_alarm_->publish(alarm);
    RCLCPP_WARN(this->get_logger(), "ALARM [%s] L%d %s: %s - %s",
      code.c_str(), level,
      status == A::STATUS_CLEARED ? "CLEARED" : "ACTIVE",
      module_id.c_str(), msg.c_str());
  }

  // 联调用模拟告警：轮换不同 code/级别，让云端看到 alarm/notify 通道活跃且类型多样。
  // 真实硬件接入后置 sim_alarm_enabled:=false，仅保留 bms/chassis/ultrasonic 的真实告警。
  void publish_sim_alarm() {
    // 动态读开关：远程 set_parameter 设为 false 时立即停发，无需重启节点。
    if (!this->get_parameter("sim_alarm_enabled").as_bool()) return;
    using robot_msgs::msg::AlarmEvent;
    struct SimAlarm { const char * code; uint8_t level; const char * module; const char * text; };
    static const SimAlarm kSims[] = {
      {"9001", AlarmEvent::LEVEL_INFO,    "MERCH-01",  "低库存提醒：COLA-330 库存不足，建议补货"},
      {"9002", AlarmEvent::LEVEL_INFO,    "cart",      "定期自检完成：全车外设在线，状态正常"},
      {"9003", AlarmEvent::LEVEL_WARNING, "VOICE-02",  "模拟告警：语音模块-02 通信中断（联调模拟）"},
      {"9004", AlarmEvent::LEVEL_INFO,    "COFFEE-01", "补货建议：咖啡豆余量偏低"},
    };
    const size_t n = sizeof(kSims) / sizeof(kSims[0]);
    const auto & a = kSims[sim_alarm_index_++ % n];
    publish_alarm(a.code, a.level, a.module, a.text);
  }

  rclcpp::Subscription<robot_msgs::msg::BatteryStatus>::SharedPtr sub_bms_;
  rclcpp::Subscription<robot_msgs::msg::ChassisStatus>::SharedPtr sub_chassis_;
  rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr sub_ultrasonic_front_;
  rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr sub_ultrasonic_rear_;
  rclcpp::Publisher<robot_msgs::msg::AlarmEvent>::SharedPtr pub_alarm_;
  rclcpp::TimerBase::SharedPtr sim_alarm_timer_;
  rclcpp::TimerBase::SharedPtr republish_timer_;  // 模拟异常开启时周期重发激活告警
  size_t sim_alarm_index_{0};
  std::string cart_id_;
  std::map<uint64_t, int64_t> last_alarm_time_;
  std::set<std::string> active_bms_alarms_;  // 当前激活的 BMS 告警 code（触发/恢复跟踪）
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_handle_;
  bool burst_active_{false};  // BMS 全量注入模式：true 时跳过数据驱动检测
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<AlarmWarnNode>());
  rclcpp::shutdown();
  return 0;
}
