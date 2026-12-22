// ============================================================================
// driver_bms_node — PYLON 派能 BMS ROS2 节点壳（L2-HAL）
// ----------------------------------------------------------------------------
// 架构裁决 D6：协议/串口/解析全部在 core 纯 C++ 库（可脱离 ROS 单测），
// 本文件只做参数、线程编排、ROS 消息映射与告警边沿上报。
//
// 关键设计：
//  1. 阻塞式 RS485 事务跑在独立 worker 线程；/battery/status 由独立 1Hz
//     wall_timer 发布。二者解耦，保证 state_mgr 1500ms 驱动心跳超时内一定
//     能收到 BatteryStatus（即使一次串口事务最坏耗时 ~9s：3 次×3s 超时）。
//  2. 串口打不开 / 连续事务失败：link_online=false，timer 改发“固定健康”兜底
//     数据（用户决策），state_mgr 自检可通过；同时发 BMS_LINK_DOWN(WARNING)
//     告警保留可观测性，恢复后自动 CLEARED。
//  3. BMS 原生 bitfield 保护告警（电压/电流/alarm_state 三组）按 code 边沿
//     触发 ACTIVE/CLEARED 到 /alarm，与 app_alarm_warn 的数值阈值告警相比
//     更贴近固件权威判定；板端 launch 关闭 app_alarm_warn 的 BMS 阈值段防双发。
//  4. 电流方向转换：PYLON module_current 正=充电；BatteryStatus.current_a
//     正=放电，因此发布时取反。
// ============================================================================

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <string>
#include <thread>
#include <utility>

#include <rclcpp/rclcpp.hpp>

#include "robot_msgs/msg/alarm_event.hpp"
#include "robot_msgs/msg/battery_status.hpp"

#include "driver_bms/core/bms_analog.hpp"
#include "driver_bms/core/pylon_master.hpp"

namespace {

using robot_msgs::msg::AlarmEvent;
using robot_msgs::msg::BatteryStatus;
using driver_bms::bms::AlarmGrade;

uint8_t grade_to_level(AlarmGrade grade) {
  switch (grade) {
    case AlarmGrade::kInfo:
      return AlarmEvent::LEVEL_INFO;
    case AlarmGrade::kWarning:
      return AlarmEvent::LEVEL_WARNING;
    case AlarmGrade::kCritical:
      return AlarmEvent::LEVEL_CRITICAL;
  }
  return AlarmEvent::LEVEL_WARNING;
}

int64_t system_now_ms() {
  return std::chrono::duration_cast<std::chrono::milliseconds>(
             std::chrono::system_clock::now().time_since_epoch())
      .count();
}

uint64_t system_now_ns() {
  return static_cast<uint64_t>(
      std::chrono::duration_cast<std::chrono::nanoseconds>(
          std::chrono::system_clock::now().time_since_epoch())
          .count());
}

}  // namespace

class DriverBmsNode : public rclcpp::Node {
 public:
  DriverBmsNode() : rclcpp::Node("driver_bms") {
    // ---- 串口 / 协议参数 ----
    // 物理映射（2026-12-21 现场确认，12-22 补充）：port0=底盘、port1=遥控器、
    // port2/3=语音1/2、port4=BMS。CH9344 掉线重枚举后内核名会整体漂移
    // （实测 ttyCH9344USB4 -> ttyCH9344USB12，通道号=后缀 mod 8 不变），因此
    // /dev/cart_485_port4 与语义别名 /dev/cart_485_bms 由 udev/99-cart.rules 按
    // “物理 USB 口 3-1.4 + 通道号” 稳定绑定；节点连续失败后 close() 再重开该路径
    // 即可在重枚举后自恢复。
    port_ = this->declare_parameter<std::string>("serial_port", "/dev/cart_485_port4");
    baudrate_ = static_cast<uint32_t>(this->declare_parameter<int>("baudrate", 9600));
    slave_id_ = this->declare_parameter<int>("slave_id", 1);  // 2026-12-21 真机实测 BMS 从站地址=1（旧文档/配置误写为 2）
    poll_hz_ = this->declare_parameter<double>("poll_hz", 1.0);
    publish_hz_ = this->declare_parameter<double>("publish_hz", 1.0);
    request_timeout_ms_ = this->declare_parameter<int>("request_timeout_ms", 3000);
    retries_ = this->declare_parameter<int>("retries", 2);
    retry_delay_ms_ = this->declare_parameter<int>("retry_delay_ms", 300);
    reconnect_interval_ms_ = this->declare_parameter<int>("reconnect_interval_ms", 3000);
    max_link_failures_ = this->declare_parameter<int>("max_link_failures", 3);

    // BMS 固件未置 alarm_state.bit7 时，用 SOC 阈值补一条同码低电量 WARNING。
    // 真实 US3000 在 SOC≈8% 时仍可能只置 UVP/LED，因此默认 10% 兜底运营告警。
    low_soc_threshold_percent_ =
        this->declare_parameter<int>("low_soc_threshold_percent", 10);
    low_soc_clear_hysteresis_percent_ =
        this->declare_parameter<int>("low_soc_clear_hysteresis_percent", 2);
    low_soc_threshold_percent_ =
        std::clamp(low_soc_threshold_percent_, 0, 100);
    low_soc_clear_hysteresis_percent_ =
        std::clamp(low_soc_clear_hysteresis_percent_, 0, 20);

    // ---- 云端/拓扑标识 ----
    module_id_ = this->declare_parameter<std::string>("module_id", "BMS-01");
    cart_id_ = this->declare_parameter<std::string>("cart_id", "cart-0000001");

    // ---- 串口不可用时的固定健康兜底数据（保证 state_mgr 心跳/自检通过）----
    fallback_soc_ = static_cast<uint8_t>(this->declare_parameter<int>("fallback_soc", 80));
    fallback_voltage_ = static_cast<float>(this->declare_parameter<double>("fallback_voltage", 48.0));
    fallback_temperature_ =
        static_cast<float>(this->declare_parameter<double>("fallback_temperature", 25.0));
    // ROS BatteryStatus 方向：正=放电，故默认 +5A 表示轻载放电
    fallback_current_a_ =
        static_cast<float>(this->declare_parameter<double>("fallback_current_a", 5.0));
    fallback_health_ = static_cast<uint8_t>(this->declare_parameter<int>("fallback_health", 100));

    pub_battery_ = this->create_publisher<BatteryStatus>("/battery/status", 10);
    pub_alarm_ = this->create_publisher<AlarmEvent>("/alarm", 10);

    driver_bms::pylon::PylonMasterConfig cfg;
    cfg.port = port_;
    cfg.baudrate = baudrate_;
    cfg.timeout_ms = request_timeout_ms_;
    cfg.retries = retries_;
    cfg.retry_delay_ms = retry_delay_ms_;
    cfg.slave_id = static_cast<uint8_t>(slave_id_);
    master_ = std::make_unique<driver_bms::pylon::PylonMaster>(cfg);

    // 保活发布 timer：与 worker 的阻塞事务解耦
    const double pub_hz = std::max(0.1, publish_hz_);
    const auto pub_period =
        std::chrono::milliseconds(static_cast<int>(1000.0 / pub_hz));
    pub_timer_ = this->create_wall_timer(
        pub_period, std::bind(&DriverBmsNode::publish_tick, this));

    worker_ = std::thread(&DriverBmsNode::worker_loop, this);

    RCLCPP_INFO(this->get_logger(),
                "driver_bms started: %s @ %u 8N1 slave=%d poll=%.1fHz pub=%.1fHz",
                port_.c_str(), baudrate_, slave_id_, poll_hz_, publish_hz_);
  }

  ~DriverBmsNode() override {
    running_.store(false);
    if (worker_.joinable()) worker_.join();
  }

 private:
  // ------------------------------------------------------------------
  // worker：周期事务读取 BMS，维护链路状态与原生告警边沿
  // ------------------------------------------------------------------
  void worker_loop() {
    int open_fail_count = 0;
    while (running_.load()) {
      if (!master_->is_open()) {
        std::string err;
        if (master_->open(&err)) {
          open_fail_count = 0;
          RCLCPP_INFO(this->get_logger(), "BMS serial opened: %s", err.empty() ? port_.c_str() : err.c_str());
        } else {
          ++open_fail_count;
          RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                               "BMS open failed (%d): %s -> using fixed healthy fallback data",
                               open_fail_count, err.c_str());
          if (open_fail_count >= max_link_failures_) {
            raise_link_down("serial open failed: " + err);
          }
          sleep_interruptible(reconnect_interval_ms_);
          continue;
        }
      }

      driver_bms::bms::BmsAnalogData data;
      std::string err;
      if (master_->read_analog(data, err)) {
        consecutive_failures_ = 0;
        const bool was_online = link_online_.exchange(true);
        {
          std::lock_guard<std::mutex> lock(data_mtx_);
          latest_ = std::move(data);
          have_data_ = true;
        }
        if (!was_online) {
          RCLCPP_INFO(this->get_logger(), "BMS link ONLINE, real telemetry publishing");
        }
        clear_link_down_if_any();
        reconcile_alarms(latest_snapshot());
      } else {
        ++consecutive_failures_;
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 3000,
                             "BMS transaction failed (%d/%d): %s",
                             consecutive_failures_, max_link_failures_, err.c_str());
        if (consecutive_failures_ >= max_link_failures_) {
          raise_link_down("transaction failed: " + err);
          master_->close();  // 下一轮重新 open，清理可能的脏 fd 状态
          consecutive_failures_ = 0;
        }
      }

      const double hz = std::max(0.1, poll_hz_);
      sleep_interruptible(static_cast<int>(1000.0 / hz));
    }
  }

  // 取一份最新数据快照（供告警解码，避免长时间持锁）
  driver_bms::bms::BmsAnalogData latest_snapshot() {
    std::lock_guard<std::mutex> lock(data_mtx_);
    return latest_;
  }

  // ------------------------------------------------------------------
  // 原生 bitfield 告警：按 code 做 ACTIVE/CLEARED 边沿跟踪
  // ------------------------------------------------------------------
  void reconcile_alarms(const driver_bms::bms::BmsAnalogData & data) {
    auto current = driver_bms::bms::decode_active_alarms(data);

    // 与原生 BMS_SYS_LOW_SOC(alarm_state.bit7) 共用同一稳定码；原生位置位时
    // append 函数会去重，未置位且 SOC 低于阈值时合成 WARNING。
    const driver_bms::bms::LowSocThresholdPolicy low_soc_policy{
        static_cast<float>(low_soc_threshold_percent_),
        static_cast<float>(low_soc_clear_hysteresis_percent_)};
    const bool low_soc_already_active =
        active_alarms_.find(driver_bms::bms::kLowSocAlarmCode) != active_alarms_.end();
    driver_bms::bms::append_synthetic_low_soc_alarm(
        &current, data, low_soc_policy, low_soc_already_active);

    std::set<std::string> seen;

    for (const auto & a : current) {
      seen.insert(a.code);
      if (active_alarms_.find(a.code) == active_alarms_.end()) {
        active_alarms_[a.code] = a;
        publish_alarm(a.code, grade_to_level(a.grade), a.message,
                      AlarmEvent::STATUS_ACTIVE);
        RCLCPP_WARN(this->get_logger(), "BMS ALARM ACTIVE %s: %s",
                    a.code.c_str(), a.message.c_str());
      }
    }

    for (auto it = active_alarms_.begin(); it != active_alarms_.end();) {
      if (seen.find(it->first) == seen.end()) {
        publish_alarm(it->first, grade_to_level(it->second.grade),
                      it->second.message + " 已恢复", AlarmEvent::STATUS_CLEARED);
        RCLCPP_INFO(this->get_logger(), "BMS ALARM CLEARED %s", it->first.c_str());
        it = active_alarms_.erase(it);
      } else {
        ++it;
      }
    }
  }

  void raise_link_down(const std::string & reason) {
    link_online_.store(false);
    if (!link_alarm_reported_) {
      link_alarm_reported_ = true;
      RCLCPP_ERROR(this->get_logger(), "BMS LINK DOWN: %s -> publishing BMS_LINK_DOWN",
                   reason.c_str());
      publish_alarm("BMS_LINK_DOWN", AlarmEvent::LEVEL_WARNING,
                    "BMS 通信中断，已切换固定健康数据兜底：" + reason,
                    AlarmEvent::STATUS_ACTIVE);
    }
  }

  void clear_link_down_if_any() {
    if (link_alarm_reported_) {
      link_alarm_reported_ = false;
      RCLCPP_INFO(this->get_logger(), "BMS LINK RECOVERED -> clearing BMS_LINK_DOWN");
      publish_alarm("BMS_LINK_DOWN", AlarmEvent::LEVEL_WARNING,
                    "BMS 通信已恢复，真实遥测上线", AlarmEvent::STATUS_CLEARED);
    }
  }

  // ------------------------------------------------------------------
  // 1Hz 保活发布：在线用真实数据，离线/无数据用固定健康兜底
  // ------------------------------------------------------------------
  void publish_tick() {
    BatteryStatus msg;
    const bool online = link_online_.load();

    driver_bms::bms::BmsAnalogData data;
    bool have = false;
    {
      std::lock_guard<std::mutex> lock(data_mtx_);
      data = latest_;
      have = have_data_;
    }

    if (online && have) {
      if (data.soc.has_value()) {
        int soc = static_cast<int>(std::lround(*data.soc));
        msg.soc = static_cast<uint8_t>(std::clamp(soc, 0, 100));
      } else {
        msg.soc = fallback_soc_;
      }
      msg.voltage = data.module_voltage.value_or(fallback_voltage_);

      // 方向取反：PYLON 正=充电 → ROS 正=放电
      if (data.module_current.has_value()) {
        msg.current_a = static_cast<float>(-(*data.module_current));
        msg.is_charging = (*data.module_current > 0.0f);
      } else {
        msg.current_a = fallback_current_a_;
        msg.is_charging = false;
      }

      msg.temperature = data.max_temperature().value_or(-127.0f);
      msg.health = data.soh.has_value()
                       ? static_cast<uint8_t>(std::clamp(static_cast<int>(*data.soh), 0, 100))
                       : 0xFF;  // 0xFF=未知
    } else {
      msg.soc = fallback_soc_;
      msg.voltage = fallback_voltage_;
      msg.current_a = fallback_current_a_;
      msg.temperature = fallback_temperature_;
      msg.is_charging = false;
      msg.health = fallback_health_;
    }

    msg.source = BatteryStatus::SOURCE_BMS;
    pub_battery_->publish(msg);
  }

  // ------------------------------------------------------------------
  // /alarm 发布（字段填充与 app_alarm_warn_node 保持一致）
  // ------------------------------------------------------------------
  void publish_alarm(const std::string & code, uint8_t level,
                     const std::string & text, uint8_t status) {
    AlarmEvent alarm;
    const int64_t ts_ms = system_now_ms();
    const uint64_t ns = system_now_ns();
    alarm.header.timestamp_ms = ts_ms;
    alarm.header.protocol_version = "1.3";
    alarm.header.cart_id = cart_id_;
    alarm.header.msg_id = cart_id_ + "-bms-" + code + "-" + std::to_string(ns);
    alarm.alarm_id = code + "_" + std::to_string(ns);
    alarm.module_id = module_id_;
    alarm.level = level;
    alarm.code = code;
    alarm.status = status;
    alarm.message = text;
    pub_alarm_->publish(alarm);
  }

  void sleep_interruptible(int total_ms) {
    constexpr int kStepMs = 50;
    int waited = 0;
    while (running_.load() && waited < total_ms) {
      std::this_thread::sleep_for(std::chrono::milliseconds(kStepMs));
      waited += kStepMs;
    }
  }

  // ---- 参数 ----
  std::string port_;
  uint32_t baudrate_{9600};
  int slave_id_{1};
  double poll_hz_{1.0};
  double publish_hz_{1.0};
  int request_timeout_ms_{3000};
  int retries_{2};
  int retry_delay_ms_{300};
  int reconnect_interval_ms_{3000};
  int max_link_failures_{3};
  int low_soc_threshold_percent_{10};
  int low_soc_clear_hysteresis_percent_{2};
  std::string module_id_;
  std::string cart_id_;
  uint8_t fallback_soc_{80};
  float fallback_voltage_{48.0f};
  float fallback_temperature_{25.0f};
  float fallback_current_a_{5.0f};
  uint8_t fallback_health_{100};

  // ---- ROS ----
  rclcpp::Publisher<BatteryStatus>::SharedPtr pub_battery_;
  rclcpp::Publisher<AlarmEvent>::SharedPtr pub_alarm_;
  rclcpp::TimerBase::SharedPtr pub_timer_;

  // ---- 协议/线程 ----
  std::unique_ptr<driver_bms::pylon::PylonMaster> master_;
  std::thread worker_;
  std::atomic<bool> running_{true};
  std::atomic<bool> link_online_{false};

  std::mutex data_mtx_;
  driver_bms::bms::BmsAnalogData latest_;
  bool have_data_{false};

  // 仅 worker 线程访问，无需加锁
  int consecutive_failures_{0};
  bool link_alarm_reported_{false};
  std::map<std::string, driver_bms::bms::DecodedAlarm> active_alarms_;
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<DriverBmsNode>());
  rclcpp::shutdown();
  return 0;
}
