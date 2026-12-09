// =============================================================================
// logger_node.cpp — 日志分级落盘 + 告警本地审计 + CRITICAL 云上行（架构 §9.3）
// -----------------------------------------------------------------------------
// 分层（接口裁决 D6）：本文件只做 ROS 适配——
//   - 订阅 /metrics（HealthStatus，各节点发布）→ 按状态分级落盘
//   - 订阅 /alarm/event（AlarmEvent，内部告警总线）→ 本地落盘；
//     其中 CRITICAL + ACTIVE 的告警提升发布到 /cloud/alarm（cloud_bridge 上行 MQTT）
//   写盘/轮转在 core/LogSink 里，本文件不写业务分支。
// =============================================================================
#include "rclcpp/rclcpp.hpp"
#include "service_logger/core/log_sink.hpp"

#include "robot_msgs/msg/health_status.hpp"
#include "robot_msgs/msg/alarm_event.hpp"

#include <string>

namespace service_logger {

using robot_msgs::msg::AlarmEvent;
using robot_msgs::msg::HealthStatus;
using core::LogLevel;
using core::LogSink;

// 把字符串级别配置转成枚举（非法值默认 INFO）
static LogLevel parse_level(const std::string & s) {
  if (s == "DEBUG") return LogLevel::DEBUG;
  if (s == "WARNING" || s == "WARN") return LogLevel::WARNING;
  if (s == "ERROR") return LogLevel::ERROR;
  return LogLevel::INFO;
}

class LoggerNode : public rclcpp::Node {
 public:
  LoggerNode() : Node("service_logger_node") {
    const std::string log_dir =
        this->declare_parameter<std::string>("log_dir", "/var/log/roto");
    const int max_size_mb =
        this->declare_parameter<int>("max_size_mb", 50);  // 架构：单文件 50MB
    const int max_files = this->declare_parameter<int>("max_files", 5);
    const std::string min_level_str =
        this->declare_parameter<std::string>("min_level", "INFO");

    sink_ = std::make_unique<LogSink>(
        log_dir, "cart.log",
        static_cast<uint64_t>(max_size_mb) * 1024 * 1024, max_files,
        parse_level(min_level_str));

    sub_metrics_ = this->create_subscription<HealthStatus>(
        "/metrics", 10,
        std::bind(&LoggerNode::on_metrics, this, std::placeholders::_1));

    sub_alarm_ = this->create_subscription<AlarmEvent>(
        "/alarm/event", 10,
        std::bind(&LoggerNode::on_alarm, this, std::placeholders::_1));

    pub_cloud_alarm_ = this->create_publisher<AlarmEvent>("/cloud/alarm", 10);

    RCLCPP_INFO(this->get_logger(),
                "service_logger started: dir=%s max_size=%dMB max_files=%d min_level=%s",
                log_dir.c_str(), max_size_mb, max_files, min_level_str.c_str());
  }

 private:
  void on_metrics(const HealthStatus::SharedPtr msg) {
    LogLevel lvl = LogLevel::INFO;
    switch (msg->state) {
      case HealthStatus::STATE_STARTING: lvl = LogLevel::DEBUG; break;
      case HealthStatus::STATE_READY: lvl = LogLevel::INFO; break;
      case HealthStatus::STATE_DEGRADED: lvl = LogLevel::WARNING; break;
      case HealthStatus::STATE_FAILED: lvl = LogLevel::ERROR; break;
      default: lvl = LogLevel::INFO; break;
    }
    char buf[128];
    std::snprintf(buf, sizeof(buf),
                  "cpu=%.1f%% mem=%uMB qdepth=%u timeouts=%u",
                  msg->cpu_percent, msg->mem_mb, msg->queue_depth,
                  msg->device_timeout_count);
    std::string m = std::string("node=") + msg->node_name + " " + buf +
                    " detail=" + msg->detail;
    sink_->log(lvl, "metrics", m);
  }

  void on_alarm(const AlarmEvent::SharedPtr msg) {
    LogLevel lvl = LogLevel::INFO;
    switch (msg->level) {
      case AlarmEvent::LEVEL_INFO: lvl = LogLevel::INFO; break;
      case AlarmEvent::LEVEL_WARNING: lvl = LogLevel::WARNING; break;
      case AlarmEvent::LEVEL_CRITICAL: lvl = LogLevel::ERROR; break;
      default: lvl = LogLevel::INFO; break;
    }
    std::string m = std::string("alarm_id=") + msg->alarm_id + " code=" +
                    msg->code + " status=" +
                    std::to_string(msg->status) + " " + msg->message;
    sink_->log(lvl, "alarm", m);

    // CRITICAL + ACTIVE → 提升到 /cloud/alarm 供 cloud_bridge 上行到云端
    if (msg->level == AlarmEvent::LEVEL_CRITICAL &&
        msg->status == AlarmEvent::STATUS_ACTIVE) {
      pub_cloud_alarm_->publish(*msg);
      RCLCPP_WARN(this->get_logger(),
                  "CRITICAL alarm elevated to /cloud/alarm: id=%s code=%s",
                  msg->alarm_id.c_str(), msg->code.c_str());
    }
  }

  std::unique_ptr<LogSink> sink_;
  rclcpp::Subscription<HealthStatus>::SharedPtr sub_metrics_;
  rclcpp::Subscription<AlarmEvent>::SharedPtr sub_alarm_;
  rclcpp::Publisher<AlarmEvent>::SharedPtr pub_cloud_alarm_;
};

}  // namespace service_logger

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<service_logger::LoggerNode>());
  rclcpp::shutdown();
  return 0;
}
