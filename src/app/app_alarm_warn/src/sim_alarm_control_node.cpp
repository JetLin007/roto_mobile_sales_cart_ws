// =============================================================================
// sim_alarm_control_node.cpp — 模拟异常告警远程开关（联调专用）
// -----------------------------------------------------------------------------
// 接收 PC 端经云端下发的 cmd/device：
//   command = SIM_ALARM_ON  (5) / SIM_ALARM_OFF (6) → 模拟告警开关命令
//   真正的开/关意图由 payload 的 enable 字段决定（UI 每次操作连发 5+6 一对，两条 enable 相同），
//   本节点以 enable 为准 apply，不依赖 command 脉冲、不做防抖。
// 通过 set_parameters 远程控制两个下游节点，数据驱动、无需重启：
//   - driver_bms:   sim_bms_fault_enabled  → BMS 数据变异常/恢复
//                   → app_alarm_warn 自然触发 ACTIVE / 发 CLEARED
//   - app_alarm_warn: sim_alarm_enabled    → 周期自检告警(9001-9004)发送/停发
// 生产环境不部署本节点（launch_board 不含此节点）。
// =============================================================================
#include "rclcpp/rclcpp.hpp"
#include "rclcpp/parameter_client.hpp"
#include "robot_msgs/msg/device_command.hpp"

#include <memory>
#include <string>

class SimAlarmControlNode : public rclcpp::Node {
 public:
  SimAlarmControlNode() : Node("sim_alarm_control") {
    this->declare_parameter<std::string>("bms_node_name", "/driver_bms");
    this->declare_parameter<std::string>("alarm_node_name", "/app_alarm_warn");
    bms_node_name_ = this->get_parameter("bms_node_name").as_string();
    alarm_node_name_ = this->get_parameter("alarm_node_name").as_string();

    sub_device_ = this->create_subscription<robot_msgs::msg::DeviceCommand>(
        "/device/command", 10,
        std::bind(&SimAlarmControlNode::on_device, this, std::placeholders::_1));

    params_bms_ = std::make_shared<rclcpp::AsyncParametersClient>(
        this, bms_node_name_);
    params_alarm_ = std::make_shared<rclcpp::AsyncParametersClient>(
        this, alarm_node_name_);

    RCLCPP_INFO(this->get_logger(),
                "sim_alarm_control started: /device/command SIM_ALARM_ON(5)/OFF(6) "
                "以 enable 字段为准 -> bms=%s alarm=%s",
                bms_node_name_.c_str(), alarm_node_name_.c_str());
  }

 private:
  void on_device(const robot_msgs::msg::DeviceCommand::SharedPtr msg) {
    using D = robot_msgs::msg::DeviceCommand;
    // 仅处理模拟告警开关命令；其余命令（SET_TEMPERATURE 等）由其他订阅者处理。
    if (msg->command != D::CMD_SIM_ALARM_ON && msg->command != D::CMD_SIM_ALARM_OFF) {
      return;
    }
    // UI 每次操作连发 ON(5)+OFF(6) 一对，两条 enable 相同，真正的开/关意图在 enable 字段。
    // 以 enable 为准 apply（幂等），不再依赖 command 脉冲、不做防抖。
    RCLCPP_WARN(this->get_logger(),
                "SIM_ALARM %s requested (target=%s module=%s operator=%s enable=%d)",
                msg->enable ? "ON" : "OFF",
                msg->target.c_str(), msg->module_id.c_str(), msg->operator_id.c_str(),
                msg->enable);
    apply(msg->enable);
  }

  // 异步 fire-and-forget：不在回调里 wait future，避免 executor 死锁。
  void apply(bool enable) {
    using rclcpp::Parameter;
    params_bms_->set_parameters({Parameter("sim_bms_fault_enabled", enable)});
    // alarm 节点一次推两个参数：周期告警开关 + BMS 全量突发注入（让云端立即看到完整电源异常面板）
    params_alarm_->set_parameters({
        Parameter("sim_alarm_enabled", enable),
        Parameter("sim_bms_burst", enable)});
    RCLCPP_INFO(this->get_logger(),
                "set_parameters dispatched: bms.sim_bms_fault_enabled=%d, "
                "alarm.sim_alarm_enabled=%d, alarm.sim_bms_burst=%d",
                enable, enable, enable);
  }

  rclcpp::Subscription<robot_msgs::msg::DeviceCommand>::SharedPtr sub_device_;
  rclcpp::AsyncParametersClient::SharedPtr params_bms_;
  rclcpp::AsyncParametersClient::SharedPtr params_alarm_;
  std::string bms_node_name_;
  std::string alarm_node_name_;
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SimAlarmControlNode>());
  rclcpp::shutdown();
  return 0;
}
