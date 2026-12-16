// =============================================================================
// config_node.cpp — 配置热更新 ROS 壳（架构 §9 / 协议 2.2.6）
// -----------------------------------------------------------------------------
// 分层（接口裁决 D6）：本文件只做 ROS 适配——
//   - 订阅 /config/update（来自 service_cloud_comm）
//   - 提供 /config/reload 服务（ConfigReload）
//   - 配置应用成功后，最佳努力把版本号/载荷 set_parameters 到目标节点列表
//     （target_nodes 参数；节点不存在则跳过，不阻塞）
//   所有校验与文件持久化都在 core/ConfigManager 里，本文件不写业务分支。
// =============================================================================
#include "rclcpp/rclcpp.hpp"
#include "rclcpp/parameter_client.hpp"
#include "service_config/core/config_manager.hpp"

#include "robot_msgs/msg/config_update.hpp"
#include "robot_msgs/srv/config_reload.hpp"

#include <nlohmann/json.hpp>

#include <algorithm>
#include <chrono>
#include <string>
#include <vector>

namespace service_config {

using robot_msgs::msg::ConfigUpdate;
using robot_msgs::srv::ConfigReload;

class ConfigNode : public rclcpp::Node {
 public:
  ConfigNode() : Node("service_config_node") {
    base_dir_ = this->declare_parameter<std::string>("config_base_dir",
                                                      "/opt/roto_ws/config");
    target_nodes_ = this->declare_parameter<std::vector<std::string>>(
        "target_nodes", std::vector<std::string>{});

    manager_ = std::make_unique<core::ConfigManager>(base_dir_);

    sub_config_ = this->create_subscription<ConfigUpdate>(
        "/config/update", 10,
        std::bind(&ConfigNode::on_config_update, this, std::placeholders::_1));

    srv_reload_ = this->create_service<ConfigReload>(
        "/config/reload",
        std::bind(&ConfigNode::on_reload, this, std::placeholders::_1,
                  std::placeholders::_2));

    // 业务参数热更新：payload 解析后按 key 映射推到目标节点（数据驱动，无需重启）
    params_state_mgr_ = std::make_shared<rclcpp::AsyncParametersClient>(
        this->get_node_base_interface(), this->get_node_topics_interface(),
        this->get_node_graph_interface(),
        this->get_node_services_interface(), "/state_mgr");
    params_order_task_ = std::make_shared<rclcpp::AsyncParametersClient>(
        this->get_node_base_interface(), this->get_node_topics_interface(),
        this->get_node_graph_interface(),
        this->get_node_services_interface(), "/app_order_task");

    RCLCPP_INFO(this->get_logger(),
                "service_config started: base_dir=%s, target_nodes=%zu",
                base_dir_.c_str(), target_nodes_.size());
  }

 private:
  void on_config_update(const ConfigUpdate::SharedPtr msg) {
    auto out = manager_->apply_update(msg->config_id, msg->version, msg->action,
                                      msg->payload_json, msg->checksum);
    switch (out.result) {
      case core::ConfigManager::Result::APPLIED:
        RCLCPP_INFO(this->get_logger(),
                    "config applied: id=%s version=%s action=%u",
                    msg->config_id.c_str(), out.version.c_str(), msg->action);
        push_business_params(msg->payload_json);        // 按 key 推业务参数到目标节点（热更新核心）
        push_to_target_nodes(out.version, msg->payload_json);  // 兼容：推 payload 字符串
        break;
      case core::ConfigManager::Result::ALREADY_CURRENT:
        RCLCPP_INFO(this->get_logger(),
                    "config id=%s version=%s already current, ignored",
                    msg->config_id.c_str(), out.version.c_str());
        break;
      case core::ConfigManager::Result::INVALID:
      case core::ConfigManager::Result::ROLLBACK_FAILED:
        RCLCPP_WARN(this->get_logger(),
                    "config rejected: id=%s version=%s error=%s",
                    msg->config_id.c_str(), msg->version.c_str(),
                    out.error_code.c_str());
        break;
    }
  }

  void on_reload(const std::shared_ptr<ConfigReload::Request> req,
                 std::shared_ptr<ConfigReload::Response> resp) {
    const std::string path =
        req->config_path.empty() ? (base_dir_ + "/cart_config.json")
                                 : req->config_path;
    auto out = manager_->reload(path, req->validate_only);
    resp->accepted = out.accepted;
    resp->error_code = out.error_code;
    resp->config_version = out.config_version;
    if (out.accepted && !req->validate_only) {
      RCLCPP_INFO(this->get_logger(), "config reloaded from %s (version=%s)",
                  path.c_str(), out.config_version.c_str());
    } else if (!out.accepted) {
      RCLCPP_WARN(this->get_logger(), "config reload rejected: %s error=%s",
                  path.c_str(), out.error_code.c_str());
    }
  }

  // 业务参数热更新核心：解析 payload JSON，按已知 key 映射推到目标节点。
  // 映射表（PC 端 config/update.payload 里的 key -> 目标节点参数）：
  //   heartbeat_interval_sec -> /state_mgr.state_publish_hz  (换算 hz = 1/sec)
  //   allowed_skus           -> /app_order_task.allowed_skus  (string_array，空=不限制)
  // 目标节点未就绪则跳过，不阻塞配置回调；fire-and-forget 不等 future。
  void push_business_params(const std::string & payload) {
    nlohmann::json j;
    try {
      j = nlohmann::json::parse(payload);
    } catch (...) {
      RCLCPP_WARN(this->get_logger(),
                  "config payload parse failed, skip business param push");
      return;
    }
    if (j.contains("heartbeat_interval_sec") &&
        j["heartbeat_interval_sec"].is_number()) {
      double sec = j["heartbeat_interval_sec"].get<double>();
      double hz = 1.0 / std::max(sec, 0.1);
      if (params_state_mgr_->service_is_ready()) {
        params_state_mgr_->set_parameters(
            {rclcpp::Parameter("state_publish_hz", hz)});
        RCLCPP_INFO(this->get_logger(),
                    "push heartbeat_interval_sec=%.1f -> state_mgr.state_publish_hz=%.3f",
                    sec, hz);
      }
    }
    if (j.contains("allowed_skus") && j["allowed_skus"].is_array()) {
      std::vector<std::string> skus;
      for (const auto & s : j["allowed_skus"]) {
        if (s.is_string()) skus.push_back(s.get<std::string>());
      }
      if (params_order_task_->service_is_ready()) {
        params_order_task_->set_parameters(
            {rclcpp::Parameter("allowed_skus", skus)});
        RCLCPP_INFO(this->get_logger(),
                    "push allowed_skus (%zu items) -> app_order_task", skus.size());
      }
    }
  }

  // 最佳努力：把新版本号推送到目标节点的 ROS 参数（节点不在则跳过）
  void push_to_target_nodes(const std::string & version,
                            const std::string & payload) {
    for (const auto & node_name : target_nodes_) {
      // 用四接口构造器（rclcpp::AsyncParametersClient 的显式接口构造）
      auto client = std::make_shared<rclcpp::AsyncParametersClient>(
          this->get_node_base_interface(), this->get_node_topics_interface(),
          this->get_node_graph_interface(),
          this->get_node_services_interface(), node_name);
      if (!client->service_is_ready()) {
        RCLCPP_DEBUG(this->get_logger(),
                     "target node %s not ready, skip param push",
                     node_name.c_str());
        continue;
      }
      client->set_parameters(
          {rclcpp::Parameter("cart_config_version", version),
           rclcpp::Parameter("cart_config_payload", payload)});
      // 不等 future：fire-and-forget，避免阻塞配置回调
    }
  }

  std::string base_dir_;
  std::vector<std::string> target_nodes_;
  std::unique_ptr<core::ConfigManager> manager_;
  rclcpp::Subscription<ConfigUpdate>::SharedPtr sub_config_;
  rclcpp::Service<ConfigReload>::SharedPtr srv_reload_;
  rclcpp::AsyncParametersClient::SharedPtr params_state_mgr_;
  rclcpp::AsyncParametersClient::SharedPtr params_order_task_;
};

}  // namespace service_config

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  // 多线程：on_config_update 内可能同步等待参数服务响应，避免死锁
  rclcpp::executors::MultiThreadedExecutor exec(rclcpp::ExecutorOptions(), 2);
  auto node = std::make_shared<service_config::ConfigNode>();
  exec.add_node(node);
  exec.spin();
  rclcpp::shutdown();
  return 0;
}
