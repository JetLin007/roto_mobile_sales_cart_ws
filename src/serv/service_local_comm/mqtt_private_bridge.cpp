// 内网 MQTT 桥（协议 v1.3 §3 六条 local/* 主题）
//
// 数据流：
//   主控 → APK（上行）：ROS 订阅 -> JSON -> MQTT publish
//     /local/cart/status (LocalUiStatus) -> local/cart/status
//     /task/event        (TaskEvent)     -> local/task/event（与 WAN 同构，复用 cloud_codec）
//     定时器广播                           -> local/time/sync
//   APK → 主控（下行）：MQTT 订阅 -> 解码 -> ROS publish
//     local/order/start    -> /local/order/start  (LocalOrderStart)
//     local/order/cancel   -> /local/order/cancel (LocalOrderCancel)
//     local/ui/heartbeat   -> /local/ui/heartbeat (LocalUiHeartbeat)
//
// QoS（协议 + 接口裁决 D1）：除 local/ui/heartbeat=QoS0，其余均 QoS1。
#include "rclcpp/rclcpp.hpp"
#include "robot_msgs/msg/task_event.hpp"
#include "robot_msgs/msg/local_ui_status.hpp"
#include "robot_msgs/msg/local_order_start.hpp"
#include "robot_msgs/msg/local_order_cancel.hpp"
#include "robot_msgs/msg/local_ui_heartbeat.hpp"
#include "robot_msgs/msg/time_sync_response.hpp"
#include "service_cloud_comm/core/cloud_codec.hpp"
#include <mqtt/async_client.h>
#include <nlohmann/json.hpp>
#include <chrono>
#include <thread>
#include <atomic>
#include <mutex>
#include <string>

using json = nlohmann::json;

class MqttCallbackHandler : public virtual mqtt::callback {
public:
  MqttCallbackHandler(std::function<void(mqtt::const_message_ptr)> msg_cb,
                      std::function<void(const std::string &)> conn_lost_cb)
  : msg_cb_(std::move(msg_cb)), conn_lost_cb_(std::move(conn_lost_cb)) {}

  void message_arrived(mqtt::const_message_ptr msg) override { msg_cb_(msg); }
  void connection_lost(const std::string & cause) override { conn_lost_cb_(cause); }
  void delivery_complete(mqtt::delivery_token_ptr) override {}

private:
  std::function<void(mqtt::const_message_ptr)> msg_cb_;
  std::function<void(const std::string &)> conn_lost_cb_;
};

class MqttPrivateBridge : public rclcpp::Node {
public:
  MqttPrivateBridge() : Node("comm_mqtt_private") {
    this->declare_parameter("mqtt_broker", "127.0.0.1");
    this->declare_parameter("mqtt_port", 1883);
    this->declare_parameter("mqtt_client_id", "roto_cart_private");
    this->declare_parameter("cart_status_qos", 1);   // 接口裁决 D1
    this->declare_parameter("heartbeat_qos", 0);
    this->declare_parameter("time_sync_interval_ms", 10000);
    this->declare_parameter("timezone_offset", "+08:00");
    this->declare_parameter("timezone_id", "Asia/Shanghai");

    broker_ = get_parameter("mqtt_broker").as_string();
    port_ = static_cast<int>(get_parameter("mqtt_port").as_int());
    client_id_ = get_parameter("mqtt_client_id").as_string();
    cart_status_qos_ = static_cast<int>(get_parameter("cart_status_qos").as_int());
    heartbeat_qos_ = static_cast<int>(get_parameter("heartbeat_qos").as_int());
    int ts_interval = static_cast<int>(get_parameter("time_sync_interval_ms").as_int());
    timezone_offset_ = get_parameter("timezone_offset").as_string();
    timezone_id_ = get_parameter("timezone_id").as_string();

    // ===== ROS 侧：下行（APK→主控）发布者 =====
    pub_local_order_start_ =
      this->create_publisher<robot_msgs::msg::LocalOrderStart>("/local/order/start", 10);
    pub_local_order_cancel_ =
      this->create_publisher<robot_msgs::msg::LocalOrderCancel>("/local/order/cancel", 10);
    pub_local_ui_heartbeat_ =
      this->create_publisher<robot_msgs::msg::LocalUiHeartbeat>("/local/ui/heartbeat", 10);

    // ===== ROS 侧：上行（主控→APK）订阅者 =====
    sub_local_cart_status_ = this->create_subscription<robot_msgs::msg::LocalUiStatus>(
      "/local/cart/status", 10,
      std::bind(&MqttPrivateBridge::local_cart_status_callback, this, std::placeholders::_1));
    sub_task_event_ = this->create_subscription<robot_msgs::msg::TaskEvent>(
      "/task/event", 10,
      std::bind(&MqttPrivateBridge::task_event_callback, this, std::placeholders::_1));

    // local/time/sync 定时广播
    timer_ = this->create_wall_timer(
      std::chrono::milliseconds(ts_interval),
      std::bind(&MqttPrivateBridge::broadcast_time_sync, this));

    // ===== MQTT 连接 =====
    std::string uri = "tcp://" + broker_ + ":" + std::to_string(port_);
    mqtt_client_ = std::make_shared<mqtt::async_client>(uri, client_id_);

    auto subscribe_local = [this]() {
      try {
        mqtt_client_->subscribe("local/order/start", cart_status_qos_)->wait_for(std::chrono::seconds(5));
        mqtt_client_->subscribe("local/order/cancel", cart_status_qos_)->wait_for(std::chrono::seconds(5));
        mqtt_client_->subscribe("local/ui/heartbeat", heartbeat_qos_)->wait_for(std::chrono::seconds(5));
        RCLCPP_INFO(this->get_logger(),
                    "Local MQTT subscribed: local/order/start, local/order/cancel, local/ui/heartbeat");
      } catch (const std::exception & e) {
        RCLCPP_ERROR(this->get_logger(), "local subscribe failed: %s", e.what());
      }
    };

    auto connect_and_subscribe = [this, subscribe_local, uri]() {
      bool expected = false;
      if (!connecting_.compare_exchange_strong(expected, true)) return;
      int attempt = 0;
      while (rclcpp::ok()) {
        attempt++;
        try {
          mqtt::connect_options opts;
          opts.set_keep_alive_interval(20);
          opts.set_clean_session(true);
          opts.set_automatic_reconnect(false);
          mqtt_client_->connect(opts)->wait_for(std::chrono::seconds(10));
          RCLCPP_INFO(this->get_logger(),
                      "Connected to local MQTT %s (attempt #%d)", uri.c_str(), attempt);
          subscribe_local();
          connecting_.store(false);
          return;
        } catch (const std::exception & e) {
          RCLCPP_WARN(this->get_logger(),
                      "Local MQTT connect attempt #%d failed: %s — retry in 5s...",
                      attempt, e.what());
        }
        int backoff = std::min(5 * (1 << std::min(attempt - 1, 4)), 30);
        std::this_thread::sleep_for(std::chrono::seconds(backoff));
      }
      connecting_.store(false);
    };

    callback_handler_ = std::make_unique<MqttCallbackHandler>(
      [this](mqtt::const_message_ptr msg) { this->on_mqtt_message(msg); },
      [this, connect_and_subscribe](const std::string & cause) {
        RCLCPP_WARN(this->get_logger(), "Local MQTT lost: %s — reconnecting...", cause.c_str());
        std::thread([connect_and_subscribe]() { connect_and_subscribe(); }).detach();
      });
    mqtt_client_->set_callback(*callback_handler_);

    std::thread([connect_and_subscribe]() { connect_and_subscribe(); }).detach();

    RCLCPP_INFO(this->get_logger(),
                "comm_mqtt_private started (v1.3 aligned), time_sync every %dms", ts_interval);
  }

private:
  std::string gen_msg_id() { return client_id_ + "-" + std::to_string(++msg_seq_); }
  int64_t now_ms() const { return this->now().nanoseconds() / 1'000'000; }

  // APK → 主控：MQTT 下行分发
  void on_mqtt_message(mqtt::const_message_ptr msg) {
    const std::string topic = msg->get_topic();
    json j = json::parse(msg->to_string(), nullptr, false);
    if (j.is_discarded()) {
      RCLCPP_ERROR(this->get_logger(), "invalid JSON on local topic %s", topic.c_str());
      return;
    }
    std::string err;
    if (topic == "local/order/start") {
      robot_msgs::msg::LocalOrderStart m;
      if (!service_cloud_comm::core::decode_local_order_start(j, m, err)) { reject(topic, err); return; }
      pub_local_order_start_->publish(m);
    } else if (topic == "local/order/cancel") {
      robot_msgs::msg::LocalOrderCancel m;
      if (!service_cloud_comm::core::decode_local_order_cancel(j, m, err)) { reject(topic, err); return; }
      pub_local_order_cancel_->publish(m);
      RCLCPP_INFO(this->get_logger(), "local/order/cancel: session=%s reason=%u",
                  m.session_id.c_str(), m.reason);
    } else if (topic == "local/ui/heartbeat") {
      robot_msgs::msg::LocalUiHeartbeat m;
      if (!service_cloud_comm::core::decode_local_ui_heartbeat(j, m, err)) { reject(topic, err); return; }
      pub_local_ui_heartbeat_->publish(m);
    } else {
      RCLCPP_DEBUG(this->get_logger(), "Local MQTT msg ignored: %s", topic.c_str());
    }
  }

  void reject(const std::string & topic, const std::string & err) {
    RCLCPP_ERROR(this->get_logger(), "local payload rejected on %s: %s", topic.c_str(), err.c_str());
  }

  // 主控 → APK：ROS 上行回调
  void local_cart_status_callback(const robot_msgs::msg::LocalUiStatus::SharedPtr msg) {
    publish_mqtt("local/cart/status",
                 service_cloud_comm::core::encode_local_cart_status(*msg), cart_status_qos_);
  }
  void task_event_callback(const robot_msgs::msg::TaskEvent::SharedPtr msg) {
    // local/task/event 与 WAN task/event 同构，复用同一编码函数（协议 3.2.2）
    publish_mqtt("local/task/event",
                 service_cloud_comm::core::encode_task_event(*msg), cart_status_qos_);
  }

  // local/time/sync：主控广播当前时间给 APK 展示（不让 APK 反向改主控时间，协议 3.2.6）
  void broadcast_time_sync() {
    robot_msgs::msg::TimeSyncResponse r;
    r.header.msg_id = gen_msg_id();
    r.header.timestamp_ms = now_ms();
    r.server_time_utc = r.header.timestamp_ms;
    r.timezone_offset = timezone_offset_;
    r.timezone_id = timezone_id_;
    publish_mqtt("local/time/sync",
                 service_cloud_comm::core::encode_local_time_sync(r), cart_status_qos_);
  }

  void publish_mqtt(const std::string & topic, const json & j, int qos) {
    try {
      auto msg = mqtt::make_message(topic, j.dump());
      msg->set_qos(qos);
      mqtt_client_->publish(msg);
    } catch (const std::exception & e) {
      RCLCPP_ERROR(this->get_logger(), "local MQTT publish to %s failed: %s",
                   topic.c_str(), e.what());
    }
  }

  std::shared_ptr<mqtt::async_client> mqtt_client_;
  std::unique_ptr<MqttCallbackHandler> callback_handler_;
  std::atomic<bool> connecting_{false};

  std::string broker_;
  int port_{1883};
  std::string client_id_;
  int cart_status_qos_{1};
  int heartbeat_qos_{0};
  std::string timezone_offset_;
  std::string timezone_id_;
  std::atomic<uint64_t> msg_seq_{0};

  rclcpp::Publisher<robot_msgs::msg::LocalOrderStart>::SharedPtr pub_local_order_start_;
  rclcpp::Publisher<robot_msgs::msg::LocalOrderCancel>::SharedPtr pub_local_order_cancel_;
  rclcpp::Publisher<robot_msgs::msg::LocalUiHeartbeat>::SharedPtr pub_local_ui_heartbeat_;
  rclcpp::Subscription<robot_msgs::msg::LocalUiStatus>::SharedPtr sub_local_cart_status_;
  rclcpp::Subscription<robot_msgs::msg::TaskEvent>::SharedPtr sub_task_event_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MqttPrivateBridge>());
  rclcpp::shutdown();
  return 0;
}
