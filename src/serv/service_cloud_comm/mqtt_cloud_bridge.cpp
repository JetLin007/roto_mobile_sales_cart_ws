#include "rclcpp/rclcpp.hpp"
#include "robot_msgs/msg/chassis_status.hpp"
#include "robot_msgs/msg/battery_status.hpp"
#include "robot_msgs/msg/alarm_event.hpp"
#include "robot_msgs/msg/geo_location.hpp"
#include "robot_msgs/msg/ota_command.hpp"
#include "robot_msgs/msg/ota_status.hpp"
#include "service_cloud_comm/core/ota_codec.hpp"
#include "std_msgs/msg/string.hpp"
#include <mqtt/async_client.h>
#include <nlohmann/json.hpp>
#include <chrono>
#include <thread>
#include <atomic>
#include <mutex>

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

class MqttCloudBridge : public rclcpp::Node {
public:
  MqttCloudBridge() : Node("comm_mqtt_cloud") {
    this->declare_parameter("cloud_broker", "mqtt.example.com");
    this->declare_parameter("cloud_tls", true);  // mock broker 时传 false
    this->declare_parameter("cloud_port", 8883);
    this->declare_parameter("cloud_username", "cart001");
    this->declare_parameter("cloud_password", "");
    this->declare_parameter("device_id", "cart_001");
    this->declare_parameter("report_interval_ms", 5000);
    this->declare_parameter("ota_app_topic", "ota/app/version");
    this->declare_parameter("ota_chassis_topic", "ota/chassis/version");
    this->declare_parameter("ota_status_topic", "ota/status");

    std::string broker = get_parameter("cloud_broker").as_string();
    int port = static_cast<int>(get_parameter("cloud_port").as_int());
    std::string username = get_parameter("cloud_username").as_string();
    std::string password = get_parameter("cloud_password").as_string();
    device_id_ = get_parameter("device_id").as_string();
    int interval = static_cast<int>(get_parameter("report_interval_ms").as_int());
    ota_app_topic_ = get_parameter("ota_app_topic").as_string();
    ota_chassis_topic_ = get_parameter("ota_chassis_topic").as_string();
    ota_status_topic_ = get_parameter("ota_status_topic").as_string();

    // 先建好 ROS 侧 OTA 通道，避免 MQTT 回调早于发布者创建而空指针
    pub_ota_cmd_ = this->create_publisher<robot_msgs::msg::OtaCommand>("/ota/command", 10);
    sub_ota_status_ = this->create_subscription<robot_msgs::msg::OtaStatus>(
      "/ota/status", 10,
      std::bind(&MqttCloudBridge::ota_status_callback, this, std::placeholders::_1));

    bool tls = get_parameter("cloud_tls").as_bool();
    std::string uri = (tls ? "ssl://" : "tcp://") + broker + ":" + std::to_string(port);
    mqtt_client_ = std::make_shared<mqtt::async_client>(uri, device_id_);

    // ===== MQTT 连接（paho-mqttpp3 1.5.0 可用 API）=====
    mqtt::connect_options opts;
    // username/password 空时不调用 set_user_name/set_password —— paho 会在
    // CONNECT flags 里设对应 bit 但 payload 里是空串；部分 broker 对这种
    // "声称有 auth 但 payload 是空" 的 CONNECT 解析有问题 (Windows Python broker
    // 之前就是因为这个 + 它没实现 username/password 字段解析 → offset 错位崩)。
    if (!username.empty()) opts.set_user_name(username);
    if (!password.empty()) opts.set_password(password);
    opts.set_keep_alive_interval(60);
    opts.set_clean_session(true);
    opts.set_automatic_reconnect(false);  // 关 paho 内部 auto-reconnect，避免和我们的 retry loop 并发

    // 只有 cloud_tls=True 才 set_ssl，否则 Windows Python broker (paho-mqtt broker)
    // 在无 TLS 端口 (1883) 上收到 TLS 握手会直接断开，导致后续 subscribe 失败。
    if (tls) {
      mqtt::ssl_options ssl_opts;
      ssl_opts.set_enable_server_cert_auth(true);
      opts.set_ssl(ssl_opts);
      RCLCPP_INFO(this->get_logger(), "TLS enabled with server cert auth");
    } else {
      RCLCPP_INFO(this->get_logger(), "TLS disabled (plain tcp)");
    }

    // 订阅函数（clean_session=true，重连后 paho 不会自动恢复订阅）
    // 使用 async_subscribe() + token->wait_for() — 比 sync subscribe 更安全：
    // sync subscribe 在 paho 内部线程遇到 broker disconnect 会 terminate，
    // 但 async_subscribe 的 token 等待在我们的调用线程里，异常被 catch 到。
    auto subscribe_ota = [this]() {
      try {
        // async_client::subscribe() 返回 token, wait_for() 在我们的线程里等,
        // 异常被 catch 住不会 terminate
        auto t1 = mqtt_client_->subscribe(ota_app_topic_, 0);
        auto t2 = mqtt_client_->subscribe(ota_chassis_topic_, 0);
        t1->wait_for(std::chrono::seconds(5));
        t2->wait_for(std::chrono::seconds(5));
        RCLCPP_INFO(this->get_logger(), "OTA topics subscribed (async, QoS=0)");
      } catch (const std::exception & e) {
        RCLCPP_ERROR(this->get_logger(), "subscribe failed: %s", e.what());
      }
    };

    // 统一的 connect + subscribe 函数（带 retry + atomic guard）
    // - 首次 connect 失败时 retry（connection_lost 不会触发，因为根本没连上）
    // - connection_lost 触发的 reconnect 也 retry
    // - 成员 connecting_ 防止 connection_lost 和首次启动同时 spawn 两个线程并发 connect
    auto connect_and_subscribe = [this, subscribe_ota, opts, uri]() {
      bool expected = false;
      if (!connecting_.compare_exchange_strong(expected, true)) return;
      int attempt = 0;
      while (rclcpp::ok()) {
        attempt++;
        try {
          mqtt_client_->connect(opts)->wait_for(std::chrono::seconds(10));
          RCLCPP_INFO(this->get_logger(),
                      "Connected to cloud MQTT %s (attempt #%d)", uri.c_str(), attempt);
          publish_error_logged_.store(false);
          subscribe_ota();
          resend_last_status();
          connecting_.store(false);
          return;
        } catch (const std::exception & e) {
          RCLCPP_WARN(this->get_logger(),
                      "MQTT connect attempt #%d failed: %s — retry in 5s...",
                      attempt, e.what());
        }
        int backoff = std::min(5 * (1 << std::min(attempt - 1, 4)), 30);
        std::this_thread::sleep_for(std::chrono::seconds(backoff));
      }
      connecting_.store(false);
    };

    // 先设 callback
    callback_handler_ = std::make_unique<MqttCallbackHandler>(
      [this](mqtt::const_message_ptr msg) { this->on_mqtt_message(msg); },
      [this, connect_and_subscribe](const std::string & cause) {
        RCLCPP_WARN(this->get_logger(), "Cloud MQTT lost: %s — reconnecting...", cause.c_str());
        // connection_lost 触发时 paho 已经自动重连了底层 socket，但
        // async_client 可能需要我们显式 connect() 才能恢复 callback。
        // 用统一的 retry loop。
        std::thread([connect_and_subscribe]() { connect_and_subscribe(); }).detach();
      });
    mqtt_client_->set_callback(*callback_handler_);

    // 首次 connect + subscribe（带 retry loop，永不放弃直到连上）
    std::thread([connect_and_subscribe]() { connect_and_subscribe(); }).detach();

    sub_bms_ = this->create_subscription<robot_msgs::msg::BatteryStatus>(
      "/battery/status", 10,
      std::bind(&MqttCloudBridge::bms_callback, this, std::placeholders::_1));

    sub_gps_ = this->create_subscription<robot_msgs::msg::GeoLocation>(
      "/gps/fix", 10,
      std::bind(&MqttCloudBridge::gps_callback, this, std::placeholders::_1));

    sub_alarm_ = this->create_subscription<robot_msgs::msg::AlarmEvent>(
      "/alarm", 10,
      std::bind(&MqttCloudBridge::alarm_callback, this, std::placeholders::_1));

    sub_chassis_ = this->create_subscription<robot_msgs::msg::ChassisStatus>(
      "/chassis/status", 10,
      std::bind(&MqttCloudBridge::chassis_callback, this, std::placeholders::_1));

    pub_report_ = this->create_publisher<std_msgs::msg::String>("/status/report", 10);

    timer_ = this->create_wall_timer(
      std::chrono::milliseconds(interval),
      std::bind(&MqttCloudBridge::periodic_report, this));

    RCLCPP_INFO(this->get_logger(), "comm_mqtt_cloud started, report interval: %dms", interval);
  }

private:
  // 云端 MQTT 下行消息分发（paho 回调线程，转发到 ROS 是线程安全的）
  void on_mqtt_message(mqtt::const_message_ptr msg) {
    const std::string topic = msg->get_topic();
    if (topic != ota_app_topic_ && topic != ota_chassis_topic_) {
      RCLCPP_DEBUG(this->get_logger(), "Cloud MQTT msg ignored: %s", topic.c_str());
      return;
    }

    json j = json::parse(msg->to_string(), nullptr, false);
    if (j.is_discarded()) {
      RCLCPP_ERROR(this->get_logger(), "OTA payload is not valid JSON on %s", topic.c_str());
      return;
    }
    auto cmd = robot_msgs::msg::OtaCommand();
    std::string err;
    if (!service_cloud_comm::core::decode_ota_command(j, device_id_, cmd, err)) {
      // 契约不合法：丢弃并记错，不把半成品指令下发给 ota_app
      RCLCPP_ERROR(this->get_logger(), "OTA command rejected on %s: %s",
                   topic.c_str(), err.c_str());
      return;
    }
    pub_ota_cmd_->publish(cmd);
    RCLCPP_INFO(this->get_logger(), "OTA command forwarded: task=%s module=%u ver=%s",
                cmd.ota_task_id.c_str(), cmd.target_module, cmd.target_version.c_str());
  }

  // OtaStatus -> ota/status JSON
  void ota_status_callback(const robot_msgs::msg::OtaStatus::SharedPtr msg) {
    auto payload = service_cloud_comm::core::encode_ota_status(*msg);
    {
      // 缓存最后一条 OTA 状态：安装完成时宿主 agent 会重启容器，
      // 终态（progress=100 result=1）常常正好落在断连窗口里被丢掉。
      // 重连成功后补发一次，PC 端才能看到 SUCCESS。
      std::lock_guard<std::mutex> lk(status_mutex_);
      last_status_ = payload;
      has_last_status_ = true;
    }
    publish_mqtt(ota_status_topic_, payload);
  }

  void bms_callback(const robot_msgs::msg::BatteryStatus::SharedPtr msg) { latest_bms_ = *msg; }
  void gps_callback(const robot_msgs::msg::GeoLocation::SharedPtr msg) { latest_gps_ = *msg; }
  void chassis_callback(const robot_msgs::msg::ChassisStatus::SharedPtr msg) { latest_chassis_ = *msg; }

  void alarm_callback(const robot_msgs::msg::AlarmEvent::SharedPtr msg) {
    json j;
    j["device_id"] = device_id_;
    j["type"] = "alarm";
    j["alarm_id"] = msg->alarm_id;
    j["module_id"] = msg->module_id;
    j["level"] = msg->level;
    j["code"] = msg->code;
    j["status"] = msg->status;
    j["message"] = msg->message;
    j["timestamp"] = this->now().seconds();
    publish_mqtt("cart/alarm", j);
  }

  void periodic_report() {
    if (latest_bms_.soc != 0 || latest_gps_.latitude != 0) {
      json j;
      j["device_id"] = device_id_;
      j["type"] = "status";
      j["soc"] = latest_bms_.soc;
      j["voltage"] = latest_bms_.voltage;
      j["charging"] = latest_bms_.is_charging;
      j["lat"] = latest_gps_.latitude;
      j["lon"] = latest_gps_.longitude;
      j["speed"] = latest_gps_.speed_mps;
      j["chassis"] = {
        {"linear_x", latest_chassis_.linear_x},
        {"angular_z", latest_chassis_.angular_z},
        {"odometry_m", latest_chassis_.odometry_m},
        {"mode", latest_chassis_.mode},
        {"fault_code", latest_chassis_.fault_code},
        {"online", latest_chassis_.online}
      };
      j["timestamp"] = this->now().seconds();
      publish_mqtt("cart/status", j);
    }

    // 本地 ROS 汇总上报（原 app_status_report 职责）
    json local;
    local["timestamp"] = this->now().seconds();
    local["bms"] = {
      {"soc", latest_bms_.soc},
      {"voltage", latest_bms_.voltage},
      {"charging", latest_bms_.is_charging},
      {"health", latest_bms_.health}
    };
    local["gps"] = {
      {"lat", latest_gps_.latitude},
      {"lon", latest_gps_.longitude},
      {"valid", latest_gps_.valid},
      {"satellites", latest_gps_.satellites}
    };
    local["chassis"] = {
      {"linear_x", latest_chassis_.linear_x},
      {"angular_z", latest_chassis_.angular_z},
      {"odometry_m", latest_chassis_.odometry_m},
      {"mode", latest_chassis_.mode}
    };
    std_msgs::msg::String report_msg;
    report_msg.data = local.dump();
    pub_report_->publish(report_msg);
  }

  void publish_mqtt(const std::string & topic, const json & j) {
    try {
      auto msg = mqtt::make_message(topic, j.dump());
      msg->set_qos(0);   // QoS=0 最兼容 Windows Python broker (避免 PUBACK + route 时序 bug)
      mqtt_client_->publish(msg);
    } catch (const std::exception & e) {
      // 断连期间 ota_app 会持续上报状态，每条都打日志会刷出上万行。
      // 每次断连只打第一条，重连成功后复位。
      if (!publish_error_logged_.exchange(true)) {
        RCLCPP_ERROR(this->get_logger(),
                     "MQTT publish failed: %s（断连期间的后续同类错误不再重复打印）", e.what());
      }
    }
  }

  // 重连后补发最后一条 OTA 状态：安装完成时的终态常常落在断连窗口里被丢掉
  void resend_last_status() {
    json payload;
    {
      std::lock_guard<std::mutex> lk(status_mutex_);
      if (!has_last_status_) return;
      payload = last_status_;
    }
    RCLCPP_INFO(this->get_logger(), "resend last OTA status after reconnect");
    publish_mqtt(ota_status_topic_, payload);
  }

  std::shared_ptr<mqtt::async_client> mqtt_client_;
  std::unique_ptr<MqttCallbackHandler> callback_handler_;
  // connect 互斥标志：必须是成员变量。曾被写成构造函数内的局部 std::atomic，
  // 被 detached 线程的 lambda 以引用捕获，构造函数返回后栈帧销毁，
  // 后台线程写它 == 写已释放栈内存 → subscribe 完成后约 100ms SIGSEGV。
  std::atomic<bool> connecting_{false};
  // 缓存的最后一条 OTA 状态，用于重连后补发
  std::mutex status_mutex_;
  json last_status_;
  bool has_last_status_{false};
  // 断连期间 publish 失败日志只打一次
  std::atomic<bool> publish_error_logged_{false};
  std::string device_id_;
  std::string ota_app_topic_;
  std::string ota_chassis_topic_;
  std::string ota_status_topic_;
  rclcpp::Publisher<robot_msgs::msg::OtaCommand>::SharedPtr pub_ota_cmd_;
  rclcpp::Subscription<robot_msgs::msg::OtaStatus>::SharedPtr sub_ota_status_;
  rclcpp::Subscription<robot_msgs::msg::BatteryStatus>::SharedPtr sub_bms_;
  rclcpp::Subscription<robot_msgs::msg::GeoLocation>::SharedPtr sub_gps_;
  rclcpp::Subscription<robot_msgs::msg::AlarmEvent>::SharedPtr sub_alarm_;
  rclcpp::Subscription<robot_msgs::msg::ChassisStatus>::SharedPtr sub_chassis_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_report_;
  rclcpp::TimerBase::SharedPtr timer_;
  robot_msgs::msg::BatteryStatus latest_bms_;
  robot_msgs::msg::GeoLocation latest_gps_;
  robot_msgs::msg::ChassisStatus latest_chassis_;
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MqttCloudBridge>());
  rclcpp::shutdown();
  return 0;
}
