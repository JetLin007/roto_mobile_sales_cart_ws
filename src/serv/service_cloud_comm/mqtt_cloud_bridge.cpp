#include "rclcpp/rclcpp.hpp"
#include "robot_msgs/msg/chassis_status.hpp"
#include "robot_msgs/msg/battery_status.hpp"
#include "robot_msgs/msg/alarm_event.hpp"
#include "robot_msgs/msg/geo_location.hpp"
#include "robot_msgs/msg/ota_command.hpp"
#include "robot_msgs/msg/ota_status.hpp"
#include "robot_msgs/msg/order_command.hpp"
#include "robot_msgs/msg/order_cancel.hpp"
#include "robot_msgs/msg/task_query.hpp"
#include "robot_msgs/msg/motion_command.hpp"
#include "robot_msgs/msg/device_command.hpp"
#include "robot_msgs/msg/voice_play.hpp"
#include "robot_msgs/msg/config_update.hpp"
#include "robot_msgs/msg/time_sync_response.hpp"
#include "robot_msgs/msg/time_sync_request.hpp"
#include "robot_msgs/msg/command_ack.hpp"
#include "robot_msgs/msg/task_event.hpp"
#include "robot_msgs/msg/cart_state.hpp"
#include "robot_msgs/msg/rfid_inventory.hpp"
#include "service_cloud_comm/core/ota_codec.hpp"
#include "service_cloud_comm/core/cloud_codec.hpp"
#include <mqtt/async_client.h>
#include <nlohmann/json.hpp>
#include <chrono>
#include <thread>
#include <atomic>
#include <mutex>
#include <queue>
#include <condition_variable>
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

class MqttCloudBridge : public rclcpp::Node {
public:
  MqttCloudBridge() : Node("comm_mqtt_cloud") {
    this->declare_parameter("cloud_broker", "mqtt.example.com");
    this->declare_parameter("cloud_tls", true);  // mock broker 时传 false
    this->declare_parameter("cloud_port", 8883);
    this->declare_parameter("cloud_username", "cart001");
    this->declare_parameter("cloud_password", "");
    this->declare_parameter("device_id", "cart_001");
    // MQTT client_id 必须唯一：云端模拟器后端也会用 device_id 连接同一 broker，
    // 若 client_id 相同会被 broker 互踢（每 ~2s 一轮，下行命令在断连窗口丢失）。
    // 留空则自动取 device_id + "-bridge"；cart 身份仍由 payload.cart_id 与主题携带。
    this->declare_parameter<std::string>("mqtt_client_id", "");
    this->declare_parameter("report_interval_ms", 5000);
    // OTA 主题（保持既有参数名与默认值，兼容现有启动脚本与验证工具）
    this->declare_parameter("ota_app_topic", "ota/app/version");
    this->declare_parameter("ota_chassis_topic", "ota/chassis/version");
    this->declare_parameter("ota_status_topic", "ota/status");
    // v1.3 下行主题（Cloud → RK）
    this->declare_parameter("order_topic", "cmd/order");
    this->declare_parameter("cancel_topic", "cmd/cancel");
    this->declare_parameter("query_topic", "cmd/query");
    this->declare_parameter("motion_topic", "cmd/motion");
    this->declare_parameter("device_topic", "cmd/device");
    this->declare_parameter("voice_topic", "cmd/voice");
    this->declare_parameter("config_topic", "config/update");
    this->declare_parameter("time_sync_resp_topic", "cmd/time_sync_resp");
    // v1.3 上行主题（RK → Cloud）
    this->declare_parameter("ack_topic", "cmd/ack");
    this->declare_parameter("task_event_topic", "task/event");
    this->declare_parameter("state_report_topic", "state/report");
    this->declare_parameter("rfid_topic", "rfid/inventory");
    this->declare_parameter("alarm_notify_topic", "alarm/notify");
    this->declare_parameter("time_sync_req_topic", "cmd/time_sync_req");
    // 语音库 CRUD 新 topic
    this->declare_parameter("voice_config_topic", "cmd/voice_config");
    this->declare_parameter("voice_library_topic", "voice/library");
    // 下行订阅 QoS：协议要求命令类 QoS1，运动类 QoS0；默认按协议，
    // 若联调 broker 对 QoS1 有兼容问题可整体下调为 0。
    this->declare_parameter("cloud_downlink_qos", 1);
    this->declare_parameter("motion_qos", 0);
    this->declare_parameter("cloud_uplink_qos", 1);
    // 告警突发限速：联调 broker 对单连接短时间内连发多条 PUBLISH 会主动断开连接，
    // 导致下行 OFF 命令在断连窗口丢失、CLEARED 不上报。告警突发（7 条）需逐条
    // 间隔发送以避开 broker 速率限制；0 表示不限速（保持原行为）。
    this->declare_parameter("alarm_publish_interval_ms", 250);
    // state/report 上云最小间隔（ms）。state_mgr 以 state_publish_hz=1Hz 发布
    // /cloud/state 供本地 Kiosk 实时刷新；但上云无需 1Hz——万台规模下 1Hz/车会
    // 产生 1 万 msg/s 与 8.6 亿条/天的落库压力。对“关键状态未变”的周期快照按此
    // 间隔节流（默认 10s），system_state/急停/底盘故障码跳变仍立即上云；设 0 关闭
    // 节流（退化为逐帧转发）。本地 /local/cart/status 走另一节点，仍保持 1Hz。
    this->declare_parameter("cloud_state_min_interval_ms", 10000);
    // MQTT keepalive（秒）：broker 在约 1.5 倍周期无报文后判定死连接并代发 LWT
    // OFFLINE（协议 2.2.13）。15s → 约 22.5s 触发遗嘱，满足“掉线 30s 内必须发现”。
    // 应用层 state/report 节流只降低业务消息频率，不影响此连接级掉线检测。
    this->declare_parameter("mqtt_keep_alive_seconds", 15);

    std::string broker = get_parameter("cloud_broker").as_string();
    int port = static_cast<int>(get_parameter("cloud_port").as_int());
    std::string username = get_parameter("cloud_username").as_string();
    std::string password = get_parameter("cloud_password").as_string();
    device_id_ = get_parameter("device_id").as_string();
    mqtt_client_id_ = get_parameter("mqtt_client_id").as_string();
    if (mqtt_client_id_.empty()) mqtt_client_id_ = device_id_ + "-bridge";
    int interval = static_cast<int>(get_parameter("report_interval_ms").as_int());
    report_interval_ms_ = interval;

    ota_app_topic_ = get_parameter("ota_app_topic").as_string();
    ota_chassis_topic_ = get_parameter("ota_chassis_topic").as_string();
    ota_status_topic_ = get_parameter("ota_status_topic").as_string();
    order_topic_ = get_parameter("order_topic").as_string();
    cancel_topic_ = get_parameter("cancel_topic").as_string();
    query_topic_ = get_parameter("query_topic").as_string();
    motion_topic_ = get_parameter("motion_topic").as_string();
    device_topic_ = get_parameter("device_topic").as_string();
    voice_topic_ = get_parameter("voice_topic").as_string();
    config_topic_ = get_parameter("config_topic").as_string();
    time_sync_resp_topic_ = get_parameter("time_sync_resp_topic").as_string();
    ack_topic_ = get_parameter("ack_topic").as_string();
    task_event_topic_ = get_parameter("task_event_topic").as_string();
    state_report_topic_ = get_parameter("state_report_topic").as_string();
    rfid_topic_ = get_parameter("rfid_topic").as_string();
    alarm_notify_topic_ = get_parameter("alarm_notify_topic").as_string();
    time_sync_req_topic_ = get_parameter("time_sync_req_topic").as_string();
    voice_config_topic_ = get_parameter("voice_config_topic").as_string();
    voice_library_topic_ = get_parameter("voice_library_topic").as_string();
    downlink_qos_ = static_cast<int>(get_parameter("cloud_downlink_qos").as_int());
    motion_qos_ = static_cast<int>(get_parameter("motion_qos").as_int());
    uplink_qos_ = static_cast<int>(get_parameter("cloud_uplink_qos").as_int());
    alarm_publish_interval_ms_ = static_cast<int>(get_parameter("alarm_publish_interval_ms").as_int());
    state_upload_min_interval_ms_ =
      static_cast<int>(get_parameter("cloud_state_min_interval_ms").as_int());
    mqtt_keep_alive_s_ =
      static_cast<int>(get_parameter("mqtt_keep_alive_seconds").as_int());

    // ===== ROS 侧：先建好所有发布/订阅，避免 MQTT 回调早于发布者创建而空指针 =====
    // OTA 下行（保持不变）
    pub_ota_cmd_ = this->create_publisher<robot_msgs::msg::OtaCommand>("/ota/command", 10);
    sub_ota_status_ = this->create_subscription<robot_msgs::msg::OtaStatus>(
      "/ota/status", 10,
      std::bind(&MqttCloudBridge::ota_status_callback, this, std::placeholders::_1));

    // v1.3 下行：MQTT → ROS 业务节点
    pub_order_ = this->create_publisher<robot_msgs::msg::OrderCommand>("/order/command", 10);
    pub_cancel_ = this->create_publisher<robot_msgs::msg::OrderCancel>("/order/cancel", 10);
    pub_query_ = this->create_publisher<robot_msgs::msg::TaskQuery>("/task/query", 10);
    pub_motion_ = this->create_publisher<robot_msgs::msg::MotionCommand>("/motion/command", 10);
    pub_device_ = this->create_publisher<robot_msgs::msg::DeviceCommand>("/device/command", 10);
    pub_config_ = this->create_publisher<robot_msgs::msg::ConfigUpdate>("/config/update", 10);
    pub_time_resp_ = this->create_publisher<robot_msgs::msg::TimeSyncResponse>("/time_sync/response", 10);
    pub_voice_ = this->create_publisher<robot_msgs::msg::VoicePlay>("/voice_play", 10);
    pub_voice_config_cmd_ = this->create_publisher<robot_msgs::msg::VoiceLibraryCommand>(
      "/voice/library/cmd", 10);

    // v1.3 上行：ROS 业务节点 → MQTT 云端
    sub_cloud_ack_ = this->create_subscription<robot_msgs::msg::CommandAck>(
      "/cloud/ack", 10,
      std::bind(&MqttCloudBridge::cloud_ack_callback, this, std::placeholders::_1));
    // 兼容：app_order_task 当前把 cmd/ack 发到 /cmd/ack（与上行惯例 /cloud/ack 并存），
    // 双订阅确保订单/取消/查询/设备命令的 ACK 都能到达云端；后续统一命名后可删其一。
    sub_cmd_ack_ = this->create_subscription<robot_msgs::msg::CommandAck>(
      "/cmd/ack", 10,
      std::bind(&MqttCloudBridge::cloud_ack_callback, this, std::placeholders::_1));
    // task/event 与内网 local/task/event 同构（协议 3.2.2），业务节点只发一份
    // 到 /task/event，云端桥与内网桥各订阅一份分别转发，避免双写漂移。
    sub_cloud_task_event_ = this->create_subscription<robot_msgs::msg::TaskEvent>(
      "/task/event", 10,
      std::bind(&MqttCloudBridge::cloud_task_event_callback, this, std::placeholders::_1));
    sub_cloud_state_ = this->create_subscription<robot_msgs::msg::CartState>(
      "/cloud/state", 10,
      std::bind(&MqttCloudBridge::cloud_state_callback, this, std::placeholders::_1));
    sub_cloud_rfid_ = this->create_subscription<robot_msgs::msg::RfidInventory>(
      "/cloud/rfid", 10,
      std::bind(&MqttCloudBridge::cloud_rfid_callback, this, std::placeholders::_1));
    sub_cloud_alarm_ = this->create_subscription<robot_msgs::msg::AlarmEvent>(
      "/cloud/alarm", 10,
      std::bind(&MqttCloudBridge::cloud_alarm_callback, this, std::placeholders::_1));
    sub_time_req_ = this->create_subscription<robot_msgs::msg::TimeSyncRequest>(
      "/cloud/time_sync_req", 10,
      std::bind(&MqttCloudBridge::time_sync_req_callback, this, std::placeholders::_1));
    // voice/library 上行：driver_audio 发全量上报，bridge 转 MQTT
    sub_voice_library_ = this->create_subscription<robot_msgs::msg::VoiceLibraryReport>(
      "/voice/library/report", 10,
      std::bind(&MqttCloudBridge::cloud_voice_library_callback, this, std::placeholders::_1));

    // 原始传感器订阅（用于 state/report 的过渡期遥测；Phase 2 service_state_mgr
    // 上线后将通过 /cloud/state 接管，届时本桥会自动停止本地拼装）
    sub_bms_ = this->create_subscription<robot_msgs::msg::BatteryStatus>(
      "/battery/status", 10,
      std::bind(&MqttCloudBridge::bms_callback, this, std::placeholders::_1));
    sub_gps_ = this->create_subscription<robot_msgs::msg::GeoLocation>(
      "/gps/fix", 10,
      std::bind(&MqttCloudBridge::gps_callback, this, std::placeholders::_1));
    sub_chassis_ = this->create_subscription<robot_msgs::msg::ChassisStatus>(
      "/chassis/status", 10,
      std::bind(&MqttCloudBridge::chassis_callback, this, std::placeholders::_1));
    // 兼容存量 app_alarm_warn 发布到 /alarm（v1.3 规范路径是 /cloud/alarm，两者都接）
    sub_alarm_legacy_ = this->create_subscription<robot_msgs::msg::AlarmEvent>(
      "/alarm", 10,
      std::bind(&MqttCloudBridge::cloud_alarm_callback, this, std::placeholders::_1));

    timer_ = this->create_wall_timer(
      std::chrono::milliseconds(interval),
      std::bind(&MqttCloudBridge::periodic_report, this));

    bool tls = get_parameter("cloud_tls").as_bool();
    std::string uri = (tls ? "ssl://" : "tcp://") + broker + ":" + std::to_string(port);
    mqtt_client_ = std::make_shared<mqtt::async_client>(uri, mqtt_client_id_);

    // ===== MQTT 连接（paho-mqttpp3 1.5.0 可用 API）=====
    mqtt::connect_options opts;
    if (!username.empty()) opts.set_user_name(username);
    if (!password.empty()) opts.set_password(password);
    opts.set_keep_alive_interval(std::max(1, mqtt_keep_alive_s_));
    opts.set_clean_session(true);
    opts.set_automatic_reconnect(false);

    // 协议 2.2.13：异常断线由 Broker 代发 LWT 小 JSON（system_state=OFFLINE），
    // 不能发裸字符串；retain=false。
    json lwt;
    lwt["msg_id"] = "lwt-" + device_id_;
    lwt["timestamp"] = 0;  // 预设时刻；云端以实际收到时间判定掉线（协议 2.2.13）
    lwt["cart_id"] = device_id_;
    lwt["system_state"] = "OFFLINE";
    opts.set_will(mqtt::message(state_report_topic_, lwt.dump(), 1, false));

    if (tls) {
      mqtt::ssl_options ssl_opts;
      ssl_opts.set_enable_server_cert_auth(true);
      opts.set_ssl(ssl_opts);
      RCLCPP_INFO(this->get_logger(), "TLS enabled with server cert auth");
    } else {
      RCLCPP_INFO(this->get_logger(), "TLS disabled (plain tcp)");
    }

    // 统一订阅：OTA（QoS0，保持既有验证兼容）+ v1.3 下行（按协议 QoS，运动 QoS0）
    auto subscribe_all = [this]() {
      try {
        mqtt_client_->subscribe(ota_app_topic_, 0)->wait_for(std::chrono::seconds(5));
        mqtt_client_->subscribe(ota_chassis_topic_, 0)->wait_for(std::chrono::seconds(5));
        mqtt_client_->subscribe(order_topic_, downlink_qos_)->wait_for(std::chrono::seconds(5));
        mqtt_client_->subscribe(cancel_topic_, downlink_qos_)->wait_for(std::chrono::seconds(5));
        mqtt_client_->subscribe(query_topic_, downlink_qos_)->wait_for(std::chrono::seconds(5));
        mqtt_client_->subscribe(motion_topic_, motion_qos_)->wait_for(std::chrono::seconds(5));
        mqtt_client_->subscribe(device_topic_, downlink_qos_)->wait_for(std::chrono::seconds(5));
        mqtt_client_->subscribe(voice_topic_, downlink_qos_)->wait_for(std::chrono::seconds(5));
        mqtt_client_->subscribe(config_topic_, downlink_qos_)->wait_for(std::chrono::seconds(5));
        mqtt_client_->subscribe(time_sync_resp_topic_, downlink_qos_)->wait_for(std::chrono::seconds(5));
        mqtt_client_->subscribe(voice_config_topic_, downlink_qos_)->wait_for(std::chrono::seconds(5));
        RCLCPP_INFO(this->get_logger(),
                    "Cloud MQTT subscribed: OTA + v1.3 downlink (downlink_qos=%d, motion_qos=%d)",
                    downlink_qos_, motion_qos_);
      } catch (const std::exception & e) {
        RCLCPP_ERROR(this->get_logger(), "subscribe failed: %s", e.what());
      }
    };

    auto connect_and_subscribe = [this, subscribe_all, opts, uri]() {
      bool expected = false;
      if (!connecting_.compare_exchange_strong(expected, true)) return;
      int attempt = 0;
      while (rclcpp::ok()) {
        attempt++;
        try {
          mqtt_client_->connect(opts)->wait_for(std::chrono::seconds(10));
          if (!mqtt_client_->is_connected()) {
            throw std::runtime_error("connect did not establish (timeout or rejected)");
          }
          RCLCPP_INFO(this->get_logger(),
                      "Connected to cloud MQTT %s (attempt #%d)", uri.c_str(), attempt);
          publish_error_logged_.store(false);
          subscribe_all();
          // 订阅期间连接可能被 broker 踢掉（如同名 client_id 冲突），
          // subscribe_all 内部会吞异常，必须在此校验连接仍在；
          // 否则函数直接 return，不再重试 → bridge 永久假死（连不上但也不重连）。
          if (!mqtt_client_->is_connected()) {
            throw std::runtime_error("connection dropped during subscribe");
          }
          resend_last_status();
          resend_last_voice_report();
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

    callback_handler_ = std::make_unique<MqttCallbackHandler>(
      [this](mqtt::const_message_ptr msg) { this->on_mqtt_message(msg); },
      [this, connect_and_subscribe](const std::string & cause) {
        RCLCPP_WARN(this->get_logger(), "Cloud MQTT lost: %s — reconnecting...", cause.c_str());
        std::thread([connect_and_subscribe]() { connect_and_subscribe(); }).detach();
      });
    mqtt_client_->set_callback(*callback_handler_);

    std::thread([connect_and_subscribe]() { connect_and_subscribe(); }).detach();

    RCLCPP_INFO(this->get_logger(),
                "comm_mqtt_cloud started (v1.3 aligned), report interval: %dms, uplink_qos=%d, "
                "alarm_interval=%dms, state_upload_min=%dms, mqtt_keepalive=%ds (LWT ~%ds)",
                interval, uplink_qos_, alarm_publish_interval_ms_,
                state_upload_min_interval_ms_, mqtt_keep_alive_s_,
                (mqtt_keep_alive_s_ * 3) / 2);

    // 告警限速发送线程：把突发的多条 alarm/notify 逐条间隔发出，避开 broker 突发断连
    alarm_sender_thread_ = std::thread(&MqttCloudBridge::alarm_sender_loop, this);
  }

  ~MqttCloudBridge() {
    alarm_sender_running_.store(false, std::memory_order_release);
    alarm_queue_cv_.notify_all();
    if (alarm_sender_thread_.joinable()) alarm_sender_thread_.join();
  }

private:
  // 生成进程内单调 msg_id（业务节点自带 msg_id 时不用本函数）
  std::string gen_msg_id() {
    return device_id_ + "-" + std::to_string(++msg_seq_);
  }
  int64_t now_ms() const { return this->now().nanoseconds() / 1'000'000; }

  // =========================================================================
  // 云端 MQTT 下行分发（paho 回调线程；publish 到 ROS 线程安全）
  // =========================================================================
  void on_mqtt_message(mqtt::const_message_ptr msg) {
    const std::string topic = msg->get_topic();

    // ---- OTA 通道：保持既有解码与转发，完全不动 ----
    if (topic == ota_app_topic_ || topic == ota_chassis_topic_) {
      json j = json::parse(msg->to_string(), nullptr, false);
      if (j.is_discarded()) {
        RCLCPP_ERROR(this->get_logger(), "OTA payload is not valid JSON on %s", topic.c_str());
        return;
      }
      auto cmd = robot_msgs::msg::OtaCommand();
      std::string err;
      if (!service_cloud_comm::core::decode_ota_command(j, device_id_, cmd, err)) {
        RCLCPP_ERROR(this->get_logger(), "OTA command rejected on %s: %s",
                     topic.c_str(), err.c_str());
        return;
      }
      pub_ota_cmd_->publish(cmd);
      RCLCPP_INFO(this->get_logger(), "OTA command forwarded: task=%s module=%u ver=%s",
                  cmd.ota_task_id.c_str(), cmd.target_module, cmd.target_version.c_str());
      return;
    }

    // ---- v1.3 下行命令 ----
    json j = json::parse(msg->to_string(), nullptr, false);
    if (j.is_discarded()) {
      RCLCPP_ERROR(this->get_logger(), "invalid JSON on %s", topic.c_str());
      return;
    }
    std::string err;
    if (topic == order_topic_) {
      robot_msgs::msg::OrderCommand m;
      if (!service_cloud_comm::core::decode_order_command(j, device_id_, m, err)) { reject(topic, err, j); return; }
      pub_order_->publish(m);
      RCLCPP_INFO(this->get_logger(), "cmd/order forwarded: order=%s task=%s actions=%zu",
                  m.order_id.c_str(), m.task_id.c_str(), m.actions.size());
    } else if (topic == cancel_topic_) {
      robot_msgs::msg::OrderCancel m;
      if (!service_cloud_comm::core::decode_order_cancel(j, device_id_, m, err)) { reject(topic, err, j); return; }
      pub_cancel_->publish(m);
      RCLCPP_INFO(this->get_logger(), "cmd/cancel forwarded: task=%s actions=%zu",
                  m.task_id.c_str(), m.action_ids.size());
    } else if (topic == query_topic_) {
      robot_msgs::msg::TaskQuery m;
      if (!service_cloud_comm::core::decode_task_query(j, device_id_, m, err)) { reject(topic, err, j); return; }
      pub_query_->publish(m);
      RCLCPP_INFO(this->get_logger(), "cmd/query forwarded: task=%s", m.task_id.c_str());
    } else if (topic == motion_topic_) {
      robot_msgs::msg::MotionCommand m;
      if (!service_cloud_comm::core::decode_motion_command(j, device_id_, m, err)) { reject(topic, err, j); return; }
      pub_motion_->publish(m);
    } else if (topic == device_topic_) {
      robot_msgs::msg::DeviceCommand m;
      if (!service_cloud_comm::core::decode_device_command(j, device_id_, m, err)) { reject(topic, err, j); return; }
      pub_device_->publish(m);
      RCLCPP_INFO(this->get_logger(), "cmd/device forwarded: target=%s module=%s cmd=%u",
                  m.target.c_str(), m.module_id.c_str(), m.command);
    } else if (topic == voice_topic_) {
      robot_msgs::msg::VoicePlay m;
      if (!service_cloud_comm::core::decode_voice_command(j, device_id_, m, err)) { reject(topic, err, j); return; }
      pub_voice_->publish(m);
      RCLCPP_INFO(this->get_logger(), "cmd/voice forwarded: text='%s' priority=%u volume=%u speaker=%d",
                  m.text.c_str(), m.priority, m.volume, m.speaker);
      // 回 ACK 到 cmd/ack：已受理并下发 /voice_play 给 driver_audio
      robot_msgs::msg::CommandAck ack;
      ack.ack_msg_id = m.header.msg_id;
      ack.ack_topic = "cmd/voice";
      ack.status = robot_msgs::msg::CommandAck::ACK_SUCCESS;
      ack.header.msg_id = gen_msg_id();
      ack.header.timestamp_ms = now_ms();
      ack.header.protocol_version = "1.3";
      ack.header.cart_id = device_id_;
      publish_mqtt(ack_topic_, service_cloud_comm::core::encode_command_ack(ack), uplink_qos_);
    } else if (topic == voice_config_topic_) {
      // 语音库 CRUD + 设备管理（8 种大写 action：QUERY/ADD/UPDATE/DELETE/REPLACE/ADD_DEVICE/UPDATE_DEVICE/DELETE_DEVICE）
      robot_msgs::msg::VoiceLibraryCommand m;
      if (!service_cloud_comm::core::decode_voice_library_command(j, device_id_, m, err)) {
        // decode 失败必须回 ACK_FAILED，不能只打日志（reject 已补 ACK 路径）
        reject(topic, err, j); return;
      }
      pub_voice_config_cmd_->publish(m);
      RCLCPP_INFO(this->get_logger(), "cmd/voice_config forwarded: action=%s dev=%u op=%s",
                  m.action.c_str(), m.device_index, m.operator_id.c_str());
      // 立即回 ACK_SUCCESS —— bridge 只负责转发到 ROS，不等待 driver_audio 处理结果
      robot_msgs::msg::CommandAck ack;
      ack.ack_msg_id = m.header.msg_id;
      ack.ack_topic = "cmd/voice_config";
      ack.status = robot_msgs::msg::CommandAck::ACK_SUCCESS;
      ack.header.msg_id = gen_msg_id();
      ack.header.timestamp_ms = now_ms();
      ack.header.protocol_version = "1.3";
      ack.header.cart_id = device_id_;
      publish_mqtt(ack_topic_, service_cloud_comm::core::encode_command_ack(ack), uplink_qos_);
    } else if (topic == config_topic_) {
      robot_msgs::msg::ConfigUpdate m;
      if (!service_cloud_comm::core::decode_config_update(j, device_id_, m, err)) { reject(topic, err, j); return; }
      pub_config_->publish(m);
      RCLCPP_INFO(this->get_logger(), "config/update forwarded: config=%s ver=%s action=%u",
                  m.config_id.c_str(), m.version.c_str(), m.action);
    } else if (topic == time_sync_resp_topic_) {
      robot_msgs::msg::TimeSyncResponse m;
      if (!service_cloud_comm::core::decode_time_sync_response(j, device_id_, m, err)) { reject(topic, err, j); return; }
      // 协议 2.2.8：t4 = 车端收到响应的瞬间
      m.t4 = now_ms();
      m.header.timestamp_ms = m.t4;
      pub_time_resp_->publish(m);
    } else {
      RCLCPP_DEBUG(this->get_logger(), "Cloud MQTT msg ignored: %s", topic.c_str());
    }
  }

  void reject(const std::string & topic, const std::string & err,
             const nlohmann::json & j = nlohmann::json()) {
    RCLCPP_ERROR(this->get_logger(), "payload rejected on %s: %s", topic.c_str(), err.c_str());
    // 关键修复：decode 失败必须回 ACK_FAILED，不能只打日志。
    // 旧代码 reject 只 log 不 ACK，导致云端命令丢失、不重试。
    try {
      std::string msg_id;
      auto mi = j.find("msg_id");
      if (mi != j.end() && !mi->is_null()) msg_id = mi->get<std::string>();
      if (!msg_id.empty()) {
        robot_msgs::msg::CommandAck ack;
        ack.ack_msg_id = msg_id;
        ack.ack_topic = topic;
        ack.status = robot_msgs::msg::CommandAck::ACK_FAILED;
        ack.error_code = err;
        ack.header.msg_id = gen_msg_id();
        ack.header.timestamp_ms = now_ms();
        ack.header.protocol_version = "1.3";
        ack.header.cart_id = device_id_;
        publish_mqtt(ack_topic_,
                      service_cloud_comm::core::encode_command_ack(ack), uplink_qos_);
      }
    } catch (...) {
      RCLCPP_WARN(this->get_logger(), "reject: ACK_FAILED send failed for topic %s", topic.c_str());
    }
  }

  // =========================================================================
  // v1.3 上行回调（ROS → MQTT）
  // =========================================================================
  void cloud_ack_callback(const robot_msgs::msg::CommandAck::SharedPtr msg) {
    publish_mqtt(ack_topic_, service_cloud_comm::core::encode_command_ack(*msg), uplink_qos_);
  }
  void cloud_task_event_callback(const robot_msgs::msg::TaskEvent::SharedPtr msg) {
    publish_mqtt(task_event_topic_, service_cloud_comm::core::encode_task_event(*msg), uplink_qos_);
  }
  void cloud_rfid_callback(const robot_msgs::msg::RfidInventory::SharedPtr msg) {
    // FINAL 帧（is_final=true, 全量标签 + verdict）设 MQTT retain=true：
    //   broker 会把最近一次 FINAL 作为 topic 的 retained message 保存，任何订阅方
    //   （云端 UI、模拟器、排障工具）重新连接后立刻收到，无需等下一个盘点会话。
    //   中间帧（is_final=false）不 retain，避免 broker 上堆积一串瞬时快照。
    // 其他上行 topic（state_report/alarm/notify/task/event/...）均为周期性或高频事件，
    //   UI 很快能看到新值；其中 ota_status/voice_library 还有 resend_last_* 补发机制，
    //   均无需 retain。
    publish_mqtt(rfid_topic_,
                 service_cloud_comm::core::encode_rfid_inventory(*msg),
                 uplink_qos_,
                 /*retain=*/msg->is_final);
  }
  void cloud_alarm_callback(const robot_msgs::msg::AlarmEvent::SharedPtr msg) {
    // 不直接 publish：突发多条告警会触发 broker 速率限制被踢。先入队，由
    // alarm_sender_loop 线程按 alarm_publish_interval_ms_ 逐条间隔发出。
    std::string payload = service_cloud_comm::core::encode_alarm_event(*msg).dump();
    {
      std::lock_guard<std::mutex> lk(alarm_queue_mutex_);
      alarm_payload_queue_.push(std::move(payload));
    }
    alarm_queue_cv_.notify_one();
  }
  void cloud_voice_library_callback(const robot_msgs::msg::VoiceLibraryReport::SharedPtr msg) {
    // driver_audio 发全量语音库上报 → bridge 转 MQTT voice/library
    try {
      auto j = service_cloud_comm::core::encode_voice_library_report(*msg);
      // 缓存最后一份全量上报：broker 抖动断连时，重连后由 resend_last_voice_report 补发
      {
        std::lock_guard<std::mutex> lk(voice_report_mutex_);
        last_voice_report_ = j;
        has_last_voice_report_ = true;
      }
      publish_mqtt(voice_library_topic_, j, uplink_qos_);
    } catch (const std::exception & e) {
      RCLCPP_ERROR(this->get_logger(), "voice library report encode/publish failed: %s", e.what());
    }
  }

  // 告警限速发送线程：从队列取一条 → publish → sleep interval，循环。
  // interval<=0 时退化为立即发送（保持原行为，但仍经队列保证顺序）。
  void alarm_sender_loop() {
    while (alarm_sender_running_.load(std::memory_order_acquire)) {
      std::string payload;
      {
        std::unique_lock<std::mutex> lk(alarm_queue_mutex_);
        alarm_queue_cv_.wait_for(lk, std::chrono::milliseconds(500),
          [this] {
            return !alarm_payload_queue_.empty() ||
                   !alarm_sender_running_.load(std::memory_order_relaxed);
          });
        if (!alarm_sender_running_.load(std::memory_order_relaxed)) break;
        if (alarm_payload_queue_.empty()) continue;
        payload = std::move(alarm_payload_queue_.front());
        alarm_payload_queue_.pop();
      }
      try {
        json j = json::parse(payload);
        publish_mqtt(alarm_notify_topic_, j, uplink_qos_);
      } catch (const std::exception & e) {
        RCLCPP_ERROR(this->get_logger(), "alarm sender publish failed: %s", e.what());
      }
      if (alarm_publish_interval_ms_ > 0) {
        std::this_thread::sleep_for(std::chrono::milliseconds(alarm_publish_interval_ms_));
      }
    }
  }
  void time_sync_req_callback(const robot_msgs::msg::TimeSyncRequest::SharedPtr msg) {
    publish_mqtt(time_sync_req_topic_, service_cloud_comm::core::encode_time_sync_request(*msg), uplink_qos_);
  }

  // /cloud/state：service_state_mgr（Phase 2）的权威状态上报；收到后标记接管，
  // 本桥停止本地拼装 state/report，避免双源冲突。
  void cloud_state_callback(const robot_msgs::msg::CartState::SharedPtr msg) {
    bool upload_now = false;
    {
      std::lock_guard<std::mutex> lk(state_mutex_);
      // 无论是否节流都刷新接管时间戳：periodic_report 的“双源让位”据此判断，
      // 不能因为云端转发被节流就退回本地拼装，否则会出现双源 state/report。
      last_cloud_state_stamp_ = this->now();

      // 关键安全/运营跳变立即上云（不受周期节流限制）：整车状态、急停、底盘故障码。
      // 注意不能对全字段做变化检测——GPS/BMS 每秒微变会使节流失效。
      const bool key_changed =
        !has_last_uploaded_state_key_ ||
        last_uploaded_system_state_ != msg->system_state ||
        last_uploaded_estop_ != msg->chassis.estop ||
        last_uploaded_fault_code_ != msg->chassis.fault_code;

      const rclcpp::Time now = this->now();
      const bool interval_elapsed =
        state_upload_min_interval_ms_ <= 0 ||
        !has_last_cloud_upload_stamp_ ||
        (now - last_cloud_upload_stamp_).seconds() * 1000.0 >=
          static_cast<double>(state_upload_min_interval_ms_);

      upload_now = key_changed || interval_elapsed;
      if (upload_now) {
        has_last_cloud_upload_stamp_ = true;
        last_cloud_upload_stamp_ = now;
        has_last_uploaded_state_key_ = true;
        last_uploaded_system_state_ = msg->system_state;
        last_uploaded_estop_ = msg->chassis.estop;
        last_uploaded_fault_code_ = msg->chassis.fault_code;
      }
    }
    // 被节流的帧仅跳过“上云转发”；本地 Kiosk 的 /local/cart/status 由 state_mgr
    // 经另一话题/节点按原 1Hz 发布，车内屏实时性不受影响。
    if (!upload_now) return;
    publish_mqtt(state_report_topic_, service_cloud_comm::core::encode_cart_state(*msg), uplink_qos_);
  }

  // OtaStatus -> ota/status（保持不变）
  void ota_status_callback(const robot_msgs::msg::OtaStatus::SharedPtr msg) {
    auto payload = service_cloud_comm::core::encode_ota_status(*msg);
    {
      std::lock_guard<std::mutex> lk(status_mutex_);
      last_status_ = payload;
      has_last_status_ = true;
    }
    publish_mqtt(ota_status_topic_, payload, 0);  // OTA 维持 QoS0，兼容既有验证
  }

  void bms_callback(const robot_msgs::msg::BatteryStatus::SharedPtr msg) { latest_bms_ = *msg; }
  void gps_callback(const robot_msgs::msg::GeoLocation::SharedPtr msg) { latest_gps_ = *msg; }
  void chassis_callback(const robot_msgs::msg::ChassisStatus::SharedPtr msg) { latest_chassis_ = *msg; }

  // 过渡期 state/report：从原始传感器拼装；若 /cloud/state 近期有数据则跳过（交棒给 Phase 2）
  void periodic_report() {
    bool cloud_state_owns = false;
    {
      std::lock_guard<std::mutex> lk(state_mutex_);
      cloud_state_owns = last_cloud_state_stamp_.nanoseconds() != 0 &&
        (this->now() - last_cloud_state_stamp_).seconds() < 2.0 * report_interval_ms_ / 1000.0;
    }
    if (cloud_state_owns) return;

    // 至少有 BMS 数据才上报（避免开机初期全 0 噪声）
    if (latest_bms_.soc == 0 && !latest_gps_.valid) return;

    robot_msgs::msg::CartState s;
    s.header.msg_id = gen_msg_id();
    s.header.timestamp_ms = now_ms();
    s.header.protocol_version = "1.3";
    s.header.cart_id = device_id_;
    s.cart_id = device_id_;
    s.system_state = robot_msgs::msg::CartState::STATE_IDLE;  // Phase 2 前桥侧只能报 IDLE
    s.battery = latest_bms_;
    s.location = latest_gps_;
    s.chassis.online = latest_chassis_.online;
    s.chassis.estop = false;
    s.chassis.fault_code = latest_chassis_.fault_code;
    // inventory / peripherals 留空：库存来源由各驱动/盘点节点在 Phase 2/3 填充
    publish_mqtt(state_report_topic_, service_cloud_comm::core::encode_cart_state(s), uplink_qos_);
  }

  void publish_mqtt(const std::string & topic, const json & j, int qos,
                    bool retain = false) {
    try {
      auto msg = mqtt::make_message(topic, j.dump());
      msg->set_qos(qos);
      msg->set_retained(retain);
      mqtt_client_->publish(msg);
    } catch (const std::exception & e) {
      if (!publish_error_logged_.exchange(true)) {
        RCLCPP_ERROR(this->get_logger(),
                     "MQTT publish failed: %s（断连期间的后续同类错误不再重复打印）", e.what());
      }
    }
  }

  // 重连后补发最后一条 OTA 状态（保持不变）
  void resend_last_status() {
    json payload;
    {
      std::lock_guard<std::mutex> lk(status_mutex_);
      if (!has_last_status_) return;
      payload = last_status_;
    }
    RCLCPP_INFO(this->get_logger(), "resend last OTA status after reconnect");
    publish_mqtt(ota_status_topic_, payload, 0);
  }

  // 重连后补发最后一份语音库全量上报（broker 抖动导致上行丢失时兜底）
  void resend_last_voice_report() {
    json payload;
    {
      std::lock_guard<std::mutex> lk(voice_report_mutex_);
      if (!has_last_voice_report_) return;
      payload = last_voice_report_;
    }
    RCLCPP_INFO(this->get_logger(), "resend last voice library report after reconnect");
    publish_mqtt(voice_library_topic_, payload, uplink_qos_);
  }

  std::shared_ptr<mqtt::async_client> mqtt_client_;
  std::unique_ptr<MqttCallbackHandler> callback_handler_;
  std::atomic<bool> connecting_{false};
  std::mutex status_mutex_;
  json last_status_;
  bool has_last_status_{false};
  // 最后一份语音库全量上报缓存，重连后补发（broker 抖动兜底）
  std::mutex voice_report_mutex_;
  json last_voice_report_;
  bool has_last_voice_report_{false};
  std::atomic<bool> publish_error_logged_{false};

  std::string device_id_;
  std::string mqtt_client_id_;  // 实际 MQTT 连接用的 client_id（默认 device_id+"-bridge"），避免与云端模拟器冲突
  int report_interval_ms_{5000};
  int state_upload_min_interval_ms_{10000};  // /cloud/state 上云节流间隔，0=不节流
  int mqtt_keep_alive_s_{15};               // MQTT keepalive，LWT 约 1.5× 后触发
  // /cloud/state 上云节流记账（仅在 cloud_state_callback 内、state_mutex_ 下访问）
  bool has_last_cloud_upload_stamp_{false};
  rclcpp::Time last_cloud_upload_stamp_;
  bool has_last_uploaded_state_key_{false};
  uint8_t last_uploaded_system_state_{0};
  bool last_uploaded_estop_{false};
  uint32_t last_uploaded_fault_code_{0};  // ChassisHealth.fault_code：uint32，0=无故障
  int downlink_qos_{1};
  int motion_qos_{0};
  int uplink_qos_{1};
  int alarm_publish_interval_ms_{250};  // 告警逐条发送间隔，0=不限速
  // 告警限速发送队列（突发告警 → 逐条间隔发出，避开 broker 突发断连）
  std::queue<std::string> alarm_payload_queue_;
  std::mutex alarm_queue_mutex_;
  std::condition_variable alarm_queue_cv_;
  std::thread alarm_sender_thread_;
  std::atomic<bool> alarm_sender_running_{true};
  std::atomic<uint64_t> msg_seq_{0};

  std::string ota_app_topic_, ota_chassis_topic_, ota_status_topic_;
  std::string order_topic_, cancel_topic_, query_topic_, motion_topic_;
  std::string device_topic_, voice_topic_, config_topic_, time_sync_resp_topic_;
  std::string ack_topic_, task_event_topic_, state_report_topic_;
  std::string rfid_topic_, alarm_notify_topic_, time_sync_req_topic_;
  std::string voice_config_topic_, voice_library_topic_;

  rclcpp::Publisher<robot_msgs::msg::OtaCommand>::SharedPtr pub_ota_cmd_;
  rclcpp::Subscription<robot_msgs::msg::OtaStatus>::SharedPtr sub_ota_status_;

  rclcpp::Publisher<robot_msgs::msg::OrderCommand>::SharedPtr pub_order_;
  rclcpp::Publisher<robot_msgs::msg::OrderCancel>::SharedPtr pub_cancel_;
  rclcpp::Publisher<robot_msgs::msg::TaskQuery>::SharedPtr pub_query_;
  rclcpp::Publisher<robot_msgs::msg::MotionCommand>::SharedPtr pub_motion_;
  rclcpp::Publisher<robot_msgs::msg::DeviceCommand>::SharedPtr pub_device_;
  rclcpp::Publisher<robot_msgs::msg::ConfigUpdate>::SharedPtr pub_config_;
  rclcpp::Publisher<robot_msgs::msg::TimeSyncResponse>::SharedPtr pub_time_resp_;
  rclcpp::Publisher<robot_msgs::msg::VoicePlay>::SharedPtr pub_voice_;
  rclcpp::Publisher<robot_msgs::msg::VoiceLibraryCommand>::SharedPtr pub_voice_config_cmd_;

  rclcpp::Subscription<robot_msgs::msg::CommandAck>::SharedPtr sub_cloud_ack_;
  rclcpp::Subscription<robot_msgs::msg::CommandAck>::SharedPtr sub_cmd_ack_;
  rclcpp::Subscription<robot_msgs::msg::TaskEvent>::SharedPtr sub_cloud_task_event_;
  rclcpp::Subscription<robot_msgs::msg::CartState>::SharedPtr sub_cloud_state_;
  rclcpp::Subscription<robot_msgs::msg::RfidInventory>::SharedPtr sub_cloud_rfid_;
  rclcpp::Subscription<robot_msgs::msg::AlarmEvent>::SharedPtr sub_cloud_alarm_;
  rclcpp::Subscription<robot_msgs::msg::TimeSyncRequest>::SharedPtr sub_time_req_;
  rclcpp::Subscription<robot_msgs::msg::VoiceLibraryReport>::SharedPtr sub_voice_library_;

  rclcpp::Subscription<robot_msgs::msg::BatteryStatus>::SharedPtr sub_bms_;
  rclcpp::Subscription<robot_msgs::msg::GeoLocation>::SharedPtr sub_gps_;
  rclcpp::Subscription<robot_msgs::msg::ChassisStatus>::SharedPtr sub_chassis_;
  rclcpp::Subscription<robot_msgs::msg::AlarmEvent>::SharedPtr sub_alarm_legacy_;
  rclcpp::TimerBase::SharedPtr timer_;

  robot_msgs::msg::BatteryStatus latest_bms_;
  robot_msgs::msg::GeoLocation latest_gps_;
  robot_msgs::msg::ChassisStatus latest_chassis_;

  std::mutex state_mutex_;
  rclcpp::Time last_cloud_state_stamp_{0, 0};  // 默认 RCL_ROS_TIME
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MqttCloudBridge>());
  rclcpp::shutdown();
  return 0;
}
