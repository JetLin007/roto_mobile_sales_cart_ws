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
#include <vector>
#include <unordered_map>
#include <unordered_set>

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
    // 本地 broker 鉴权（2026-12-18 起宿主 mosquitto 关闭匿名）：
    // 空串 = CONNECT 不携带 username（兼容仍允许匿名的旧 broker）
    this->declare_parameter("mqtt_username", "");
    this->declare_parameter("mqtt_password", "");
    this->declare_parameter("cart_status_qos", 1);   // 接口裁决 D1
    this->declare_parameter("heartbeat_qos", 0);
    this->declare_parameter("time_sync_interval_ms", 10000);
    this->declare_parameter("timezone_offset", "+08:00");
    this->declare_parameter("timezone_id", "Asia/Shanghai");
    // Kiosk 心跳看门狗（协议 v1.3 §4.5：APK 每 2s 心跳，6s 未收到提示断开）
    this->declare_parameter("kiosk_watchdog_enabled", true);
    this->declare_parameter("kiosk_heartbeat_timeout_ms", 6000);
    this->declare_parameter("kiosk_watchdog_period_ms", 1000);
    // Kiosk 重连补发（协议 v1.3 §3.2.2/§4.5：主控主动补发未完成 + 取货展示中的任务）
    this->declare_parameter("task_replay_enabled", true);
    this->declare_parameter("task_cache_terminal_ttl_ms", 30000);
    this->declare_parameter("task_cache_pickup_ttl_ms", 900000);
    this->declare_parameter("task_cache_max_entries", 128);

    broker_ = get_parameter("mqtt_broker").as_string();
    port_ = static_cast<int>(get_parameter("mqtt_port").as_int());
    client_id_ = get_parameter("mqtt_client_id").as_string();
    mqtt_username_ = get_parameter("mqtt_username").as_string();
    mqtt_password_ = get_parameter("mqtt_password").as_string();
    if (mqtt_username_.empty()) {
      RCLCPP_INFO(this->get_logger(), "Local MQTT auth: anonymous (mqtt_username is empty)");
    } else {
      RCLCPP_INFO(this->get_logger(),
                  "Local MQTT auth: username=%s (password hidden)", mqtt_username_.c_str());
    }
    cart_status_qos_ = static_cast<int>(get_parameter("cart_status_qos").as_int());
    heartbeat_qos_ = static_cast<int>(get_parameter("heartbeat_qos").as_int());
    int ts_interval = static_cast<int>(get_parameter("time_sync_interval_ms").as_int());
    timezone_offset_ = get_parameter("timezone_offset").as_string();
    timezone_id_ = get_parameter("timezone_id").as_string();
    watchdog_enabled_ = get_parameter("kiosk_watchdog_enabled").as_bool();
    heartbeat_timeout_ms_ = static_cast<int64_t>(get_parameter("kiosk_heartbeat_timeout_ms").as_int());
    watchdog_period_ms_ = static_cast<int>(get_parameter("kiosk_watchdog_period_ms").as_int());
    task_replay_enabled_ = get_parameter("task_replay_enabled").as_bool();
    task_terminal_ttl_ms_ = static_cast<int64_t>(get_parameter("task_cache_terminal_ttl_ms").as_int());
    task_pickup_ttl_ms_ = static_cast<int64_t>(get_parameter("task_cache_pickup_ttl_ms").as_int());
    task_cache_max_entries_ = static_cast<size_t>(get_parameter("task_cache_max_entries").as_int());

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

    // Kiosk 心跳超时检测（只做"屏幕断开"提示与恢复补发，不改变车端/订单状态 —— §4.5）
    if (watchdog_enabled_) {
      watchdog_timer_ = this->create_wall_timer(
        std::chrono::milliseconds(watchdog_period_ms_),
        std::bind(&MqttPrivateBridge::check_kiosk_watchdog, this));
    }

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
          if (!mqtt_username_.empty()) {
            opts.set_user_name(mqtt_username_);
            opts.set_password(mqtt_password_);
          }
          mqtt_client_->connect(opts)->wait_for(std::chrono::seconds(10));
          RCLCPP_INFO(this->get_logger(),
                      "Connected to local MQTT %s (attempt #%d)", uri.c_str(), attempt);
          subscribe_local();
          // bridge 与本地 broker（重）连后，把缓存的最新任务快照重发一遍，
          // 弥补断连期间 kiosk 漏掉的 task/event（协议 §4.5 恢复补发，版本不变）
          replay_cached_tasks("local MQTT (re)connected");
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
      // 看门狗喂狗 + 离线→恢复边沿触发任务补发（协议 §4.5）
      last_heartbeat_ms_.store(now_ms());
      bool was_online = kiosk_online_.exchange(true);
      if (!was_online) {
        RCLCPP_INFO(this->get_logger(),
                    "KIOSK_ONLINE: 收到屏幕心跳，触发当前/未完成任务补发（协议 §3.2.2）");
        replay_cached_tasks("kiosk heartbeat recovered");
      }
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
    json j = service_cloud_comm::core::encode_task_event(*msg);
    publish_mqtt("local/task/event", j, cart_status_qos_);
    cache_task_event(j);
  }

  // ===== Kiosk 心跳看门狗（协议 v1.3 §4.5）=====
  // 仅判定"屏幕断开/恢复"并打日志；协议明确：屏幕离线不得使已有支付任务失败，
  // 也不改变整车状态机，制作/安全逻辑继续执行。
  void check_kiosk_watchdog() {
    const int64_t last = last_heartbeat_ms_.load();
    if (last == 0) {
      return;  // 启动后从未收到心跳，不产生离线告警（等首个心跳建立在线边沿）
    }
    const int64_t gap = now_ms() - last;
    if (kiosk_online_.load() && gap > heartbeat_timeout_ms_) {
      kiosk_online_.store(false);
      RCLCPP_WARN(this->get_logger(),
                  "KIOSK_OFFLINE: 已 %lldms 未收到屏幕心跳（阈值 %lldms，协议 §4.5）；"
                  "不影响已支付任务继续执行，屏幕恢复后自动补发任务状态",
                  static_cast<long long>(gap),
                  static_cast<long long>(heartbeat_timeout_ms_));
    }
    prune_task_cache();
  }

  // ===== Kiosk 重连补发（协议 v1.3 §3.2.2/§4.5）=====
  // 缓存每个 task_id 的最新一帧完整快照（含 event_version 与 actions[]）。
  // 注意：order_book 已把 UNLOCKED/DOOR_CLOSED 改为非终态（is_final=false，柜体
  // 动作以 PICKED_UP 为终态，见 order_book.cpp is_final_status），但协议 §3.2.2
  // 明确要求补发"仍在取货展示中的 PRODUCED/UNLOCKED 任务"，因此缓存淘汰仍只按
  // 业务 status 分类，不能直接用 is_final：
  //   kActive —— 仍有 QUEUED/EXECUTING 动作，未完成任务，不过期（仅容量保护）
  //   kPickup —— 全部动作处于 PRODUCED/UNLOCKED/DOOR_CLOSED/终态，即取货/柜门展示期，
  //              给一个较长 TTL（默认 15 分钟，覆盖取餐码展示窗口）
  //   kEnd    —— 全部动作 PICKED_UP/FAILED/CANCELLED/EXPIRED，仅保留短宽限 TTL，
  //              避免 kiosk 恰好在终态事件前后断线时拿不到最终结果
  enum class CachedKind { kActive, kPickup, kEnd };

  struct CachedTask {
    json payload;
    int64_t updated_ms{0};
    CachedKind kind{CachedKind::kActive};
  };

  static CachedKind classify_cached_task(const json & j) {
    static const std::unordered_set<std::string> kEndStatus = {
      "PICKED_UP", "FAILED", "CANCELLED", "EXPIRED"};
    static const std::unordered_set<std::string> kPickupStatus = {
      "PRODUCED", "UNLOCKED", "DOOR_CLOSED",
      "PICKED_UP", "FAILED", "CANCELLED", "EXPIRED"};
    if (!j.contains("actions") || !j["actions"].is_array() || j["actions"].empty()) {
      return CachedKind::kActive;  // 无 actions 时保守保留
    }
    bool all_end = true;
    bool all_pickup = true;
    for (const auto & a : j["actions"]) {
      if (!a.is_object()) continue;
      const std::string st = a.value("status", std::string{});
      if (kEndStatus.find(st) == kEndStatus.end()) all_end = false;
      if (kPickupStatus.find(st) == kPickupStatus.end()) all_pickup = false;
    }
    if (all_end) return CachedKind::kEnd;
    if (all_pickup) return CachedKind::kPickup;
    return CachedKind::kActive;
  }

  bool cached_task_fresh(const CachedTask & c, int64_t now_ms) const {
    if (c.kind == CachedKind::kActive) return true;
    const int64_t ttl = (c.kind == CachedKind::kEnd)
      ? task_terminal_ttl_ms_ : task_pickup_ttl_ms_;
    return now_ms - c.updated_ms <= ttl;
  }

  void cache_task_event(const json & j) {
    if (!task_replay_enabled_ || !j.is_object()) return;
    const std::string task_id = j.value("task_id", std::string{});
    if (task_id.empty()) return;
    const CachedKind kind = classify_cached_task(j);

    std::lock_guard<std::mutex> lock(task_cache_mutex_);
    auto it = task_cache_.find(task_id);
    if (it == task_cache_.end()) {
      if (task_cache_.size() >= task_cache_max_entries_) {
        // 容量保护：淘汰更新时间最旧的一条
        auto oldest = task_cache_.begin();
        for (auto p = task_cache_.begin(); p != task_cache_.end(); ++p) {
          if (p->second.updated_ms < oldest->second.updated_ms) oldest = p;
        }
        task_cache_.erase(oldest);
      }
      task_cache_.emplace(task_id, CachedTask{j, now_ms(), kind});
    } else {
      it->second.payload = j;  // 同 task_id 永远以最新 event_version 覆盖
      it->second.updated_ms = now_ms();
      it->second.kind = kind;
    }
  }

  void prune_task_cache() {
    if (!task_replay_enabled_) return;
    const int64_t now = now_ms();
    std::lock_guard<std::mutex> lock(task_cache_mutex_);
    for (auto it = task_cache_.begin(); it != task_cache_.end();) {
      if (!cached_task_fresh(it->second, now)) {
        it = task_cache_.erase(it);
      } else {
        ++it;
      }
    }
  }

  void replay_cached_tasks(const std::string & reason) {
    if (!task_replay_enabled_) return;
    std::vector<json> snapshots;
    {
      const int64_t now = now_ms();
      std::lock_guard<std::mutex> lock(task_cache_mutex_);
      snapshots.reserve(task_cache_.size());
      for (const auto & kv : task_cache_) {
        if (cached_task_fresh(kv.second, now)) snapshots.push_back(kv.second.payload);
      }
    }
    for (const auto & j : snapshots) {
      publish_mqtt("local/task/event", j, cart_status_qos_);
    }
    RCLCPP_INFO(this->get_logger(),
                "local/task/event 补发 %zu 帧缓存任务快照（触发：%s；event_version 保持不变）",
                snapshots.size(), reason.c_str());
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
  std::string mqtt_username_;
  std::string mqtt_password_;
  int cart_status_qos_{1};
  int heartbeat_qos_{0};
  std::string timezone_offset_;
  std::string timezone_id_;
  std::atomic<uint64_t> msg_seq_{0};

  // 心跳看门狗状态（heartbeat 回调在 paho 线程，watchdog 在 ROS timer 线程）
  bool watchdog_enabled_{true};
  int64_t heartbeat_timeout_ms_{6000};
  int watchdog_period_ms_{1000};
  std::atomic<int64_t> last_heartbeat_ms_{0};  // 0 = 从未收到
  std::atomic<bool> kiosk_online_{false};

  // task/event 最新快照缓存，供 Kiosk 重连 / bridge 重连时补发
  bool task_replay_enabled_{true};
  int64_t task_terminal_ttl_ms_{30000};
  int64_t task_pickup_ttl_ms_{900000};
  size_t task_cache_max_entries_{128};
  std::mutex task_cache_mutex_;
  std::unordered_map<std::string, CachedTask> task_cache_;

  rclcpp::Publisher<robot_msgs::msg::LocalOrderStart>::SharedPtr pub_local_order_start_;
  rclcpp::Publisher<robot_msgs::msg::LocalOrderCancel>::SharedPtr pub_local_order_cancel_;
  rclcpp::Publisher<robot_msgs::msg::LocalUiHeartbeat>::SharedPtr pub_local_ui_heartbeat_;
  rclcpp::Subscription<robot_msgs::msg::LocalUiStatus>::SharedPtr sub_local_cart_status_;
  rclcpp::Subscription<robot_msgs::msg::TaskEvent>::SharedPtr sub_task_event_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::TimerBase::SharedPtr watchdog_timer_;
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MqttPrivateBridge>());
  rclcpp::shutdown();
  return 0;
}
