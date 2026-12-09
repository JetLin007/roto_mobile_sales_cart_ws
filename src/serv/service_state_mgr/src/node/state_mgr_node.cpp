// =============================================================================
// state_mgr_node.cpp — 整车状态机 ROS 壳（架构 v1.2 §4.5 / §6.6）
// -----------------------------------------------------------------------------
// 分层（接口裁决 D6）：本文件只做 ROS 相关的事——
//   - 订阅各驱动 topic，把数据/心跳喂给纯逻辑核心 StateMachine
//   - 提供 /state/get、/state/set 服务（业务节点转移状态的唯一入口）
//   - 周期聚合 CartState 发布到 /cloud/state（云端桥转 state/report），
//     并派生 LocalUiStatus 发布到 /local/cart/status（内网桥转 APK）
//   所有业务判断（转移是否合法、自检、心跳降级）都在 core/state_machine 里，
//   本文件不写状态分支。
//
// 与 Phase 1 service_cloud_comm 的交接：
//   mqtt_cloud_bridge 当前订阅 /cloud/state；一旦本节点开始发布，
//   桥会自动停止其"过渡期本地拼装 state/report"逻辑，避免双源冲突
//   （见 mqtt_cloud_bridge.cpp cloud_state_callback / periodic_report）。
// =============================================================================
#include "rclcpp/rclcpp.hpp"
#include "service_state_mgr/core/state_machine.hpp"

#include "robot_msgs/msg/alarm_event.hpp"
#include "robot_msgs/msg/battery_status.hpp"
#include "robot_msgs/msg/cart_state.hpp"
#include "robot_msgs/msg/chassis_io_status.hpp"
#include "robot_msgs/msg/chassis_mode.hpp"
#include "robot_msgs/msg/chassis_status.hpp"
#include "robot_msgs/msg/geo_location.hpp"
#include "robot_msgs/msg/local_ui_status.hpp"
#include "robot_msgs/msg/remote_session.hpp"
#include "robot_msgs/msg/cmd_vel.hpp"
#include "robot_msgs/srv/state_get.hpp"
#include "robot_msgs/srv/state_set.hpp"

#include <atomic>
#include <chrono>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

using robot_msgs::msg::AlarmEvent;
using robot_msgs::msg::BatteryStatus;
using robot_msgs::msg::CartState;
using robot_msgs::msg::ChassisIoStatus;
using robot_msgs::msg::ChassisMode;
using robot_msgs::msg::ChassisStatus;
using robot_msgs::msg::GeoLocation;
using robot_msgs::msg::LocalUiStatus;
using robot_msgs::msg::RemoteSession;
using robot_msgs::msg::CmdVel;
using robot_msgs::srv::StateGet;
using robot_msgs::srv::StateSet;
namespace core = service_state_mgr::core;

class StateMgrNode : public rclcpp::Node {
 public:
  StateMgrNode() : Node("state_mgr") {
    // ---- 参数 ----
    this->declare_parameter("cart_id", "cart-0000001");
    this->declare_parameter("state_publish_hz", 1.0);      // /cloud/state 与 /local/cart/status 发布频率
    this->declare_parameter("heartbeat_timeout_ms", 1500); // 关键驱动心跳超时阈值
    this->declare_parameter("self_check_timeout_ms", 15000); // INIT 自检截止时间
    this->declare_parameter("react_to_critical_alarm", true); // 收到 CRITICAL 告警是否自动降级 FAULT
    this->declare_parameter("critical_drivers",
                            std::vector<std::string>{"chassis", "bms"});

    cart_id_ = this->get_parameter("cart_id").as_string();
    double hz = this->get_parameter("state_publish_hz").as_double();
    heartbeat_timeout_ms_ = static_cast<int64_t>(this->get_parameter("heartbeat_timeout_ms").as_int());
    self_check_timeout_ms_ = static_cast<int64_t>(this->get_parameter("self_check_timeout_ms").as_int());
    react_to_critical_alarm_ = this->get_parameter("react_to_critical_alarm").as_bool();
    core_.set_critical_drivers(this->get_parameter("critical_drivers").as_string_array());

    // ---- 发布者 ----
    // /cloud/state：权威状态上报 → service_cloud_comm 转 MQTT state/report
    pub_cloud_state_ = this->create_publisher<CartState>("/cloud/state", 10);
    // /local/cart/status：面向 APK 的精简状态 → service_local_comm 转 MQTT local/cart/status
    pub_local_status_ = this->create_publisher<LocalUiStatus>("/local/cart/status", 10);
    // /cmd_vel：远控会话结束/拒绝时下发停车（安全兜底；与 remote_handle 共用底盘入口）
    pub_cmd_stop_ = this->create_publisher<CmdVel>("/cmd_vel", 10);

    // ---- 订阅者（驱动心跳 + 遥测快照）----
    // 三个底盘 topic 都映射到同一个关键驱动 "chassis"，任一帧到达即刷新心跳
    sub_chassis_ = this->create_subscription<ChassisStatus>(
        "/chassis/status", 10,
        std::bind(&StateMgrNode::chassis_callback, this, std::placeholders::_1));
    sub_chassis_mode_ = this->create_subscription<ChassisMode>(
        "/chassis/mode", 10,
        std::bind(&StateMgrNode::chassis_mode_callback, this, std::placeholders::_1));
    sub_chassis_io_ = this->create_subscription<ChassisIoStatus>(
        "/chassis/io_status", 10,
        std::bind(&StateMgrNode::chassis_io_callback, this, std::placeholders::_1));
    sub_bms_ = this->create_subscription<BatteryStatus>(
        "/battery/status", 10,
        std::bind(&StateMgrNode::bms_callback, this, std::placeholders::_1));
    // GPS 为可选驱动（裁决 D3：GNSS 降为可选），不在 critical_drivers 默认列表中
    sub_gps_ = this->create_subscription<GeoLocation>(
        "/gps/fix", 10,
        std::bind(&StateMgrNode::gps_callback, this, std::placeholders::_1));
    // 关键告警自动降级（架构 §6.6 "设备异常 → FAULT" / "持续异常 → FAULT"）
    sub_alarm_ = this->create_subscription<AlarmEvent>(
        "/alarm/event", 10,
        std::bind(&StateMgrNode::alarm_callback, this, std::placeholders::_1));
    // 云端远控会话生命周期 → 驱动 IDLE↔REMOTE_DRIVE 转移（架构 §6.9 / §9.2）
    sub_remote_session_ = this->create_subscription<RemoteSession>(
        "/cloud/remote/session", 10,
        std::bind(&StateMgrNode::remote_session_callback, this, std::placeholders::_1));

    // ---- 服务 ----
    srv_get_ = this->create_service<StateGet>(
        "/state/get",
        std::bind(&StateMgrNode::on_get, this, std::placeholders::_1, std::placeholders::_2));
    srv_set_ = this->create_service<StateSet>(
        "/state/set",
        std::bind(&StateMgrNode::on_set, this, std::placeholders::_1, std::placeholders::_2));

    // 记录启动时刻，用于 INIT 自检截止判定
    start_ms_ = now_ms();

    // ---- 定时器 ----
    int publish_ms = std::max(100, static_cast<int>(1000.0 / std::max(hz, 0.1)));
    publish_timer_ = this->create_wall_timer(
        std::chrono::milliseconds(publish_ms),
        std::bind(&StateMgrNode::publish_snapshot, this));
    // 看门狗 2Hz：心跳超时降级 + INIT 自检推进
    watchdog_timer_ = this->create_wall_timer(
        std::chrono::milliseconds(500),
        std::bind(&StateMgrNode::watchdog_tick, this));

    RCLCPP_INFO(this->get_logger(),
                "state_mgr started: cart_id=%s, publish=%dms, hb_timeout=%ldms, self_check=%ldms",
                cart_id_.c_str(), publish_ms, heartbeat_timeout_ms_, self_check_timeout_ms_);
  }

 private:
  int64_t now_ms() const { return this->now().nanoseconds() / 1'000'000; }
  std::string gen_msg_id() { return cart_id_ + "-state-" + std::to_string(++msg_seq_); }

  // -------------------------------------------------------------------------
  // 驱动回调：更新遥测快照 + 刷新心跳
  // -------------------------------------------------------------------------
  void chassis_callback(const ChassisStatus::SharedPtr msg) {
    {
      std::lock_guard<std::mutex> lk(snap_mutex_);
      latest_chassis_ = *msg;
    }
    core_.heartbeat_seen(core::StateMachine::DRV_CHASSIS, now_ms());
  }
  void chassis_mode_callback(const ChassisMode::SharedPtr) {
    // 模式变化的业务含义（NORMAL/OTA/FAULT）由对应业务节点处理，
    // state_mgr 这里只把它当作底盘在线的心跳证据
    core_.heartbeat_seen(core::StateMachine::DRV_CHASSIS, now_ms());
  }
  void chassis_io_callback(const ChassisIoStatus::SharedPtr) {
    core_.heartbeat_seen(core::StateMachine::DRV_CHASSIS, now_ms());
  }
  void bms_callback(const BatteryStatus::SharedPtr msg) {
    {
      std::lock_guard<std::mutex> lk(snap_mutex_);
      latest_battery_ = *msg;
    }
    core_.heartbeat_seen(core::StateMachine::DRV_BMS, now_ms());
  }
  void gps_callback(const GeoLocation::SharedPtr msg) {
    {
      std::lock_guard<std::mutex> lk(snap_mutex_);
      latest_location_ = *msg;
    }
    core_.heartbeat_seen(core::StateMachine::DRV_GPS, now_ms());  // GPS 可选，不影响自检
  }

  // 关键告警 → 自动降级 FAULT（安全兜底；业务节点也可主动 /state/set FAULT）
  void alarm_callback(const AlarmEvent::SharedPtr msg) {
    if (!react_to_critical_alarm_) return;
    if (msg->level != AlarmEvent::LEVEL_CRITICAL) return;
    if (msg->status != AlarmEvent::STATUS_ACTIVE) return;
    auto r = core_.request_transition(
        CartState::STATE_FAULT, "alarm",
        msg->code + ":" + msg->message);
    if (r.accepted) {
      RCLCPP_WARN(this->get_logger(), "critical alarm -> FAULT: %s", r.message.c_str());
      publish_snapshot();  // 立即推送新状态，不等到周期
    }
  }

  // 远控会话生命周期：ENTERED → REMOTE_DRIVE；EXITED/EXPIRED/REJECTED → IDLE + 停车
  // 状态机已显式允许 IDLE↔REMOTE_DRIVE（state_machine.cpp L78/L83）；其余态（如 MAKING）
  // 进入 REMOTE_DRIVE 会被互斥裁决拒绝，reason 透传给云端审计。
  void remote_session_callback(const RemoteSession::SharedPtr msg) {
    const std::string reason =
        "remote_session sid=" + msg->control_session_id +
        " op=" + msg->operator_id + " reason=" + msg->reason;
    if (msg->state == RemoteSession::STATE_ENTERED) {
      auto r = core_.request_transition(CartState::STATE_REMOTE_DRIVE,
                                        "cloud_remote", reason);
      RCLCPP_INFO(this->get_logger(), "remote ENTERED -> REMOTE_DRIVE %s: %s",
                  r.accepted ? "OK" : "REJECTED", r.message.c_str());
      if (r.accepted) publish_snapshot();
    } else {
      // EXITED / EXPIRED / REJECTED：回到 IDLE 并强制停车（安全兜底）
      auto r = core_.request_transition(CartState::STATE_IDLE, "cloud_remote", reason);
      publish_remote_stop();
      RCLCPP_INFO(this->get_logger(), "remote state=%u -> IDLE %s: %s",
                  msg->state, r.accepted ? "OK" : "REJECTED", r.message.c_str());
      if (r.accepted) publish_snapshot();
    }
  }

  // 下发全零 /cmd_vel：断连/拒绝时立即停车，避免最后一帧指令持续执行
  void publish_remote_stop() {
    CmdVel c;
    c.header.timestamp_ms = now_ms();
    c.header.protocol_version = "1.3";
    c.linear_x = 0.0f;
    c.angular_z = 0.0f;
    c.enable = false;
    c.source = robot_msgs::msg::CmdVel::SRC_CLOUD;
    pub_cmd_stop_->publish(c);
  }

  // -------------------------------------------------------------------------
  // 服务回调
  // -------------------------------------------------------------------------
  void on_get(const std::shared_ptr<StateGet::Request>,
              const std::shared_ptr<StateGet::Response> resp) {
    resp->system_state = core_.current_state();
    resp->message = core_.current_message();
    resp->timestamp_ms = now_ms();
  }

  void on_set(const std::shared_ptr<StateSet::Request> req,
              const std::shared_ptr<StateSet::Response> resp) {
    const uint8_t before = core_.current_state();
    auto r = core_.request_transition(req->target_state, req->requester, req->reason);
    resp->accepted = r.accepted;
    resp->error_code = r.error_code;
    resp->current_state = r.current_state;
    if (r.accepted) {
      RCLCPP_INFO(this->get_logger(), "/state/set %s->%s by '%s' OK: %s",
                  core::StateMachine::state_name(before),
                  core::StateMachine::state_name(r.current_state),
                  req->requester.c_str(), r.message.c_str());
      publish_snapshot();
    } else {
      RCLCPP_WARN(this->get_logger(), "/state/set %s->%s rejected (%s): %s",
                  core::StateMachine::state_name(before),
                  core::StateMachine::state_name(req->target_state),
                  r.error_code.c_str(), r.message.c_str());
    }
  }

  // -------------------------------------------------------------------------
  // 周期发布：聚合 CartState → /cloud/state；派生 LocalUiStatus → /local/cart/status
  // -------------------------------------------------------------------------
  void publish_snapshot() {
    std::lock_guard<std::mutex> lk(snap_mutex_);
    const int64_t now = now_ms();
    const uint8_t sys = core_.current_state();

    // ---- /cloud/state：完整 CartState（云端 state/report 的权威来源）----
    CartState s;
    s.header.msg_id = gen_msg_id();
    s.header.timestamp_ms = now;
    s.header.protocol_version = "1.3";
    s.header.cart_id = cart_id_;
    s.cart_id = cart_id_;
    s.system_state = sys;
    s.battery = latest_battery_;
    s.location = latest_location_;
    s.chassis.online = latest_chassis_.online;
    s.chassis.estop = latest_chassis_.estop;
    s.chassis.fault_code = latest_chassis_.fault_code;
    // inventory[] / peripherals[] 留空：库存来源于 driver_rs485_dev 与 RFID 盘点节点，
    // Phase 3 接入后由对应节点填充并经本节点聚合（或直接发 /cloud/state 上层字段）。
    pub_cloud_state_->publish(s);

    // ---- /local/cart/status：APK 精简状态（OFFLINE 不发，LocalUiStatus 无此态）----
    if (sys != CartState::STATE_OFFLINE) {
      LocalUiStatus l;
      l.header.msg_id = gen_msg_id();
      l.header.timestamp_ms = now;
      l.header.protocol_version = "1.3";
      l.header.cart_id = cart_id_;
      l.state = sys;  // CartState 0..6 与 LocalUiStatus 枚举一一对应
      l.message = hint_message(sys);
      pub_local_status_->publish(l);
    }
    last_pub_state_ = sys;
  }

  // 面向 APK 用户的中文提示；FAULT 时用核心记录的具体故障原因
  std::string hint_message(uint8_t sys) const {
    using C = CartState;
    switch (sys) {
      case C::STATE_INIT:         return "车辆初始化中";
      case C::STATE_IDLE:         return "车辆待机中，可下单";
      case C::STATE_ORDERING:     return "请在屏幕完成下单与支付";
      case C::STATE_MAKING:       return "商品制作中，请稍候";
      case C::STATE_REMOTE_DRIVE: return "车辆处于远程维护状态，暂停新下单";
      case C::STATE_OTA:          return "车辆升级中，暂停服务";
      case C::STATE_FAULT:        return core_.current_message();
      default: return "";
    }
  }

  // -------------------------------------------------------------------------
  // 看门狗：心跳超时降级 + INIT 自检推进；状态变化时立即推送
  // -------------------------------------------------------------------------
  void watchdog_tick() {
    const int64_t now = now_ms();
    const int64_t deadline = start_ms_ + self_check_timeout_ms_;
    const uint8_t before = core_.current_state();
    core_.tick(now, heartbeat_timeout_ms_, deadline);
    const uint8_t after = core_.current_state();
    if (after != before) {
      RCLCPP_WARN(this->get_logger(), "watchdog state change %s -> %s: %s",
                  core::StateMachine::state_name(before),
                  core::StateMachine::state_name(after),
                  core_.current_message().c_str());
      publish_snapshot();
    }
  }

  // ---- 核心（纯逻辑，内部已加锁）----
  core::StateMachine core_;

  // ---- 参数 ----
  std::string cart_id_;
  int64_t heartbeat_timeout_ms_{1500};
  int64_t self_check_timeout_ms_{15000};
  bool react_to_critical_alarm_{true};
  int64_t start_ms_{0};

  // ---- 遥测快照（回调写、发布读，加锁保护）----
  std::mutex snap_mutex_;
  BatteryStatus latest_battery_;
  GeoLocation latest_location_;
  ChassisStatus latest_chassis_;
  int last_pub_state_{-1};  // -1 强制首帧发布
  std::atomic<uint64_t> msg_seq_{0};

  // ---- ROS 句柄 ----
  rclcpp::Publisher<CartState>::SharedPtr pub_cloud_state_;
  rclcpp::Publisher<LocalUiStatus>::SharedPtr pub_local_status_;
  rclcpp::Subscription<ChassisStatus>::SharedPtr sub_chassis_;
  rclcpp::Subscription<ChassisMode>::SharedPtr sub_chassis_mode_;
  rclcpp::Subscription<ChassisIoStatus>::SharedPtr sub_chassis_io_;
  rclcpp::Subscription<BatteryStatus>::SharedPtr sub_bms_;
  rclcpp::Subscription<GeoLocation>::SharedPtr sub_gps_;
  rclcpp::Subscription<AlarmEvent>::SharedPtr sub_alarm_;
  rclcpp::Subscription<RemoteSession>::SharedPtr sub_remote_session_;
  rclcpp::Publisher<CmdVel>::SharedPtr pub_cmd_stop_;
  rclcpp::Service<StateGet>::SharedPtr srv_get_;
  rclcpp::Service<StateSet>::SharedPtr srv_set_;
  rclcpp::TimerBase::SharedPtr publish_timer_;
  rclcpp::TimerBase::SharedPtr watchdog_timer_;
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<StateMgrNode>());
  rclcpp::shutdown();
  return 0;
}
