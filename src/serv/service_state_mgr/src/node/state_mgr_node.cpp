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
#include "service_state_mgr/core/motion_arbiter.hpp"

#include "robot_msgs/msg/alarm_event.hpp"
#include "robot_msgs/msg/battery_status.hpp"
#include "robot_msgs/msg/cart_state.hpp"
#include "robot_msgs/msg/chassis_io_status.hpp"
#include "robot_msgs/msg/chassis_mode.hpp"
#include "robot_msgs/msg/chassis_status.hpp"
#include "robot_msgs/msg/geo_location.hpp"
#include "robot_msgs/msg/gpio_status.hpp"
#include "robot_msgs/msg/local_ui_status.hpp"
#include "robot_msgs/msg/command_ack.hpp"
#include "robot_msgs/msg/device_command.hpp"
#include "robot_msgs/msg/motion_command.hpp"
#include "robot_msgs/msg/cmd_vel.hpp"
#include "robot_msgs/msg/inventory_module.hpp"
#include "robot_msgs/msg/peripheral_health.hpp"
#include "robot_msgs/msg/peripheral_material.hpp"
#include "robot_msgs/msg/sku_stock.hpp"
#include "robot_msgs/srv/state_get.hpp"
#include "robot_msgs/srv/state_set.hpp"
#include "robot_msgs/srv/chassis_parking.hpp"
#include "robot_msgs/srv/gpio_lock.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/u_int8.hpp"

#include <algorithm>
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
using robot_msgs::msg::GpioStatus;
using robot_msgs::msg::LocalUiStatus;
using robot_msgs::msg::CommandAck;
using robot_msgs::msg::DeviceCommand;
using robot_msgs::msg::MotionCommand;
using robot_msgs::msg::CmdVel;
using robot_msgs::srv::StateGet;
using robot_msgs::srv::StateSet;
using robot_msgs::srv::ChassisParking;
using robot_msgs::srv::GpioLock;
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
    this->declare_parameter("fault_auto_recover", false); // 模拟模式：FAULT 后心跳恢复自动自愈（生产关闭，需人工复位）
    this->declare_parameter("fault_auto_recover_grace_ms", 3000); // 自愈前心跳需持续正常的时长(ms)
    this->declare_parameter("critical_drivers",
                            std::vector<std::string>{"chassis", "bms"});
    this->declare_parameter("motion_watchdog_ms", 500); // 远控无有效帧超此时长 → 强制停车（协议 2.2.4）
    // 门锁：遥控 A/B/C/D 门键 → /remote/door → /gpio/lock；/gpio/status 的 DI 上报 door_status
    this->declare_parameter("remote_door_topic", "/remote/door");
    this->declare_parameter("gpio_status_topic", "/gpio/status");
    this->declare_parameter("gpio_lock_service", "/gpio/lock");
    this->declare_parameter("door_open_level", 1);  // DI 位=该值表示门开（1=触发即开门，0=反相）
    door_open_level_ = static_cast<int>(this->get_parameter("door_open_level").as_int());

    cart_id_ = this->get_parameter("cart_id").as_string();
    double hz = this->get_parameter("state_publish_hz").as_double();
    heartbeat_timeout_ms_ = static_cast<int64_t>(this->get_parameter("heartbeat_timeout_ms").as_int());
    self_check_timeout_ms_ = static_cast<int64_t>(this->get_parameter("self_check_timeout_ms").as_int());
    react_to_critical_alarm_ = this->get_parameter("react_to_critical_alarm").as_bool();
    motion_watchdog_ms_ = static_cast<int64_t>(this->get_parameter("motion_watchdog_ms").as_int());
    core_.set_critical_drivers(this->get_parameter("critical_drivers").as_string_array());
    core_.set_fault_auto_recover(this->get_parameter("fault_auto_recover").as_bool(),
                                 static_cast<int64_t>(this->get_parameter("fault_auto_recover_grace_ms").as_int()));

    // ---- 发布者 ----
    // /cloud/state：权威状态上报 → service_cloud_comm 转 MQTT state/report
    pub_cloud_state_ = this->create_publisher<CartState>("/cloud/state", 10);
    // /local/cart/status：面向 APK 的精简状态 → service_local_comm 转 MQTT local/cart/status
    pub_local_status_ = this->create_publisher<LocalUiStatus>("/local/cart/status", 10);
    // /cmd_vel：远控运动仲裁输出 + 会话结束/看门狗强制停车（安全兜底；唯一云端运动出口）
    pub_cmd_vel_ = this->create_publisher<CmdVel>("/cmd_vel", 10);
    // /cloud/ack：cmd/device（ENTER/EXIT_REMOTE）的命令回执 → service_cloud_comm 转 cmd/ack
    pub_cloud_ack_ = this->create_publisher<CommandAck>("/cloud/ack", 10);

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
    // 远控会话开关（协议 2.2.5 cmd/device ENTER_REMOTE/EXIT_REMOTE）
    // → 驱动 IDLE↔REMOTE_DRIVE（架构 §6.9）；非 IDLE 进入会被互斥裁决拒绝
    sub_device_cmd_ = this->create_subscription<DeviceCommand>(
        "/device/command", 10,
        std::bind(&StateMgrNode::device_command_callback, this, std::placeholders::_1));
    // 远控运动指令（协议 2.2.4 cmd/motion）→ 仲裁后转发 /cmd_vel
    sub_motion_ = this->create_subscription<MotionCommand>(
        "/motion/command", 10,
        std::bind(&StateMgrNode::motion_callback, this, std::placeholders::_1));
    // 2.4G 遥控指令（SRC_RC，仲裁最高优先级）：须与 driver_remote 的 output_topic 一致
    this->declare_parameter("remote_cmd_topic", "/remote/cmd");
    const std::string remote_topic = this->get_parameter("remote_cmd_topic").as_string();
    sub_remote_ = this->create_subscription<CmdVel>(
        remote_topic, 10,
        std::bind(&StateMgrNode::remote_callback, this, std::placeholders::_1));
    // 自动驾驶安全帧（app_auto_nav 限幅+状态机管控后的输出）→ 仲裁（SRC_CLOUD）。
    // 算法团队绝不直接发 /cmd_vel；本订阅是算法指令进入仲裁的唯一桥接点。
    this->declare_parameter("auto_cmd_topic", "/auto/cmd_vel_safe");
    const std::string auto_topic = this->get_parameter("auto_cmd_topic").as_string();
    sub_auto_ = this->create_subscription<CmdVel>(
        auto_topic, 10,
        std::bind(&StateMgrNode::auto_callback, this, std::placeholders::_1));
    // 2.4G 遥控驻车按键事件（Q1200 备用1=驻车 true / START=解除驻车 false）
    this->declare_parameter("remote_parking_topic", "/remote/parking");
    const std::string remote_parking_topic =
        this->get_parameter("remote_parking_topic").as_string();
    sub_remote_parking_ = this->create_subscription<std_msgs::msg::Bool>(
        remote_parking_topic, 10,
        std::bind(&StateMgrNode::remote_parking_callback, this, std::placeholders::_1));
    // 2.4G 遥控门键 A/B/C/D → 门锁通道 1~4（转发到 /gpio/lock）
    const std::string remote_door_topic =
        this->get_parameter("remote_door_topic").as_string();
    sub_remote_door_ = this->create_subscription<std_msgs::msg::UInt8>(
        remote_door_topic, 10,
        std::bind(&StateMgrNode::remote_door_callback, this, std::placeholders::_1));
    // driver_gpio 状态（DI 门磁位图 → state/report.inventory[].door_status）
    const std::string gpio_status_topic =
        this->get_parameter("gpio_status_topic").as_string();
    sub_gpio_status_ = this->create_subscription<GpioStatus>(
        gpio_status_topic, 10,
        std::bind(&StateMgrNode::gpio_status_callback, this, std::placeholders::_1));

    // ---- 服务 ----
    srv_get_ = this->create_service<StateGet>(
        "/state/get",
        std::bind(&StateMgrNode::on_get, this, std::placeholders::_1, std::placeholders::_2));
    srv_set_ = this->create_service<StateSet>(
        "/state/set",
        std::bind(&StateMgrNode::on_set, this, std::placeholders::_1, std::placeholders::_2));
    // 底盘驻车/解除驻车（cmd/device PARKING_BRAKE/PARKING_RELEASE → /chassis/parking）
    srv_parking_client_ = this->create_client<ChassisParking>("/chassis/parking");
    // 门锁开锁服务（遥控 A/B/C/D → driver_gpio，软件脉冲后自动上锁）
    srv_gpio_lock_client_ =
        this->create_client<GpioLock>(this->get_parameter("gpio_lock_service").as_string());

    // 记录启动时刻，用于 INIT 自检截止判定
    start_ms_ = now_ms();

    // ---- 定时器 ----
    int publish_ms = std::max(100, static_cast<int>(1000.0 / std::max(hz, 0.1)));
    publish_timer_ = this->create_wall_timer(
        std::chrono::milliseconds(publish_ms),
        std::bind(&StateMgrNode::publish_snapshot, this));
    // 动态配置：state_publish_hz 被 config_node 远程 set 时，重建上报定时器（热更新，无需重启）
    param_cb_handle_ = this->add_on_set_parameters_callback(
        [this](const std::vector<rclcpp::Parameter> & params) {
          rcl_interfaces::msg::SetParametersResult result;
          result.successful = true;
          for (const auto & p : params) {
            if (p.get_name() == "state_publish_hz") {
              double new_hz = p.as_double();
              int new_ms = std::max(100, static_cast<int>(1000.0 / std::max(new_hz, 0.1)));
              publish_timer_->cancel();
              publish_timer_ = this->create_wall_timer(
                  std::chrono::milliseconds(new_ms),
                  std::bind(&StateMgrNode::publish_snapshot, this));
              RCLCPP_INFO(this->get_logger(),
                          "state_publish_hz hot-updated to %.3f (period=%dms)", new_hz, new_ms);
            }
          }
          return result;
        });
    // 看门狗 2Hz：心跳超时降级 + INIT 自检推进
    watchdog_timer_ = this->create_wall_timer(
        std::chrono::milliseconds(500),
        std::bind(&StateMgrNode::watchdog_tick, this));
    // 50Hz 运动仲裁输出：RC/CLOUD/LOCAL 按优先级合并 → /cmd_vel（底盘唯一运动入口）
    arbitrate_timer_ = this->create_wall_timer(
        std::chrono::milliseconds(20),
        std::bind(&StateMgrNode::arbitrate_tick, this));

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
  // 门锁模块状态：保存最新输出/DI 位图，publish_snapshot 映射到 door_status
  void gpio_status_callback(const GpioStatus::SharedPtr msg) {
    std::lock_guard<std::mutex> lk(snap_mutex_);
    latest_gpio_ = *msg;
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

  // 远控会话开关（协议 2.2.5 cmd/device）：
  //   ENTER_REMOTE → 切 REMOTE_DRIVE，成功则登记活动会话
  //   EXIT_REMOTE  → 切 IDLE + 清会话 + 强制停车（即使转移被拒也清会话/停车，安全兜底）
  // 其余 command（SET_TEMPERATURE/FORCE_UNLOCK/STOP）由对应业务/驱动节点消费，此处忽略。
  // 状态机已显式允许 IDLE↔REMOTE_DRIVE（state_machine.cpp L78/L83）；其余态（如 MAKING）
  // 进入 REMOTE_DRIVE 会被互斥裁决拒绝，reason 透传给云端审计。
  void device_command_callback(const DeviceCommand::SharedPtr msg) {
    using D = DeviceCommand;
    const int64_t now = now_ms();
    if (msg->command == D::CMD_ENTER_REMOTE) {
      auto r = core_.request_transition(
          CartState::STATE_REMOTE_DRIVE, "cloud_remote",
          "ENTER_REMOTE sid=" + msg->control_session_id + " auth=" + msg->auth_ref);
      RCLCPP_INFO(this->get_logger(), "ENTER_REMOTE -> REMOTE_DRIVE %s: %s",
                  r.accepted ? "OK" : "REJECTED", r.message.c_str());
      if (r.accepted) {
        core_.remote_enter(msg->control_session_id, now);
        publish_snapshot();
        publish_device_ack(msg->header.msg_id, CommandAck::ACK_SUCCESS);
      } else {
        publish_device_ack(msg->header.msg_id, CommandAck::ACK_FAILED, r.message);
      }
    } else if (msg->command == D::CMD_EXIT_REMOTE) {
      auto r = core_.request_transition(
          CartState::STATE_IDLE, "cloud_remote",
          "EXIT_REMOTE sid=" + msg->control_session_id);
      core_.remote_exit();
      publish_cmd_stop();
      RCLCPP_INFO(this->get_logger(), "EXIT_REMOTE -> IDLE %s: %s",
                  r.accepted ? "OK" : "REJECTED", r.message.c_str());
      publish_snapshot();
      // EXIT_REMOTE 即使转移被拒也清会话/停车（安全兜底），故一律回 SUCCESS
      publish_device_ack(msg->header.msg_id, CommandAck::ACK_SUCCESS);
    } else if (msg->command == D::CMD_PARKING_BRAKE ||
               msg->command == D::CMD_PARKING_RELEASE) {
      // 驻车/解除驻车：enable 为目标状态（true=驻车锁止，false=解除驻车）。
      // 解码层已优先取顶层/params.enable，缺失时按 command 推导默认值。
      const bool engage = msg->enable;
      if (engage) {
        publish_cmd_stop();  // 立即下发零速，配合底盘驻车联锁
      }
      handle_parking_cmd(engage, /*send_ack=*/true, msg->header.msg_id, "CLOUD");
    }
    // SET_TEMPERATURE / FORCE_UNLOCK / STOP 由 app_order_task 消费并回 ACK。
  }

  // 2.4G 遥控门键（Q1200 A/B/C/D → 通道 1~4）：转发到 driver_gpio /gpio/lock。
  // 遥控为人工安全兜底，不依赖整车状态（急停/静止时也可开门）。
  void remote_door_callback(const std_msgs::msg::UInt8::SharedPtr msg) {
    const uint8_t ch = msg->data;
    if (ch < 1 || ch > 16) {
      RCLCPP_WARN(this->get_logger(), "remote door ignored: invalid channel %u", ch);
      return;
    }
    if (!srv_gpio_lock_client_->service_is_ready()) {
      RCLCPP_WARN(this->get_logger(),
                  "remote door ch%u rejected: /gpio/lock service unavailable", ch);
      return;
    }
    auto req = std::make_shared<GpioLock::Request>();
    req->module_id = "";
    req->channel = ch;
    req->hold_ms = 0;  // 0 = driver_gpio 默认 pulse_ms
    req->source = "REMOTE";
    srv_gpio_lock_client_->async_send_request(
        req, [this, ch](rclcpp::Client<GpioLock>::SharedFuture future) {
          auto resp = future.get();
          if (resp->accepted) {
            RCLCPP_INFO(this->get_logger(), "remote door ch%u unlock OK: %s",
                        ch, resp->message.c_str());
          } else {
            RCLCPP_WARN(this->get_logger(), "remote door ch%u unlock FAILED: %s %s",
                        ch, resp->error_code.c_str(), resp->message.c_str());
          }
        });
  }

  // 2.4G 遥控驻车按键（/remote/parking Bool）：true=驻车（备用1），false=解除驻车（START）。
  // 与云端驻车走同一条底盘 /chassis/parking 链路，但不回云端 ACK。
  void remote_parking_callback(const std_msgs::msg::Bool::SharedPtr msg) {
    const bool engage = msg->data;
    if (engage) {
      publish_cmd_stop();  // 立即下发零速，配合底盘驻车联锁
    }
    handle_parking_cmd(engage, /*send_ack=*/false, "", "RC");
  }

  // 调用底盘 /chassis/parking 执行驻车/解除驻车，并按结果回 cmd/device ACK。
  // 驻车联锁在底盘驱动内强制生效（驻车期间忽略一切速度指令），无需在此门禁运动帧。
  void handle_parking_cmd(bool engage, bool send_ack,
                          const std::string & ack_msg_id,
                          const std::string & source) {
    if (!srv_parking_client_->service_is_ready()) {
      RCLCPP_WARN(this->get_logger(),
                  "%s PARKING %s rejected: /chassis/parking unavailable",
                  source.c_str(), engage ? "BRAKE" : "RELEASE");
      if (send_ack) {
        publish_device_ack(ack_msg_id, CommandAck::ACK_FAILED,
                           "chassis parking service unavailable");
      }
      return;
    }
    auto req = std::make_shared<ChassisParking::Request>();
    req->enable = engage;
    srv_parking_client_->async_send_request(
        req,
        [this, ack_msg_id, engage, send_ack, source](
            rclcpp::Client<ChassisParking>::SharedFuture future) {
          auto resp = future.get();
          if (resp->accepted) {
            RCLCPP_INFO(this->get_logger(), "%s PARKING %s OK: parked=%d (%s)",
                        source.c_str(), engage ? "BRAKE" : "RELEASE",
                        static_cast<int>(resp->parked), resp->message.c_str());
            if (send_ack) {
              publish_device_ack(ack_msg_id, CommandAck::ACK_SUCCESS);
            }
          } else {
            RCLCPP_WARN(this->get_logger(), "%s PARKING %s FAILED: %s (%s)",
                        source.c_str(), engage ? "BRAKE" : "RELEASE",
                        resp->error_code.c_str(), resp->message.c_str());
            if (send_ack) {
              publish_device_ack(
                  ack_msg_id, CommandAck::ACK_FAILED,
                  resp->error_code.empty() ? resp->message : resp->error_code);
            }
          }
        });
  }

  // cmd/device 命令回执（协议 2.2.11）：仅 ENTER/EXIT_REMOTE 在此发；其余 device
  // 命令的 ACK 由 app_order_task 发到 /cmd/ack，云端桥双订阅统一接收。
  void publish_device_ack(const std::string & ack_msg_id, uint8_t status,
                          const std::string & error_code = "") {
    CommandAck a;
    a.header.msg_id = cart_id_ + "-device-ack-" + std::to_string(++msg_seq_);
    a.header.timestamp_ms = now_ms();
    a.header.protocol_version = "1.3";
    a.header.cart_id = cart_id_;
    a.ack_msg_id = ack_msg_id;
    a.ack_topic = "cmd/device";
    a.status = status;
    a.error_code = error_code;
    a.query_result = CommandAck::QR_NONE;
    a.retryable = false;
    a.unexecuted = false;
    pub_cloud_ack_->publish(a);
  }

  // 远控运动指令（协议 2.2.4 cmd/motion）：先过 core 门禁（REMOTE_DRIVE +
  // 会话匹配 + seq 单调递增 + 未过期），放行后喂给 arbiter 统一按优先级仲裁。
  // 不再直接 publish /cmd_vel，统一由 arbitrate_tick 50Hz 输出。
  void motion_callback(const MotionCommand::SharedPtr msg) {
    const int64_t now = now_ms();
    if (!core_.admit_motion(msg->control_session_id, msg->seq,
                            msg->expire_at_ms, now)) {
      return;  // 丢弃：状态外 / 非授权会话 / 乱序回退 / 过期帧
    }
    core::MotionArbiter::Frame f;
    f.source = core::MotionArbiter::SRC_CLOUD;
    f.linear_x = msg->linear_x;
    f.linear_y = 0.0f;                 // 差速底盘横移恒为 0
    f.angular_z = msg->angular_z;
    f.enable = msg->enable;
    f.seq = msg->seq;
    f.expire_at_ms = msg->expire_at_ms;
    f.control_session_id = msg->control_session_id;
    f.msg_id = msg->header.msg_id;
    f.timestamp_ms = msg->header.timestamp_ms;
    f.protocol_version = msg->header.protocol_version;
    f.cart_id = msg->header.cart_id;
    arbiter_.feed(f);
  }

  // 2.4G 遥控指令（SRC_RC，仲裁最高优先级，任何状态可用）：直接喂 arbiter，
  // 不做状态门禁——遥控是人工安全兜底，优先级高于云端会话。driver_remote
  // 已在帧内自带安全联锁（信号丢失/急停 → enable=false），arbiter 透传即可。
  void remote_callback(const CmdVel::SharedPtr msg) {
    core::MotionArbiter::Frame f;
    f.source = core::MotionArbiter::SRC_RC;
    f.linear_x = msg->linear_x;
    f.linear_y = msg->linear_y;
    f.angular_z = msg->angular_z;
    f.enable = msg->enable;
    f.seq = msg->seq;
    f.expire_at_ms = msg->expire_at_ms;
    f.control_session_id = msg->control_session_id;
    f.note = msg->note;
    f.msg_id = msg->header.msg_id;
    f.timestamp_ms = msg->header.timestamp_ms;
    f.protocol_version = msg->header.protocol_version;
    f.cart_id = msg->header.cart_id;
    arbiter_.feed(f);
  }

  // 自动驾驶安全帧（app_auto_nav 输出，SRC_CLOUD）：直接喂 arbiter。
  // app_auto_nav 已做限幅/看门狗/RC 互斥，此处透传即可，不做状态门禁——
  // 自动驾驶与云端远控同属 SRC_CLOUD，谁后到覆盖谁；RC 优先级天然更高。
  void auto_callback(const CmdVel::SharedPtr msg) {
    core::MotionArbiter::Frame f;
    f.source = core::MotionArbiter::SRC_CLOUD;
    f.linear_x = msg->linear_x;
    f.linear_y = 0.0f;
    f.angular_z = msg->angular_z;
    f.enable = msg->enable;
    f.seq = msg->seq;
    f.expire_at_ms = msg->expire_at_ms;
    f.control_session_id = msg->control_session_id;
    f.note = msg->note.empty() ? "auto_nav" : msg->note;
    f.msg_id = msg->header.msg_id;
    f.timestamp_ms = msg->header.timestamp_ms;
    f.protocol_version = msg->header.protocol_version;
    f.cart_id = msg->header.cart_id;
    arbiter_.feed(f);
  }

  // 50Hz 仲裁输出：选最高优先级且未过期的来源帧透传 /cmd_vel；无有效帧则
  // 发停车兜底（确保底盘不会持续执行最后一帧指令）。
  void arbitrate_tick() {
    const int64_t now = now_ms();
    core::MotionArbiter::Frame f;
    if (arbiter_.select(now, f)) {
      CmdVel c;
      c.header.msg_id = f.msg_id;
      c.header.timestamp_ms = f.timestamp_ms;
      c.header.protocol_version = f.protocol_version.empty() ? "1.3" : f.protocol_version;
      c.header.cart_id = f.cart_id.empty() ? cart_id_ : f.cart_id;
      c.linear_x = f.linear_x;
      c.linear_y = f.linear_y;
      c.angular_z = f.angular_z;
      c.enable = f.enable;
      c.source = f.source;
      c.control_session_id = f.control_session_id;
      c.seq = f.seq;
      c.expire_at_ms = f.expire_at_ms;
      c.note = f.note;
      pub_cmd_vel_->publish(c);
    } else {
      publish_cmd_stop();
    }
  }

  // 下发全零 /cmd_vel：会话结束/看门狗过期时立即停车，避免最后一帧指令持续执行。
  // 注意保持 enable=true：这是“零速保持”而不是失能急停，否则 chassis 看门狗会把
  // 持续收到但 enable=false 的兜底帧判定为 cmd_valid=false，并触发 estop 锁存。
  void publish_cmd_stop() {
    CmdVel c;
    c.header.timestamp_ms = now_ms();
    c.header.protocol_version = "1.3";
    c.linear_x = 0.0f;
    c.angular_z = 0.0f;
    c.enable = true;
    c.source = robot_msgs::msg::CmdVel::SRC_CLOUD;
    pub_cmd_vel_->publish(c);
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
  // ---- 模拟库存/外设（Phase 3 云端联调用，真实硬件接入后替换为驱动数据）----
  std::vector<robot_msgs::msg::InventoryModule> build_mock_inventory() {
    using robot_msgs::msg::InventoryModule;
    using robot_msgs::msg::PeripheralMaterial;
    using robot_msgs::msg::SkuStock;
    std::vector<InventoryModule> inv;

    auto make_material = [](const std::string & id, uint32_t qty,
                            const std::string & unit, uint8_t src) {
      PeripheralMaterial m;
      m.material_id = id; m.qty = qty; m.unit = unit; m.source = src;
      return m;
    };
    auto make_sku = [](const std::string & sku, uint32_t qty, uint8_t src) {
      SkuStock s; s.sku = sku; s.qty = qty; s.source = src; return s;
    };

    InventoryModule coffee;
    coffee.module_id = "COFFEE-01";
    coffee.materials = {
        make_material("BEANS", 1200, "g", PeripheralMaterial::SOURCE_SENSOR),
        make_material("WATER", 8000, "ml", PeripheralMaterial::SOURCE_SENSOR),
        make_material("MILK", 2000, "ml", PeripheralMaterial::SOURCE_SENSOR)};
    coffee.temperature = 85.0f;
    coffee.door_status = "CLOSED";
    coffee.online = true;
    coffee.sku_stock = {make_sku("LATTE", 40, SkuStock::SOURCE_ESTIMATED),
                        make_sku("AMERICANO", 60, SkuStock::SOURCE_ESTIMATED)};
    inv.push_back(coffee);

    InventoryModule merch;
    merch.module_id = "MERCH-01";
    merch.materials = {make_material("CANS", 120, "pcs", PeripheralMaterial::SOURCE_RFID)};
    merch.temperature = 4.0f;
    merch.door_status = "CLOSED";
    merch.online = true;
    merch.sku_stock = {make_sku("COLA-330", 36, SkuStock::SOURCE_RFID),
                       make_sku("PEPSI-330", 24, SkuStock::SOURCE_RFID)};
    inv.push_back(merch);

    // 门状态来自 driver_gpio /gpio/status：按 channel_modules 找模块对应通道，
    // DI 位 == door_open_level → OPEN，否则 CLOSED；模块离线 → UNKNOWN。
    // （调用方 publish_snapshot 已持有 snap_mutex_，此处直接读 latest_gpio_）
    for (auto & mod : inv) {
      for (std::size_t i = 0; i < latest_gpio_.channel_modules.size() && i < 16; ++i) {
        if (latest_gpio_.channel_modules[i] != mod.module_id) continue;
        if (!latest_gpio_.online) {
          mod.door_status = "UNKNOWN";
        } else {
          const bool di = ((latest_gpio_.input_mask >> i) & 1u) != 0;
          mod.door_status = (di == (door_open_level_ != 0)) ? "OPEN" : "CLOSED";
        }
        break;
      }
    }
    return inv;
  }

  static std::vector<robot_msgs::msg::PeripheralHealth> build_mock_peripherals() {
    using robot_msgs::msg::PeripheralHealth;
    std::vector<PeripheralHealth> ph;
    for (const char * id : {"INVERTER-01", "VOICE-01", "VOICE-02",
                            "ICE-01", "LIGHT-01", "DISPLAY-01"}) {
      PeripheralHealth p; p.module_id = id; p.online = true;
      ph.push_back(p);
    }
    return ph;
  }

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
    // inventory[] / peripherals[]：当前为模拟数据（无外设时向云端展示完整结构）；
    // 真实硬件接入后由 driver_rs485_dev / RFID 盘点节点提供，替换 build_mock_* 即可。
    s.inventory = build_mock_inventory();
    s.peripherals = build_mock_peripherals();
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

    // 远控运动看门狗（协议 2.2.4）：REMOTE_DRIVE 期间超过 motion_watchdog_ms_ 无有效帧 → 强制停车
    if (core_.motion_stale(now, motion_watchdog_ms_)) {
      RCLCPP_WARN(this->get_logger(), "remote motion stale >%ldms -> force stop",
                  motion_watchdog_ms_);
      publish_cmd_stop();
    }
    // 状态已离开 REMOTE_DRIVE（如心跳降级 FAULT）但会话未清理 → 清会话 + 停车兜底
    if (core_.current_state() != CartState::STATE_REMOTE_DRIVE &&
        !core_.active_session_id().empty()) {
      core_.remote_exit();
      publish_cmd_stop();
    }
  }

  // ---- 核心（纯逻辑，内部已加锁）----
  core::StateMachine core_;
  core::MotionArbiter arbiter_;  // 多源运动指令优先级仲裁（RC>CLOUD>LOCAL）

  // ---- 参数 ----
  std::string cart_id_;
  int64_t heartbeat_timeout_ms_{1500};
  int64_t self_check_timeout_ms_{15000};
  bool react_to_critical_alarm_{true};
  int64_t motion_watchdog_ms_{500};
  int64_t start_ms_{0};

  // ---- 遥测快照（回调写、发布读，加锁保护）----
  std::mutex snap_mutex_;
  BatteryStatus latest_battery_;
  GeoLocation latest_location_;
  ChassisStatus latest_chassis_;
  GpioStatus latest_gpio_;
  int door_open_level_{1};  // DI 位=该值表示门开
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
  rclcpp::Subscription<DeviceCommand>::SharedPtr sub_device_cmd_;
  rclcpp::Subscription<MotionCommand>::SharedPtr sub_motion_;
  rclcpp::Subscription<CmdVel>::SharedPtr sub_remote_;
  rclcpp::Subscription<CmdVel>::SharedPtr sub_auto_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr sub_remote_parking_;
  rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr sub_remote_door_;
  rclcpp::Subscription<GpioStatus>::SharedPtr sub_gpio_status_;
  rclcpp::Publisher<CmdVel>::SharedPtr pub_cmd_vel_;
  rclcpp::Publisher<CommandAck>::SharedPtr pub_cloud_ack_;
  rclcpp::Service<StateGet>::SharedPtr srv_get_;
  rclcpp::Service<StateSet>::SharedPtr srv_set_;
  rclcpp::Client<ChassisParking>::SharedPtr srv_parking_client_;
  rclcpp::Client<GpioLock>::SharedPtr srv_gpio_lock_client_;
  rclcpp::TimerBase::SharedPtr publish_timer_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_handle_;
  rclcpp::TimerBase::SharedPtr watchdog_timer_;
  rclcpp::TimerBase::SharedPtr arbitrate_timer_;
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<StateMgrNode>());
  rclcpp::shutdown();
  return 0;
}
