// =============================================================================
// auto_nav_node.cpp — 自动驾驶编排 ROS 壳（L4 App，算法团队与底盘的解耦网关）
// -----------------------------------------------------------------------------
// 职责（分层接口裁决 D6：本文件只做 ROS 收发，业务判断全在 core::AutoNavLogic）：
//   - 订阅算法输入：
//       /auto/cmd_vel      (CmdVel)   算法原始速度提议（不限幅）
//       /auto/heartbeat    (Bool)      算法存活信号（>=2Hz）
//       /auto/mode_cmd     (AutoNavMode) ARM / DISARM 请求
//   - 订阅车端回传：
//       /chassis/status    (ChassisStatus) 底盘就绪快照
//       /cmd_vel           (CmdVel)       读 source 字段判 RC 是否抢占
//   - 发布安全出口：
//       /auto/cmd_vel_safe (CmdVel, SRC_CLOUD) 限幅+状态机管控后的安全帧
//                          → state_mgr 订阅并喂入 MotionArbiter（SRC_CLOUD）
//       /auto/nav_status   (AutoNavStatus) 接管状态（1Hz + 跳变即发）
//
// 安全模型：
//   - 算法崩溃/断网 → 500ms 无心跳 → FAULT + 停止转发（state_mgr 500ms 运动看门狗兜底停车）
//   - 底盘急停/驻车/离线 → FAULT
//   - RC 遥控接管 → 暂停转发算法帧（仲裁天然 RC>SRC_CLOUD）
//   - 算法帧超限 → 限幅到 Limits
// =============================================================================
#include "rclcpp/rclcpp.hpp"
#include "app_auto_nav/auto_nav_logic.hpp"

#include "robot_msgs/msg/auto_nav_mode.hpp"
#include "robot_msgs/msg/auto_nav_status.hpp"
#include "robot_msgs/msg/chassis_status.hpp"
#include "robot_msgs/msg/cmd_vel.hpp"
#include "robot_msgs/msg/motion_command.hpp"
#include "std_msgs/msg/bool.hpp"

#include <atomic>
#include <chrono>
#include <memory>
#include <string>

using robot_msgs::msg::AutoNavMode;
using robot_msgs::msg::AutoNavStatus;
using robot_msgs::msg::ChassisStatus;
using robot_msgs::msg::CmdVel;
using robot_msgs::msg::MotionCommand;
namespace core = app_auto_nav::core;

class AutoNavNode : public rclcpp::Node {
 public:
  AutoNavNode() : Node("app_auto_nav") {
    // ---- 参数 ----
    this->declare_parameter("cart_id", "cart-0000001");
    this->declare_parameter("heartbeat_timeout_ms", 500);
    // 云端远控抢占窗口：/motion/command 在此窗口内有新帧 → auto 暂停转发
    this->declare_parameter("takeover_timeout_ms", 800);
    this->declare_parameter("max_linear_x", 1.0);
    this->declare_parameter("min_linear_x", -0.5);
    this->declare_parameter("max_angular_z", 1.0);
    this->declare_parameter("nav_status_hz", 1.0);

    cart_id_ = this->get_parameter("cart_id").as_string();
    hb_timeout_ms_ = static_cast<int64_t>(this->get_parameter("heartbeat_timeout_ms").as_int());
    takeover_timeout_ms_ = static_cast<int64_t>(this->get_parameter("takeover_timeout_ms").as_int());

    core::AutoNavLogic::Limits lim;
    lim.max_linear_x = static_cast<float>(this->get_parameter("max_linear_x").as_double());
    lim.min_linear_x = static_cast<float>(this->get_parameter("min_linear_x").as_double());
    lim.max_angular_z = static_cast<float>(this->get_parameter("max_angular_z").as_double());
    logic_.set_limits(lim);

    // ---- 发布 ----
    pub_safe_ = this->create_publisher<CmdVel>("/auto/cmd_vel_safe", 10);
    pub_status_ = this->create_publisher<AutoNavStatus>("/auto/nav_status", 10);

    // ---- 订阅：算法输入 ----
    sub_proposal_ = this->create_subscription<CmdVel>(
        "/auto/cmd_vel", 10,
        std::bind(&AutoNavNode::proposal_callback, this, std::placeholders::_1));
    sub_hb_ = this->create_subscription<std_msgs::msg::Bool>(
        "/auto/heartbeat", 10,
        std::bind(&AutoNavNode::heartbeat_callback, this, std::placeholders::_1));
    sub_mode_ = this->create_subscription<AutoNavMode>(
        "/auto/mode_cmd", 10,
        std::bind(&AutoNavNode::mode_callback, this, std::placeholders::_1));

    // ---- 订阅：车端回传 ----
    sub_chassis_ = this->create_subscription<ChassisStatus>(
        "/chassis/status", 10,
        std::bind(&AutoNavNode::chassis_callback, this, std::placeholders::_1));
    // 读仲裁输出的 source 字段判 RC 抢占（只订阅读，不参与发布）
    sub_arbiter_out_ = this->create_subscription<CmdVel>(
        "/cmd_vel", 10,
        std::bind(&AutoNavNode::arbiter_out_callback, this, std::placeholders::_1));
    // 云端远控原始帧：检测"云端远控抢占自动驾驶"（与 auto 同属 SRC_CLOUD，
    // 须直接读云端输入 /motion/command 才能判定 auto 让位）
    sub_cloud_remote_ = this->create_subscription<MotionCommand>(
        "/motion/command", 10,
        std::bind(&AutoNavNode::cloud_remote_callback, this, std::placeholders::_1));

    // ---- 定时器：50Hz 转发 + 1Hz 状态 ----
    tick_timer_ = this->create_wall_timer(
        std::chrono::milliseconds(20),
        std::bind(&AutoNavNode::tick, this));
    double hz = std::max(0.1, this->get_parameter("nav_status_hz").as_double());
    status_timer_ = this->create_wall_timer(
        std::chrono::milliseconds(static_cast<int>(1000.0 / hz)),
        std::bind(&AutoNavNode::publish_status, this));

    RCLCPP_INFO(this->get_logger(),
                "app_auto_nav started: cart_id=%s hb_timeout=%ldms lim=[%.2f..%.2f, ang<=%.2f]",
                cart_id_.c_str(), hb_timeout_ms_,
                lim.min_linear_x, lim.max_linear_x, lim.max_angular_z);
  }

 private:
  int64_t now_ms() const { return this->now().nanoseconds() / 1'000'000; }

  void proposal_callback(const CmdVel::SharedPtr msg) {
    core::AutoNavLogic::Proposal p;
    p.linear_x = msg->linear_x;
    p.angular_z = msg->angular_z;
    p.enable = msg->enable;
    p.expire_at_ms = msg->expire_at_ms;
    logic_.on_proposal(p);
  }
  void heartbeat_callback(const std_msgs::msg::Bool::SharedPtr msg) {
    if (msg->data) logic_.on_heartbeat(now_ms());
  }
  void mode_callback(const AutoNavMode::SharedPtr msg) {
    if (msg->command == AutoNavMode::CMD_ARM) {
      logic_.on_arm_request(now_ms());
      RCLCPP_INFO(this->get_logger(), "ARM requested: %s", msg->reason.c_str());
    } else if (msg->command == AutoNavMode::CMD_DISARM) {
      logic_.on_disarm_request();
      RCLCPP_INFO(this->get_logger(), "DISARM requested: %s", msg->reason.c_str());
    }
    publish_status();  // 状态变化即发
  }
  void chassis_callback(const ChassisStatus::SharedPtr msg) {
    logic_.on_chassis_snapshot(msg->online, msg->estop, msg->parked);
  }
  void arbiter_out_callback(const CmdVel::SharedPtr msg) {
    logic_.on_active_source(msg->source);
  }
  // 云端远控帧到达：记录时刻，触发 auto 让位窗口
  void cloud_remote_callback(const MotionCommand::SharedPtr) {
    logic_.on_cloud_remote_frame(now_ms());
  }

  // 50Hz 转发：限幅后发 /auto/cmd_vel_safe；不转发的周期留给 state_mgr 看门狗兜底
  void tick() {
    float lx = 0.0f, az = 0.0f;
    if (logic_.tick(now_ms(), hb_timeout_ms_, takeover_timeout_ms_, lx, az)) {
      CmdVel c;
      c.header.msg_id = cart_id_ + "-auto-" + std::to_string(++seq_);
      c.header.timestamp_ms = now_ms();
      c.header.protocol_version = "1.3";
      c.header.cart_id = cart_id_;
      c.linear_x = lx;
      c.angular_z = az;
      c.enable = true;
      c.source = CmdVel::SRC_CLOUD;   // 走云端远控通道进仲裁（RC 天然可抢占）
      c.control_session_id = "AUTO";
      c.seq = seq_;
      c.expire_at_ms = now_ms() + hb_timeout_ms_;
      c.note = "auto_nav";
      pub_safe_->publish(c);
      last_lx_ = lx;
      last_az_ = az;
    }
  }

  void publish_status() {
    AutoNavStatus s;
    s.header.msg_id = cart_id_ + "-autostatus-" + std::to_string(++seq_);
    s.header.timestamp_ms = now_ms();
    s.header.protocol_version = "1.3";
    s.header.cart_id = cart_id_;
    s.state = logic_.state();
    s.algorithm_heartbeat_ok = logic_.heartbeat_alive(now_ms(), hb_timeout_ms_);
    s.chassis_ready = logic_.chassis_ready();
    s.reason = logic_.reason();
    s.last_linear_x = last_lx_;
    s.last_angular_z = last_az_;
    pub_status_->publish(s);
  }

  // ---- 参数 / 状态 ----
  std::string cart_id_;
  int64_t hb_timeout_ms_{500};
  int64_t takeover_timeout_ms_{800};
  core::AutoNavLogic logic_;
  float last_lx_{0.0f};
  float last_az_{0.0f};
  std::atomic<uint64_t> seq_{0};

  // ---- ROS 句柄 ----
  rclcpp::Publisher<CmdVel>::SharedPtr pub_safe_;
  rclcpp::Publisher<AutoNavStatus>::SharedPtr pub_status_;
  rclcpp::Subscription<CmdVel>::SharedPtr sub_proposal_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr sub_hb_;
  rclcpp::Subscription<AutoNavMode>::SharedPtr sub_mode_;
  rclcpp::Subscription<ChassisStatus>::SharedPtr sub_chassis_;
  rclcpp::Subscription<CmdVel>::SharedPtr sub_arbiter_out_;
  rclcpp::Subscription<MotionCommand>::SharedPtr sub_cloud_remote_;
  rclcpp::TimerBase::SharedPtr tick_timer_;
  rclcpp::TimerBase::SharedPtr status_timer_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<AutoNavNode>());
  rclcpp::shutdown();
  return 0;
}
