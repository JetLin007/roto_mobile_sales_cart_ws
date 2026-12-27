// =============================================================================
// chassis_driver_base.cpp — 底盘驱动 ROS 壳基类实现
// （头文件注释见 chassis_driver_base.hpp，本文件不再重复分层说明）
// =============================================================================
#include "driver_chassis_rs485/chassis_driver_base.hpp"

#include <chrono>
#include <cstdio>
#include <thread>
#include <utility>

#include "driver_chassis_rs485/core/chassis_registers.hpp"

using robot_msgs::msg::ChassisIoCmd;
using robot_msgs::msg::ChassisIoStatus;
// 注意：不 `using robot_msgs::msg::ChassisMode;`，否则与本命名空间的
// enum class ChassisMode（chassis_controller.hpp）冲突。消息类型一律全限定。
using robot_msgs::msg::ChassisStatus;
using robot_msgs::msg::CmdVel;
using robot_msgs::srv::ChassisOtaEnter;
using robot_msgs::srv::ChassisOtaExit;
using robot_msgs::srv::ChassisOtaFlash;
using robot_msgs::srv::ChassisParking;

namespace driver_chassis_rs485 {

namespace {
// controller 模式枚举 → 消息常量（两者数值约定一致，显式映射更安全）
uint8_t mode_to_u8(ChassisMode m) {
  switch (m) {
    case ChassisMode::NORMAL:
      return ChassisStatus::MODE_NORMAL;
    case ChassisMode::OTA:
      return ChassisStatus::MODE_OTA;
    case ChassisMode::FAULT:
      return ChassisStatus::MODE_FAULT;
  }
  return ChassisStatus::MODE_FAULT;
}
}  // namespace

ChassisDriverBase::ChassisDriverBase(const std::string &node_name)
    : rclcpp::Node(node_name) {
  // ---- 参数 ----
  this->declare_parameter("serial_port", std::string("/dev/cart_485_port0"));
  this->declare_parameter("baudrate", 115200);
  this->declare_parameter("slave_id", 1);
  this->declare_parameter("control_period_ms", 20);
  this->declare_parameter("cmd_timeout_ms", 60);
  this->declare_parameter("offline_timeout_ms", 500);
  this->declare_parameter("online_window_ms", 60);
  this->declare_parameter("cart_id", std::string("cart-0000001"));
  this->declare_parameter("protocol_version", std::string("1.3"));

  cart_id_ = this->get_parameter("cart_id").as_string();
  protocol_version_ = this->get_parameter("protocol_version").as_string();
  control_period_ms_ = this->get_parameter("control_period_ms").as_int();

  // ---- 核心 ----
  ChassisController::Config cfg;
  cfg.cmd_timeout_ms =
      static_cast<int64_t>(this->get_parameter("cmd_timeout_ms").as_int());
  cfg.offline_timeout_ms =
      static_cast<int64_t>(this->get_parameter("offline_timeout_ms").as_int());
  cfg.online_window_ms =
      static_cast<int64_t>(this->get_parameter("online_window_ms").as_int());
  controller_ = std::make_unique<ChassisController>(cfg);

  // ---- 发布器 ----
  const auto qos = rclcpp::QoS(10);
  pub_status_ = this->create_publisher<ChassisStatus>("/chassis/status", qos);
  pub_mode_ = this->create_publisher<robot_msgs::msg::ChassisMode>("/chassis/mode", qos);
  pub_io_status_ =
      this->create_publisher<ChassisIoStatus>("/chassis/io_status", qos);

  // ---- 订阅器 ----
  sub_cmd_vel_ = this->create_subscription<CmdVel>(
      "/cmd_vel", qos,
      std::bind(&ChassisDriverBase::on_cmd_vel, this, std::placeholders::_1));
  sub_io_cmd_ = this->create_subscription<ChassisIoCmd>(
      "/chassis/io_cmd", qos,
      std::bind(&ChassisDriverBase::on_io_cmd, this, std::placeholders::_1));

  // ---- 服务 ----
  srv_ota_enter_ = this->create_service<ChassisOtaEnter>(
      "/chassis/ota/enter",
      std::bind(&ChassisDriverBase::on_ota_enter, this, std::placeholders::_1,
                std::placeholders::_2));
  srv_ota_exit_ = this->create_service<ChassisOtaExit>(
      "/chassis/ota/exit",
      std::bind(&ChassisDriverBase::on_ota_exit, this, std::placeholders::_1,
                std::placeholders::_2));
  srv_ota_flash_ = this->create_service<ChassisOtaFlash>(
      "/chassis/ota/flash",
      std::bind(&ChassisDriverBase::on_ota_flash, this, std::placeholders::_1,
                std::placeholders::_2));
  srv_parking_ = this->create_service<ChassisParking>(
      "/chassis/parking",
      std::bind(&ChassisDriverBase::on_parking, this, std::placeholders::_1,
                std::placeholders::_2));

  // ---- 控制环 ----
  timer_ = this->create_wall_timer(
      std::chrono::milliseconds(control_period_ms_),
      std::bind(&ChassisDriverBase::control_loop, this));

  RCLCPP_INFO(this->get_logger(),
              "chassis_driver base ready: period=%dms cmd_timeout=%ldms "
              "offline=%ldms window=%ldms",
              control_period_ms_, static_cast<long>(cfg.cmd_timeout_ms),
              static_cast<long>(cfg.offline_timeout_ms),
              static_cast<long>(cfg.online_window_ms));
}

int64_t ChassisDriverBase::now_ms() const {
  return this->now().nanoseconds() / 1'000'000;
}

std::string ChassisDriverBase::gen_msg_id() { return std::to_string(++msg_seq_); }

// ---------------------------------------------------------------------------
// 回调
// ---------------------------------------------------------------------------
void ChassisDriverBase::on_cmd_vel(const CmdVel::SharedPtr msg) {
  controller_->on_cmd_vel(now_ms(), msg->linear_x, msg->angular_z, msg->enable);
}

void ChassisDriverBase::on_io_cmd(const ChassisIoCmd::SharedPtr msg) {
  // 本期 /chassis/io_cmd 为空实现：接收但不转发到硬件（架构 E4 占位）。
  std::lock_guard<std::mutex> lk(io_mutex_);
  io_turn_left_ = msg->turn_left;
  io_turn_right_ = msg->turn_right;
  io_buzzer_ = msg->buzzer;
}

void ChassisDriverBase::on_ota_enter(
    const std::shared_ptr<ChassisOtaEnter::Request> req,
    const std::shared_ptr<ChassisOtaEnter::Response> resp) {
  (void)req;
  std::string err;
  const bool ok = controller_->enter_ota(now_ms(), err);
  resp->accepted = ok;
  if (ok) {
    // 先停车，再暂停轮询
    hw_write_estop();
    resp->error_code = "";
    resp->message = "entered OTA_MODE";
    RCLCPP_INFO(this->get_logger(), "/chassis/ota/enter accepted");
  } else {
    resp->error_code = "E_STATE";
    resp->message = err;
    RCLCPP_WARN(this->get_logger(), "/chassis/ota/enter rejected: %s",
                err.c_str());
  }
}

void ChassisDriverBase::on_ota_exit(
    const std::shared_ptr<ChassisOtaExit::Request> req,
    const std::shared_ptr<ChassisOtaExit::Response> resp) {
  std::string err;
  const bool ok = controller_->exit_ota(req->force, now_ms(), err);
  resp->accepted = ok;
  resp->error_code = ok ? std::string() : std::string("E_STATE");
  resp->message = ok ? std::string("exited OTA_MODE") : err;
  RCLCPP_INFO(this->get_logger(), "/chassis/ota/exit force=%d accepted=%d: %s",
              static_cast<int>(req->force), static_cast<int>(ok),
              resp->message.c_str());
}

void ChassisDriverBase::on_ota_flash(
    const std::shared_ptr<ChassisOtaFlash::Request> req,
    const std::shared_ptr<ChassisOtaFlash::Response> resp) {
  // 1. 进入 OTA 模式（停车、暂停运动派发）。若当前在 FAULT（底盘离线），
  //    先 force 复位再进 OTA——离线板恰恰是最需要刷机的场景。
  std::string err;
  if (!controller_->enter_ota(now_ms(), err)) {
    std::string ignored;
    controller_->exit_ota(true, now_ms(), ignored);
    if (!controller_->enter_ota(now_ms(), err)) {
      resp->accepted = false;
      resp->error_code = "E_STATE";
      resp->message = err;
      return;
    }
  }
  hw_write_estop();  // 烧录前再发一次急停，确保电机断电

  // 2. YMODEM 传输（阻塞数分钟，独占总线；控制环见 ota_busy_ 跳过串口）
  ota_busy_ = true;
  // 阻塞期间单线程 executor 不会跑控制环；起后台心跳线程持续发 /chassis/mode，
  // 避免 state_mgr 因 chassis 心跳 >1500ms 超时把整车降级 FAULT。
  std::atomic<bool> hb_stop{false};
  std::thread hb([this, &hb_stop]() {
    while (!hb_stop.load()) {
      publish_mode(now_ms());
      std::this_thread::sleep_for(std::chrono::milliseconds(200));
    }
  });
  const bool ok = hw_flash_ota(
      req->firmware_path, req->baudrate,
      [this](uint8_t pct) {
        RCLCPP_INFO(this->get_logger(), "chassis ota transfer %u%%", pct);
      },
      err);
  hb_stop = true;
  hb.join();
  ota_busy_ = false;

  // 3. 退出 OTA 模式：成功回 NORMAL（看门狗重新接管）；失败 force 退出，
  //    由控制环按离线判定自动标 FAULT，便于人工介入。
  std::string ignored;
  controller_->exit_ota(/*force=*/!ok, now_ms(), ignored);

  resp->accepted = ok;
  resp->error_code = ok ? std::string() : std::string("E_YMODEM");
  resp->message = ok ? "chassis firmware flashed" : err;
  RCLCPP_INFO(this->get_logger(), "/chassis/ota/flash accepted=%d: %s",
              static_cast<int>(ok), resp->message.c_str());
}

void ChassisDriverBase::on_parking(
    const std::shared_ptr<ChassisParking::Request> req,
    const std::shared_ptr<ChassisParking::Response> resp) {
  const bool engage = req->enable;
  const bool prev_parked = controller_->parked();
  std::string err;
  if (!controller_->set_parked(engage, now_ms(), err)) {
    resp->accepted = false;
    resp->parked = prev_parked;
    resp->error_code = "E_STATE";
    resp->message = err;
    RCLCPP_WARN(this->get_logger(), "/chassis/parking enable=%d rejected: %s",
                static_cast<int>(engage), err.c_str());
    return;
  }
  // 写硬件抱闸寄存器 0x0007（0=锁 1=释放）；串口懒打开
  if (!hw_opened_) {
    if (hw_open()) hw_opened_ = true;
  }
  if (!hw_opened_ || !hw_write_brake(engage)) {
    // 硬件写失败：回滚软件联锁状态，保持云端口径与实际一致
    std::string ignored;
    controller_->set_parked(prev_parked, now_ms(), ignored);
    resp->accepted = false;
    resp->parked = prev_parked;
    resp->error_code = "E_HW";
    resp->message = "chassis brake register write failed";
    RCLCPP_WARN(this->get_logger(), "/chassis/parking enable=%d hw write failed",
                static_cast<int>(engage));
    return;
  }
  resp->accepted = true;
  resp->parked = controller_->parked();
  resp->error_code = "";
  resp->message = engage ? "parking engaged (brake locked)" : "parking released";
  RCLCPP_INFO(this->get_logger(), "/chassis/parking enable=%d OK: %s",
              static_cast<int>(engage), resp->message.c_str());
}

// ---------------------------------------------------------------------------
// 20ms 控制环
// ---------------------------------------------------------------------------
void ChassisDriverBase::control_loop() {
  const int64_t now = now_ms();

  // OTA 烧录期间：YMODEM 独占串口，控制环只发状态、不碰硬件
  if (ota_busy_.load()) {
    publish_mode(now);
    return;
  }

  // 硬件懒打开（失败每周期重试）
  if (!hw_opened_) {
    if (hw_open()) {
      hw_opened_ = true;
      RCLCPP_INFO(this->get_logger(), "chassis hardware opened");
    } else {
      controller_->mark_feedback_fail(now);  // 打不开 → 离线
    }
  }

  // 1. 派发本周期动作
  const auto decision = controller_->tick(now);
  if (hw_opened_) {
    switch (decision.action) {
      case ChassisController::Action::WRITE_VELOCITY:
        hw_write_velocity(decision.linear_reg, decision.angular_reg);
        break;
      case ChassisController::Action::ESTOP:
        // 节流：避免每 20ms 重复发急停帧（首次/恢复必发）
        if (last_estop_sent_ms_ < 0 || (now - last_estop_sent_ms_) >= 200) {
          hw_write_estop();
          last_estop_sent_ms_ = now;
        }
        break;
      case ChassisController::Action::IDLE:
        break;
    }
  }

  // 2. 读反馈 → 刷新在线 + 里程
  ChassisFeedback fb;
  bool fb_ok = false;
  if (hw_opened_) {
    fb_ok = hw_read_feedback(fb);
  }
  if (fb_ok && fb.comm_ok) {
    controller_->mark_feedback_ok(now);
    if (last_tick_ms_ > 0) {
      const float dt = static_cast<float>(now - last_tick_ms_) / 1000.0f;
      odometry_m_ += reg_to_vel(fb.actual_linear) * dt;
    }
  } else {
    controller_->mark_feedback_fail(now);
  }
  last_tick_ms_ = now;

  // 3. 发布（state_mgr 把这三者都当 DRV_CHASSIS 心跳 → 每周期都发）
  publish_status(fb, now);
  publish_mode(now);
  publish_io_status(now);
}

void ChassisDriverBase::publish_status(const ChassisFeedback &fb, int64_t now) {
  ChassisStatus m;
  m.header.msg_id = gen_msg_id();
  m.header.timestamp_ms = now;
  m.header.protocol_version = protocol_version_;
  m.header.cart_id = cart_id_;
  m.linear_x = reg_to_vel(fb.actual_linear);
  m.angular_z = reg_to_vel(fb.actual_angular);
  m.odometry_m = odometry_m_;
  // MCU 无独立心跳寄存器：用成功反馈计数作为在线代理（注释见 chassis_controller）
  m.mcu_heartbeat = static_cast<uint16_t>(controller_->heartbeat() & 0xFFFF);
  m.mode = mode_to_u8(controller_->mode());
  m.fault_code = fb.fault_code ? fb.fault_code : controller_->fault_code();
  m.estop = controller_->estop_latched() || fb.estop;
  m.online = controller_->online(now);
  m.parked = controller_->parked();
  if (fb.fw_version_majmin != 0) {
    char buf[24];
    std::snprintf(buf, sizeof(buf), "v%u.%u.%u",
                  (fb.fw_version_majmin >> 8) & 0xFF,
                  fb.fw_version_majmin & 0xFF, fb.fw_version_patch);
    m.firmware_version = buf;
  }
  if (m.firmware_version != last_fw_version_) {
    last_fw_version_ = m.firmware_version;
    if (!m.firmware_version.empty()) {
      RCLCPP_INFO(this->get_logger(), "chassis firmware version: %s",
                  m.firmware_version.c_str());
    }
  }
  pub_status_->publish(m);
}

void ChassisDriverBase::publish_mode(int64_t now) {
  robot_msgs::msg::ChassisMode m;
  m.header.msg_id = gen_msg_id();
  m.header.timestamp_ms = now;
  m.header.protocol_version = protocol_version_;
  m.header.cart_id = cart_id_;
  m.mode = mode_to_u8(controller_->mode());
  m.reason_code = controller_->fault_code();
  m.reason = controller_->fault_reason();
  pub_mode_->publish(m);
}

void ChassisDriverBase::publish_io_status(int64_t now) {
  std::lock_guard<std::mutex> lk(io_mutex_);
  ChassisIoStatus m;
  m.header.msg_id = gen_msg_id();
  m.header.timestamp_ms = now;
  m.header.protocol_version = protocol_version_;
  m.header.cart_id = cart_id_;
  m.estop = controller_->estop_latched();
  m.turn_left = io_turn_left_;
  m.turn_right = io_turn_right_;
  m.buzzer_active = io_buzzer_;
  m.io_fault_code = 0;  // 本期 IO 为空实现，无故障
  pub_io_status_->publish(m);
}

}  // namespace driver_chassis_rs485
