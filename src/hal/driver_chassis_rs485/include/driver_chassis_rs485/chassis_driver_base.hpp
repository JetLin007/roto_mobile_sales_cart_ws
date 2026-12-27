#ifndef DRIVER_CHASSIS_RS485_CHASSIS_DRIVER_BASE_HPP_
#define DRIVER_CHASSIS_RS485_CHASSIS_DRIVER_BASE_HPP_

// ============================================================================
// chassis_driver_base — 底盘驱动 ROS 壳基类（架构 v1.2 §4.4 / §6.2）
//
// 分层（接口裁决 D6）：本类只做 ROS 相关的事——
//   - 订阅 /cmd_vel、/chassis/io_cmd，把 /cmd_vel 喂给纯逻辑 ChassisController
//   - 20ms 周期调用 controller_.tick()，按决策派发硬件操作（虚函数）
//   - 读硬件反馈 → 刷新在线判定 → 周期发布 /chassis/status、/chassis/mode、
//     /chassis/io_status（state_mgr 把这三者都当作 DRV_CHASSIS 心跳源）
//   - 提供 /chassis/ota/enter、/chassis/ota/exit 服务
//   所有安全判断（看门狗急停、限幅、模式互斥、离线降级）都在 core/ 里，
//   本文件不写安全分支。
//
// 子类只需实现 4 个纯虚硬件操作：stub（无硬件仿真）/ hw（termios Modbus）。
// ============================================================================

#include <atomic>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <string>

#include "rclcpp/rclcpp.hpp"

#include "driver_chassis_rs485/core/chassis_controller.hpp"

#include "robot_msgs/msg/chassis_io_cmd.hpp"
#include "robot_msgs/msg/chassis_io_status.hpp"
#include "robot_msgs/msg/chassis_mode.hpp"
#include "robot_msgs/msg/chassis_status.hpp"
#include "robot_msgs/msg/cmd_vel.hpp"
#include "robot_msgs/srv/chassis_ota_enter.hpp"
#include "robot_msgs/srv/chassis_ota_exit.hpp"
#include "robot_msgs/srv/chassis_ota_flash.hpp"
#include "robot_msgs/srv/chassis_parking.hpp"

namespace driver_chassis_rs485 {

// 一次反馈读回的数据（由 hw 层填充，base 层解释）
struct ChassisFeedback {
  int16_t actual_linear = 0;    // ×100（reg 0x0003，有符号）
  int16_t actual_angular = 0;   // ×100（reg 0x0004，有符号）
  uint16_t left_status = 0;     // reg 0x0005 CiA402 状态字
  uint16_t right_status = 0;    // reg 0x0006
  bool comm_ok = true;          // 本次读是否成功（总线层面）
  bool estop = false;           // 硬件急停状态（若固件有反映）
  uint32_t fault_code = 0;      // 硬件故障码（0=无）
  uint16_t fw_version_majmin = 0;  // reg 0x0008：(主<<8)|次；0=未知（旧固件/离线）
  uint16_t fw_version_patch = 0;   // reg 0x0009：修订号
};

class ChassisDriverBase : public rclcpp::Node {
 public:
  explicit ChassisDriverBase(const std::string &node_name = "chassis_driver");
  ~ChassisDriverBase() override = default;

 protected:
  // ---- 子类实现：硬件操作 ----
  virtual bool hw_open() = 0;                                          // 打开串口
  virtual bool hw_write_velocity(int16_t linear_reg, int16_t angular_reg) = 0;  // FC10
  virtual bool hw_write_estop() = 0;                                   // FC06 写 0x0002=2
  virtual bool hw_write_brake(bool lock) = 0;                          // FC06 写 0x0007：0=锁 2=自动
  virtual bool hw_read_feedback(ChassisFeedback &fb) = 0;              // FC03 读 0x0003~0x0004
  // 底盘固件 YMODEM 烧录：发 0x41 触发帧后在同一 RS485 线上完成传输。
  // progress 为进度回调（0..100）；失败时填 err 返回 false。
  using FlashProgressFn = std::function<void(uint8_t percent)>;
  virtual bool hw_flash_ota(const std::string &firmware_path,
                            uint32_t baudrate, const FlashProgressFn &progress,
                            std::string &err) = 0;

  int64_t now_ms() const;

 private:
  // ---- ROS 回调 ----
  void on_cmd_vel(const robot_msgs::msg::CmdVel::SharedPtr msg);
  void on_io_cmd(const robot_msgs::msg::ChassisIoCmd::SharedPtr msg);
  void on_ota_enter(const std::shared_ptr<robot_msgs::srv::ChassisOtaEnter::Request> req,
                    const std::shared_ptr<robot_msgs::srv::ChassisOtaEnter::Response> resp);
  void on_ota_exit(const std::shared_ptr<robot_msgs::srv::ChassisOtaExit::Request> req,
                   const std::shared_ptr<robot_msgs::srv::ChassisOtaExit::Response> resp);
  void on_ota_flash(const std::shared_ptr<robot_msgs::srv::ChassisOtaFlash::Request> req,
                    const std::shared_ptr<robot_msgs::srv::ChassisOtaFlash::Response> resp);
  void on_parking(const std::shared_ptr<robot_msgs::srv::ChassisParking::Request> req,
                  const std::shared_ptr<robot_msgs::srv::ChassisParking::Response> resp);

  // ---- 周期控制环 ----
  void control_loop();
  void publish_status(const ChassisFeedback &fb, int64_t now);
  void publish_mode(int64_t now);
  void publish_io_status(int64_t now);
  std::string gen_msg_id();

  // 参数
  std::string cart_id_;
  std::string protocol_version_ = "1.3";
  int control_period_ms_ = 20;

  // 纯逻辑核心
  std::unique_ptr<ChassisController> controller_;

  // ROS 句柄
  rclcpp::Publisher<robot_msgs::msg::ChassisStatus>::SharedPtr pub_status_;
  rclcpp::Publisher<robot_msgs::msg::ChassisMode>::SharedPtr pub_mode_;
  rclcpp::Publisher<robot_msgs::msg::ChassisIoStatus>::SharedPtr pub_io_status_;
  rclcpp::Subscription<robot_msgs::msg::CmdVel>::SharedPtr sub_cmd_vel_;
  rclcpp::Subscription<robot_msgs::msg::ChassisIoCmd>::SharedPtr sub_io_cmd_;
  rclcpp::Service<robot_msgs::srv::ChassisOtaEnter>::SharedPtr srv_ota_enter_;
  rclcpp::Service<robot_msgs::srv::ChassisOtaExit>::SharedPtr srv_ota_exit_;
  rclcpp::Service<robot_msgs::srv::ChassisOtaFlash>::SharedPtr srv_ota_flash_;
  rclcpp::Service<robot_msgs::srv::ChassisParking>::SharedPtr srv_parking_;
  rclcpp::TimerBase::SharedPtr timer_;

  // 运行时状态
  std::atomic<bool> hw_opened_{false};
  // OTA 烧录期间置位：控制环跳过一切串口收发（YMODEM 独占总线）
  std::atomic<bool> ota_busy_{false};
  int64_t last_tick_ms_ = -1;
  int64_t last_estop_sent_ms_ = -1;
  float odometry_m_ = 0.0f;
  uint64_t msg_seq_ = 0;
  std::string last_fw_version_;  // 固件版本变化时打一次日志

  // IO（本期 /chassis/io_cmd 为空实现，仅记录不转发硬件）
  std::mutex io_mutex_;
  bool io_turn_left_ = false;
  bool io_turn_right_ = false;
  bool io_buzzer_ = false;
};

}  // namespace driver_chassis_rs485

#endif  // DRIVER_CHASSIS_RS485_CHASSIS_DRIVER_BASE_HPP_
