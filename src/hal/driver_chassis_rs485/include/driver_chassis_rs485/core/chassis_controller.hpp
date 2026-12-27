#ifndef DRIVER_CHASSIS_RS485_CORE_CHASSIS_CONTROLLER_HPP_
#define DRIVER_CHASSIS_RS485_CORE_CHASSIS_CONTROLLER_HPP_

#include <cstdint>
#include <string>

namespace driver_chassis_rs485 {

// ============================================================================
// 底盘安全控制器（纯 C++，D6 合规，可独立单测）
//
// 职责（架构 §4.4 / §6.2）：
//   1. 模式状态机：NORMAL ↔ OTA，异常 → FAULT（三态互斥）
//   2. 指令看门狗：NORMAL 下超过 cmd_timeout_ms 无 /cmd_vel → 强制急停
//   3. 速度限幅：linear_x ∈ [-1.39, 1.39]，angular_z 限幅
//   4. 通信在线判定：feedback 成功/失败 → online / 超时 FAULT
//
// 不碰串口、不碰 rclcpp；时间由外部注入 now_ms（与 state_machine core 同约定）。
// ============================================================================

enum class ChassisMode : uint8_t {
  NORMAL = 0,
  OTA = 1,
  FAULT = 2,
};

// 配置放类外（完整类型），避免 NSDMI 用作默认实参时报 "incomplete"。
struct ChassisControllerConfig {
  int64_t cmd_timeout_ms = 60;       // 3 帧 @20ms 无指令 → 急停
  int64_t offline_timeout_ms = 500;  // 连续无反馈超时 → FAULT
  float max_linear = 1.39f;          // m/s（协议 2.2.4）
  float max_angular = 1.5708f;       // rad/s（~90°/s）
  int64_t online_window_ms = 60;     // online 判定窗口
};

class ChassisController {
 public:
  using Config = ChassisControllerConfig;

  // 每个控制周期的决策
  enum class Action {
    WRITE_VELOCITY,  // 写目标速度（FC10）
    ESTOP,           // 急停（FC06 写 0x0002=2）
    IDLE,            // 不发运动指令（OTA 期间轮询暂停）
  };

  struct Decision {
    Action action = Action::IDLE;
    int16_t linear_reg = 0;   // ×100
    int16_t angular_reg = 0;  // ×100
  };

  explicit ChassisController(Config cfg = Config{});

  // ---- /cmd_vel 输入 ----
  void on_cmd_vel(int64_t now_ms, float linear_x, float angular_z, bool enable);

  // ---- 每周期调用：返回本周期动作 ----
  Decision tick(int64_t now_ms);

  // ---- 模式切换 ----
  // NORMAL → OTA：先停车再切，成功 true。当前非 NORMAL 拒绝。
  bool enter_ota(int64_t now_ms, std::string &err);
  // OTA → NORMAL。force=true 即使 FAULT 也强切回 NORMAL（清故障）。
  bool exit_ota(bool force, int64_t now_ms, std::string &err);

  // ---- 驻车联锁 ----
  // on=true 驻车（抱闸锁止）：tick 恒 ESTOP、忽略速度指令，直到 on=false 解除。
  // 解除后清看门狗缓存，必须收到新的有效 /cmd_vel 才允许运动（不沿用驻车前指令）。
  // OTA 模式拒绝（避免与 YMODEM 总线冲突）。
  bool set_parked(bool on, int64_t now_ms, std::string &err);
  bool parked() const { return parked_; }

  // ---- 反馈 ----
  void mark_feedback_ok(int64_t now_ms);    // 成功读到 → 刷新在线
  void mark_feedback_fail(int64_t now_ms);  // 读失败 → 累计，超 offline_timeout → FAULT
  void mark_fault(uint32_t code, const std::string &reason);
  void clear_fault();                       // 人工/服务复位

  // ---- 状态查询 ----
  ChassisMode mode() const { return mode_; }
  bool online(int64_t now_ms) const;
  bool estop_latched() const { return estop_latched_; }
  uint32_t fault_code() const { return fault_code_; }
  const std::string &fault_reason() const { return fault_reason_; }
  uint32_t heartbeat() const { return heartbeat_; }  // 成功反馈计数（MCU 在线代理）

  // 限幅工具（暴露给测试 / node 层复用）
  float clamp_linear(float v) const;
  float clamp_angular(float v) const;

 private:
  Config cfg_;
  ChassisMode mode_ = ChassisMode::NORMAL;

  // 指令看门狗
  int64_t last_cmd_ms_ = -1;
  bool last_cmd_enable_ = false;
  float last_linear_ = 0.0f;
  float last_angular_ = 0.0f;
  bool estop_latched_ = false;  // 看门狗触发后置位，新有效指令清除
  bool parked_ = false;         // 驻车锁止：true 时禁止一切运动

  // 反馈在线
  int64_t last_feedback_ms_ = -1;
  int64_t first_fail_ms_ = -1;  // 从未成功过时的首次失败时间戳（启动宽限）
  uint32_t heartbeat_ = 0;

  // 故障
  uint32_t fault_code_ = 0;
  std::string fault_reason_;
};

}  // namespace driver_chassis_rs485

#endif  // DRIVER_CHASSIS_RS485_CORE_CHASSIS_CONTROLLER_HPP_
