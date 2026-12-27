#ifndef DRIVER_CHASSIS_RS485_CORE_CHASSIS_REGISTERS_HPP_
#define DRIVER_CHASSIS_RS485_CORE_CHASSIS_REGISTERS_HPP_

#include <cstdint>

namespace driver_chassis_rs485 {

// ============================================================================
// 底盘 STM32 Modbus 寄存器映射（来源：modbus_ctrl.py，RK3588 实测已验证）
// 协议：Modbus RTU，从站 0x01，波特率 115200，8N1
// 所有速度寄存器均为 int16，分辨率 ×100（寄存器值 = 实际物理量 × 100）
// ============================================================================

namespace reg {

constexpr uint16_t TARGET_LINEAR  = 0x0000;  // R/W  目标线速度   ×100 m/s   int16
constexpr uint16_t TARGET_ANGULAR = 0x0001;  // R/W  目标角速度   ×100 rad/s int16
constexpr uint16_t CONTROL_CMD     = 0x0002;  // W    控制命令     1=应用 2=急停
constexpr uint16_t ACTUAL_LINEAR   = 0x0003;  // R    实际线速度   ×100 m/s   int16
constexpr uint16_t ACTUAL_ANGULAR  = 0x0004;  // R    实际角速度   ×100 rad/s int16
constexpr uint16_t LEFT_STATUS     = 0x0005;  // R    左电机状态字 CiA402
constexpr uint16_t RIGHT_STATUS    = 0x0006;  // R    右电机状态字 CiA402
constexpr uint16_t BRAKE_TEST      = 0x0007;  // R/W  抱闸测试     0=锁 1=释放 2=自动（仅大研固件）
constexpr uint16_t FW_VERSION_MAJMIN = 0x0008;  // R  固件版本 (主<<8)|次，如 0x0100 = v1.0.x
constexpr uint16_t FW_VERSION_PATCH  = 0x0009;  // R  固件修订号，如 0x0000

}  // namespace reg

// control_command (0x0002) 取值
constexpr uint16_t CMD_APPLY = 1;  // 应用当前目标速度
constexpr uint16_t CMD_ESTOP = 2;  // 急停

// brake_test (0x0007) 取值
constexpr uint16_t BRAKE_LOCK = 0;     // 抱闸锁止（驻车）
constexpr uint16_t BRAKE_RELEASE = 1;  // 抱闸释放（解除驻车）
constexpr uint16_t BRAKE_AUTO = 2;     // 自动（仅大研固件）

// 速度寄存器分辨率：物理值 = 寄存器值 / VEL_SCALE
constexpr float VEL_SCALE = 100.0f;

// Modbus RTU 默认从站地址与串口参数
constexpr uint8_t  DEFAULT_SLAVE    = 0x01;
constexpr uint32_t DEFAULT_BAUDRATE = 115200;

// 速度限幅（来自协议 2.2.4：linear_x ∈ [-1.39, 1.39] m/s）
constexpr float MAX_LINEAR_X  = 1.39f;
constexpr float MIN_LINEAR_X  = -1.39f;
constexpr float MAX_ANGULAR_Z = 1.5708f;  // ~90°/s，合理上限

// 速度物理量 <-> 寄存器值（×100 分辨率，四舍五入）
inline int16_t vel_to_reg(float v) {
  return static_cast<int16_t>(v * VEL_SCALE + (v >= 0 ? 0.5f : -0.5f));
}
inline float reg_to_vel(int16_t r) {
  return static_cast<float>(r) / VEL_SCALE;
}

}  // namespace driver_chassis_rs485

#endif  // DRIVER_CHASSIS_RS485_CORE_CHASSIS_REGISTERS_HPP_
