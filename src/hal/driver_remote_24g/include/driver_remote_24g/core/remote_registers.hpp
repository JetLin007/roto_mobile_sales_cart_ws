#ifndef DRIVER_REMOTE_24G_CORE_REMOTE_REGISTERS_HPP_
#define DRIVER_REMOTE_24G_CORE_REMOTE_REGISTERS_HPP_

#include <cstdint>

namespace driver_remote_24g {

// ============================================================================
// Q1200 无线遥控器 Modbus 寄存器映射
// 来源：Q1200 通讯协议文档（PLC 地址 40001 起 → Modbus 帧地址 0-based），
// 寄存器与位定义经 RK3588 实测验证。
// 物理层：RS485（STM32 透传），从站 0x05，波特率 9600，8N1，Modbus RTU。
//
//   PLC 地址 | Modbus 地址 | 内容
//   ---------+-------------+--------------------------------
//   40001    | 0x0000      | W1：按键 + 心跳 + 通讯状态
//   40002    | 0x0001      | W2：B/C/D 门 + 备用1/备用2
//   40003    | 0x0002      | W3：START（复用为解除驻车）
//
// 备注：发射器信号丢失时所有功能 2.5s 后置零，comm_ok 位清零。
// ============================================================================

namespace reg {
constexpr uint16_t WORD1 = 0x0000;  // 按键/心跳/通讯
constexpr uint16_t WORD2 = 0x0001;  // 门
constexpr uint16_t WORD3 = 0x0002;  // START
}  // namespace reg

// 一次读取的寄存器数量（厂家工具默认 Quantity=4，多读 1 个保留寄存器）
constexpr uint16_t READ_REG_COUNT = 4;

// ---- W1 位掩码（word bit 8~15 = 高字节，0~7 = 低字节）----
constexpr uint16_t BIT_ESTOP     = 1u << 8;   // 急停（拍下为 1）
constexpr uint16_t BIT_UP        = 1u << 9;   // 前进
constexpr uint16_t BIT_DOWN      = 1u << 10;  // 后退
constexpr uint16_t BIT_LEFT      = 1u << 11;  // 左转
constexpr uint16_t BIT_RIGHT     = 1u << 12;  // 右转
constexpr uint16_t BIT_SPEED_UP  = 1u << 13;  // 加速（换档 +）
constexpr uint16_t BIT_SPEED_DN  = 1u << 14;  // 减速（换档 -）
constexpr uint16_t BIT_DOOR_A    = 1u << 15;  // A 门
constexpr uint16_t MASK_HEARTBEAT = 0x007F;   // 低 7 位：心跳计数器（每 100ms 自加 1）
constexpr uint16_t BIT_COMM_OK    = 1u << 7;  // 通讯状态：发射器正常=1，信号丢失=0

// ---- W2 位掩码 ----
constexpr uint16_t BIT_DOOR_B = 1u << 0;
constexpr uint16_t BIT_DOOR_C = 1u << 1;
constexpr uint16_t BIT_DOOR_D = 1u << 2;
constexpr uint16_t BIT_SPARE_1 = 1u << 3;  // 备用1（复用为驻车按钮）
constexpr uint16_t BIT_SPARE_2 = 1u << 4;  // 备用2（未使用）

// ---- W3 位掩码 ----
constexpr uint16_t BIT_START = 1u << 1;    // START（复用为解除驻车）

// Modbus RTU 默认从站地址与串口参数
constexpr uint8_t  DEFAULT_SLAVE    = 0x05;
constexpr uint32_t DEFAULT_BAUDRATE = 9600;

// 速度限幅（协议 v1.3 §2.2.4：linear_x ∈ [-1.39, 1.39] m/s）
constexpr float MAX_LINEAR_X  = 1.39f;
constexpr float MIN_LINEAR_X  = -1.39f;
constexpr float MAX_ANGULAR_Z = 1.5708f;  // ~90°/s

}  // namespace driver_remote_24g

#endif  // DRIVER_REMOTE_24G_CORE_REMOTE_REGISTERS_HPP_
