#ifndef DRIVER_GPIO_CORE_GPIO_REGISTERS_HPP_
#define DRIVER_GPIO_CORE_GPIO_REGISTERS_HPP_

#include <cstdint>

namespace driver_gpio {
namespace reg {

// ============================================================================
// 汇控电子 HK-8DO-8DI（数字量输入输出系列，RS485 版）Modbus RTU 寄存器映射
// 来源：数字量输入输出系列使用手册（RS485版）V1.0
// 真机实测（2026-12-28，/dev/cart_485_port7）：从站 1，38400 8N1。
// ============================================================================

// 保持寄存器：通道 N 控制（普通模式：0=关闭，1=开启）；N 从 1 开始，协议地址 N-1
constexpr uint16_t CHANNEL_CTRL_BASE = 0x0000;

// 保持寄存器：模块参数
constexpr uint16_t COMM_TIMEOUT    = 0x0030;  // 通讯断线检测（8 路及以下不支持）
constexpr uint16_t ACTIVE_UPLOAD   = 0x0031;  // 输入主动上传
constexpr uint16_t SLAVE_ADDR      = 0x0032;  // 从站地址（掉电保存）
constexpr uint16_t BAUD_CODE       = 0x0033;  // 波特率编码 4=38400
constexpr uint16_t BATCH_CTRL      = 0x0034;  // 批量控制（8 路及以下不支持）

// 输入寄存器：DI 状态位图（0x0032=通道1~16，0x0033=17~32，0x0034=33~48）
constexpr uint16_t INPUT_BITMASK_BASE = 0x0032;

constexpr uint16_t MAX_CHANNELS = 48;

// 模块默认通讯参数（手册 2 节 / 真机实测）
constexpr uint8_t  DEFAULT_SLAVE    = 1;
constexpr uint32_t DEFAULT_BAUDRATE = 38400;

}  // namespace reg
}  // namespace driver_gpio

#endif  // DRIVER_GPIO_CORE_GPIO_REGISTERS_HPP_
