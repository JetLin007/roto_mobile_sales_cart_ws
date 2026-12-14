#ifndef DRIVER_REMOTE_24G_CORE_MODBUS_RTU_HPP_
#define DRIVER_REMOTE_24G_CORE_MODBUS_RTU_HPP_

#include <cstddef>
#include <cstdint>
#include <vector>

namespace driver_remote_24g {

// ============================================================================
// 纯 C++ Modbus RTU 主站编解码（D6 合规：不 include rclcpp，可独立单测）
// 与 driver_chassis_rs485 的 modbus_rtu 保持同一套编解码契约；本包自带一份
// 以避免 driver 包间耦合（接口裁决 D6：driver_* 仅依赖 robot_msgs + 第三方）。
// 覆盖功能码：03 读保持 / 04 读输入 / 06 写单寄存器 / 10 写多寄存器。
// ============================================================================

constexpr uint8_t FC_READ_HOLDING   = 0x03;
constexpr uint8_t FC_READ_INPUT     = 0x04;
constexpr uint8_t FC_WRITE_SINGLE   = 0x06;
constexpr uint8_t FC_WRITE_MULTIPLE = 0x10;

// Modbus CRC16（多项式 0xA001，初始 0xFFFF），返回低字节在前的 16 位值
uint16_t crc16_modbus(const uint8_t *data, std::size_t len);

// ---- 请求帧构建（返回完整帧，已含 CRC）----
std::vector<uint8_t> build_read_holding(uint8_t slave, uint16_t reg, uint16_t count);
std::vector<uint8_t> build_read_input(uint8_t slave, uint16_t reg, uint16_t count);
std::vector<uint8_t> build_write_single(uint8_t slave, uint16_t reg, uint16_t value);
std::vector<uint8_t> build_write_multiple(uint8_t slave, uint16_t reg,
                                          const std::vector<uint16_t> &values);

// ---- 响应解析 ----
enum class ModbusError {
  OK,
  TOO_SHORT,
  SLAVE_MISMATCH,
  FC_MISMATCH,
  BAD_CRC,
  BAD_LENGTH,
  EXCEPTION,
};

struct ModbusResponse {
  ModbusError error = ModbusError::OK;
  uint8_t slave = 0;
  uint8_t fc = 0;
  uint8_t exception_code = 0;
  std::vector<uint16_t> registers;
};

ModbusResponse parse_read_response(const uint8_t *data, std::size_t len,
                                   uint8_t expected_slave, uint8_t expected_fc);
ModbusResponse parse_write_single_response(const uint8_t *data, std::size_t len,
                                           uint8_t expected_slave);
ModbusResponse parse_write_multiple_response(const uint8_t *data, std::size_t len,
                                             uint8_t expected_slave);

// ---- 工具 ----
inline int16_t  u16_to_i16(uint16_t v) { return static_cast<int16_t>(v); }
inline uint16_t i16_to_u16(int16_t v)  { return static_cast<uint16_t>(v); }

}  // namespace driver_remote_24g

#endif  // DRIVER_REMOTE_24G_CORE_MODBUS_RTU_HPP_
