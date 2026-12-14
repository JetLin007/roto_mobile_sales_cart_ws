#ifndef DRIVER_CHASSIS_RS485_CORE_MODBUS_RTU_HPP_
#define DRIVER_CHASSIS_RS485_CORE_MODBUS_RTU_HPP_

#include <cstdint>
#include <cstddef>
#include <vector>

namespace driver_chassis_rs485 {

// ============================================================================
// 纯 C++ Modbus RTU 主站编解码（D6 合规：不 include rclcpp，可独立单测）
// 覆盖底盘所需功能码：03 读保持 / 04 读输入 / 06 写单寄存器 / 10 写多寄存器
// ============================================================================

// 功能码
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
  TOO_SHORT,       // 帧长度不足（< 最小合法长度）
  SLAVE_MISMATCH,  // 从站地址与期望不符
  FC_MISMATCH,     // 功能码与期望不符（去掉异常位后）
  BAD_CRC,         // CRC 校验失败
  BAD_LENGTH,      // 声明的字节数与帧长不符
  EXCEPTION,       // 从站返回异常响应（exception_code 有效）
};

struct ModbusResponse {
  ModbusError error = ModbusError::OK;
  uint8_t  slave = 0;
  uint8_t  fc = 0;
  uint8_t  exception_code = 0;
  // 解析出的寄存器值（读响应 / 写单响应回显有效；写多响应为空）
  std::vector<uint16_t> registers;
};

// 解析读响应（FC03 / FC04）
ModbusResponse parse_read_response(const uint8_t *data, std::size_t len,
                                   uint8_t expected_slave, uint8_t expected_fc);

// 解析写单寄存器响应（FC06，成功回显 [reg, value]）
ModbusResponse parse_write_single_response(const uint8_t *data, std::size_t len,
                                           uint8_t expected_slave);

// 解析写多寄存器响应（FC10，成功仅校验帧，无数据）
ModbusResponse parse_write_multiple_response(const uint8_t *data, std::size_t len,
                                             uint8_t expected_slave);

// ---- 工具 ----
// Modbus 寄存器以 uint16 传输，速度等物理量是 int16，需符号转换
inline int16_t  u16_to_i16(uint16_t v) { return static_cast<int16_t>(v); }
inline uint16_t i16_to_u16(int16_t v)  { return static_cast<uint16_t>(v); }

}  // namespace driver_chassis_rs485

#endif  // DRIVER_CHASSIS_RS485_CORE_MODBUS_RTU_HPP_
