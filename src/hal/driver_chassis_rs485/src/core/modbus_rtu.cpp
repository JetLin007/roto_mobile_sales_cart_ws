// ============================================================================
// Modbus RTU 主站编解码实现（纯 C++，无 rclcpp，D6 合规）
// ============================================================================

#include "driver_chassis_rs485/core/modbus_rtu.hpp"

namespace driver_chassis_rs485 {

// ----------------------------------------------------------------------------
// CRC16-Modbus（多项式 0xA001，初始 0xFFFF）
// ----------------------------------------------------------------------------
uint16_t crc16_modbus(const uint8_t *data, std::size_t len) {
  uint16_t crc = 0xFFFF;
  for (std::size_t i = 0; i < len; ++i) {
    crc ^= data[i];
    for (int b = 0; b < 8; ++b) {
      if (crc & 0x0001) {
        crc = (crc >> 1) ^ 0xA001;
      } else {
        crc >>= 1;
      }
    }
  }
  return crc;  // 返回值的低字节在前（Modbus 约定）
}

// ----------------------------------------------------------------------------
// 内部：校验帧尾 CRC。data[0..len-1]，最后 2 字节为 CRC(lo,hi)
// ----------------------------------------------------------------------------
static bool check_crc(const uint8_t *data, std::size_t len) {
  if (len < 2) return false;
  uint16_t calc = crc16_modbus(data, len - 2);
  uint16_t recv = static_cast<uint16_t>(data[len - 2]) |
                  (static_cast<uint16_t>(data[len - 1]) << 8);
  return calc == recv;
}

static void append_be16(std::vector<uint8_t> &v, uint16_t val) {
  v.push_back(static_cast<uint8_t>((val >> 8) & 0xFF));
  v.push_back(static_cast<uint8_t>(val & 0xFF));
}

static void append_crc(std::vector<uint8_t> &v) {
  uint16_t c = crc16_modbus(v.data(), v.size());
  v.push_back(static_cast<uint8_t>(c & 0xFF));
  v.push_back(static_cast<uint8_t>((c >> 8) & 0xFF));
}

// ----------------------------------------------------------------------------
// 请求帧构建
// ----------------------------------------------------------------------------
std::vector<uint8_t> build_read_holding(uint8_t slave, uint16_t reg, uint16_t count) {
  std::vector<uint8_t> f;
  f.push_back(slave);
  f.push_back(FC_READ_HOLDING);
  append_be16(f, reg);
  append_be16(f, count);
  append_crc(f);
  return f;
}

std::vector<uint8_t> build_read_input(uint8_t slave, uint16_t reg, uint16_t count) {
  std::vector<uint8_t> f;
  f.push_back(slave);
  f.push_back(FC_READ_INPUT);
  append_be16(f, reg);
  append_be16(f, count);
  append_crc(f);
  return f;
}

std::vector<uint8_t> build_write_single(uint8_t slave, uint16_t reg, uint16_t value) {
  std::vector<uint8_t> f;
  f.push_back(slave);
  f.push_back(FC_WRITE_SINGLE);
  append_be16(f, reg);
  append_be16(f, value);
  append_crc(f);
  return f;
}

std::vector<uint8_t> build_write_multiple(uint8_t slave, uint16_t reg,
                                          const std::vector<uint16_t> &values) {
  std::vector<uint8_t> f;
  f.push_back(slave);
  f.push_back(FC_WRITE_MULTIPLE);
  append_be16(f, reg);
  append_be16(f, static_cast<uint16_t>(values.size()));
  f.push_back(static_cast<uint8_t>(values.size() * 2));  // 字节数
  for (uint16_t v : values) {
    append_be16(f, v);
  }
  append_crc(f);
  return f;
}

// ----------------------------------------------------------------------------
// 内部：公共前导校验（长度/从站/功能码/异常位）
//   - min_len：不含异常时的最小合法长度
//   - expected_fc：期望功能码（正常值，不含异常位）
// 返回 true 表示可继续解析；resp.error 已设置为失败原因时返回 false
// ----------------------------------------------------------------------------
static bool preamble(const uint8_t *data, std::size_t len,
                     uint8_t expected_slave, uint8_t expected_fc,
                     std::size_t min_len, ModbusResponse &resp) {
  if (len < min_len) { resp.error = ModbusError::TOO_SHORT; return false; }
  resp.slave = data[0];
  resp.fc = data[1];
  if (resp.slave != expected_slave) { resp.error = ModbusError::SLAVE_MISMATCH; return false; }
  if ((resp.fc & 0x7F) != expected_fc) { resp.error = ModbusError::FC_MISMATCH; return false; }
  // 异常响应：功能码最高位置 1，随后一字节为异常码
  if (resp.fc & 0x80) {
    if (len >= 3) resp.exception_code = data[2];
    resp.error = ModbusError::EXCEPTION;
    return false;
  }
  return true;
}

// ----------------------------------------------------------------------------
// 读响应解析（FC03 / FC04）
//   帧结构：[slave][fc][byte_count][data...][crc_lo][crc_hi]
// ----------------------------------------------------------------------------
ModbusResponse parse_read_response(const uint8_t *data, std::size_t len,
                                   uint8_t expected_slave, uint8_t expected_fc) {
  ModbusResponse resp;
  // 最小：slave + fc + byte_count + crc(2) = 5
  if (!preamble(data, len, expected_slave, expected_fc, 5, resp)) return resp;

  uint8_t byte_count = data[2];
  if (byte_count == 0 || (byte_count % 2) != 0) {
    resp.error = ModbusError::BAD_LENGTH;
    return resp;
  }
  std::size_t total = 3 + byte_count + 2;
  if (len < total) { resp.error = ModbusError::BAD_LENGTH; return resp; }
  if (!check_crc(data, total)) { resp.error = ModbusError::BAD_CRC; return resp; }

  resp.registers.reserve(byte_count / 2);
  for (std::size_t i = 0; i < byte_count; i += 2) {
    uint16_t r = (static_cast<uint16_t>(data[3 + i]) << 8) |
                  static_cast<uint16_t>(data[3 + i + 1]);
    resp.registers.push_back(r);
  }
  return resp;
}

// ----------------------------------------------------------------------------
// 写单寄存器响应解析（FC06）
//   帧结构：[slave][fc=06][reg(2)][value(2)][crc(2)] = 8 字节
// ----------------------------------------------------------------------------
ModbusResponse parse_write_single_response(const uint8_t *data, std::size_t len,
                                           uint8_t expected_slave) {
  ModbusResponse resp;
  if (!preamble(data, len, expected_slave, FC_WRITE_SINGLE, 5, resp)) return resp;
  if (len < 8) { resp.error = ModbusError::TOO_SHORT; return resp; }
  if (!check_crc(data, 8)) { resp.error = ModbusError::BAD_CRC; return resp; }
  uint16_t reg   = (static_cast<uint16_t>(data[2]) << 8) | data[3];
  uint16_t value = (static_cast<uint16_t>(data[4]) << 8) | data[5];
  resp.registers.push_back(reg);
  resp.registers.push_back(value);
  return resp;
}

// ----------------------------------------------------------------------------
// 写多寄存器响应解析（FC10）
//   帧结构：[slave][fc=10][reg(2)][count(2)][crc(2)] = 8 字节（无数据回显）
// ----------------------------------------------------------------------------
ModbusResponse parse_write_multiple_response(const uint8_t *data, std::size_t len,
                                             uint8_t expected_slave) {
  ModbusResponse resp;
  if (!preamble(data, len, expected_slave, FC_WRITE_MULTIPLE, 5, resp)) return resp;
  if (len < 8) { resp.error = ModbusError::TOO_SHORT; return resp; }
  if (!check_crc(data, 8)) { resp.error = ModbusError::BAD_CRC; return resp; }
  return resp;
}

}  // namespace driver_chassis_rs485
