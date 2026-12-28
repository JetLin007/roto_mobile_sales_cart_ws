// ============================================================================
// Modbus RTU 主站编解码实现（纯 C++，无 rclcpp，D6 合规）
// 与 driver_remote_24g / driver_gps 的实现保持同一套编解码契约。
// ============================================================================

#include "driver_gpio/core/modbus_rtu.hpp"

namespace driver_gpio {
namespace core {

uint16_t crc16_modbus(const uint8_t * data, std::size_t len) {
  uint16_t crc = 0xFFFF;
  for (std::size_t i = 0; i < len; ++i) {
    crc ^= data[i];
    for (int b = 0; b < 8; ++b) {
      if (crc & 0x0001) {
        crc = static_cast<uint16_t>((crc >> 1) ^ 0xA001);
      } else {
        crc >>= 1;
      }
    }
  }
  return crc;
}

static bool check_crc(const uint8_t * data, std::size_t len) {
  if (len < 2) return false;
  const uint16_t calc = crc16_modbus(data, len - 2);
  const uint16_t recv = static_cast<uint16_t>(data[len - 2]) |
                        static_cast<uint16_t>(static_cast<uint16_t>(data[len - 1]) << 8);
  return calc == recv;
}

static void append_be16(std::vector<uint8_t> & v, uint16_t val) {
  v.push_back(static_cast<uint8_t>((val >> 8) & 0xFF));
  v.push_back(static_cast<uint8_t>(val & 0xFF));
}

static void append_crc(std::vector<uint8_t> & v) {
  const uint16_t c = crc16_modbus(v.data(), v.size());
  v.push_back(static_cast<uint8_t>(c & 0xFF));
  v.push_back(static_cast<uint8_t>((c >> 8) & 0xFF));
}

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

static bool preamble(const uint8_t * data, std::size_t len,
                     uint8_t expected_slave, uint8_t expected_fc,
                     std::size_t min_len, ModbusResponse & resp) {
  if (len < min_len) { resp.error = ModbusError::TOO_SHORT; return false; }
  resp.slave = data[0];
  resp.fc = data[1];
  if (resp.slave != expected_slave) { resp.error = ModbusError::SLAVE_MISMATCH; return false; }
  if ((resp.fc & 0x7F) != expected_fc) { resp.error = ModbusError::FC_MISMATCH; return false; }
  if (resp.fc & 0x80) {
    if (len >= 5) {
      if (!check_crc(data, 5)) { resp.error = ModbusError::BAD_CRC; return false; }
      resp.exception_code = data[2];
    }
    resp.error = ModbusError::EXCEPTION;
    return false;
  }
  return true;
}

ModbusResponse parse_read_response(const uint8_t * data, std::size_t len,
                                   uint8_t expected_slave, uint8_t expected_fc) {
  ModbusResponse resp;
  if (!preamble(data, len, expected_slave, expected_fc, 5, resp)) return resp;

  const uint8_t byte_count = data[2];
  if (byte_count == 0 || (byte_count % 2) != 0) {
    resp.error = ModbusError::BAD_LENGTH;
    return resp;
  }
  const std::size_t total = 3 + static_cast<std::size_t>(byte_count) + 2;
  if (len < total) { resp.error = ModbusError::BAD_LENGTH; return resp; }
  if (!check_crc(data, total)) { resp.error = ModbusError::BAD_CRC; return resp; }

  resp.registers.reserve(byte_count / 2);
  for (std::size_t i = 0; i < byte_count; i += 2) {
    const uint16_t r = static_cast<uint16_t>(static_cast<uint16_t>(data[3 + i]) << 8) |
                       static_cast<uint16_t>(data[3 + i + 1]);
    resp.registers.push_back(r);
  }
  return resp;
}

ModbusResponse parse_write_single_response(const uint8_t * data, std::size_t len,
                                           uint8_t expected_slave) {
  ModbusResponse resp;
  if (!preamble(data, len, expected_slave, FC_WRITE_SINGLE, 5, resp)) return resp;
  if (len < 8) { resp.error = ModbusError::TOO_SHORT; return resp; }
  if (!check_crc(data, 8)) { resp.error = ModbusError::BAD_CRC; return resp; }
  const uint16_t reg = static_cast<uint16_t>(static_cast<uint16_t>(data[2]) << 8) | data[3];
  const uint16_t value = static_cast<uint16_t>(static_cast<uint16_t>(data[4]) << 8) | data[5];
  resp.registers.push_back(reg);
  resp.registers.push_back(value);
  return resp;
}

std::string describe_error(ModbusError err, uint8_t exception_code) {
  switch (err) {
    case ModbusError::OK: return "OK";
    case ModbusError::TOO_SHORT: return "frame too short";
    case ModbusError::SLAVE_MISMATCH: return "slave mismatch";
    case ModbusError::FC_MISMATCH: return "function code mismatch";
    case ModbusError::BAD_CRC: return "bad CRC";
    case ModbusError::BAD_LENGTH: return "bad length";
    case ModbusError::EXCEPTION:
      return "modbus exception 0x" + std::to_string(exception_code);
  }
  return "unknown";
}

}  // namespace core
}  // namespace driver_gpio
