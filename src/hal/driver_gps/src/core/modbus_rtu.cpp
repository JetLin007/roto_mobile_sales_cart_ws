#include "driver_gps/core/modbus_rtu.hpp"

#include <cstdio>

namespace driver_gps {
namespace core {

namespace {

bool check_crc(const uint8_t * data, std::size_t len) {
  if (len < 4) return false;
  const uint16_t calc = crc16_modbus(data, len - 2);
  const uint16_t recv = static_cast<uint16_t>(data[len - 2]) |
                        (static_cast<uint16_t>(data[len - 1]) << 8);
  return calc == recv;
}

}  // namespace

uint16_t crc16_modbus(const uint8_t * data, std::size_t len) {
  uint16_t crc = 0xFFFF;
  for (std::size_t i = 0; i < len; ++i) {
    crc ^= data[i];
    for (int b = 0; b < 8; ++b) {
      if (crc & 0x0001) {
        crc = static_cast<uint16_t>((crc >> 1) ^ 0xA001);
      } else {
        crc = static_cast<uint16_t>(crc >> 1);
      }
    }
  }
  return crc;
}

std::vector<uint8_t> build_read_holding_request(uint8_t slave, uint16_t addr,
                                                uint16_t count) {
  std::vector<uint8_t> f;
  f.reserve(8);
  f.push_back(slave);
  f.push_back(FC_READ_HOLDING);
  f.push_back(static_cast<uint8_t>((addr >> 8) & 0xFF));
  f.push_back(static_cast<uint8_t>(addr & 0xFF));
  f.push_back(static_cast<uint8_t>((count >> 8) & 0xFF));
  f.push_back(static_cast<uint8_t>(count & 0xFF));
  const uint16_t crc = crc16_modbus(f.data(), f.size());
  f.push_back(static_cast<uint8_t>(crc & 0xFF));
  f.push_back(static_cast<uint8_t>((crc >> 8) & 0xFF));
  return f;
}

bool parse_read_holding_response(const uint8_t * frame, std::size_t len,
                                 uint8_t slave, uint16_t expected_count,
                                 std::vector<uint16_t> & regs,
                                 std::string * err) {
  if (len < 5) {
    if (err) *err = "response too short";
    return false;
  }
  if (frame[0] != slave) {
    if (err) *err = "slave mismatch: expected " + std::to_string(slave) +
                    " got " + std::to_string(frame[0]);
    return false;
  }
  if ((frame[1] & 0x7F) != FC_READ_HOLDING) {
    if (err) *err = "unexpected function code";
    return false;
  }
  if (frame[1] & 0x80) {
    if (len < 5) {
      if (err) *err = "incomplete exception response";
      return false;
    }
    if (!check_crc(frame, 5)) {
      if (err) *err = "exception response CRC mismatch";
      return false;
    }
    if (err) *err = describe_exception(frame[2]);
    return false;
  }

  const uint8_t byte_count = frame[2];
  const std::size_t total = 3 + static_cast<std::size_t>(byte_count) + 2;
  if (len < total) {
    if (err) *err = "incomplete response frame";
    return false;
  }
  if (byte_count != expected_count * 2 || (byte_count % 2) != 0) {
    if (err) {
      *err = "byte_count mismatch: expected " +
             std::to_string(expected_count * 2) + " got " +
             std::to_string(byte_count);
    }
    return false;
  }
  if (!check_crc(frame, total)) {
    if (err) *err = "response CRC mismatch";
    return false;
  }

  regs.clear();
  regs.reserve(byte_count / 2);
  for (std::size_t i = 0; i < byte_count; i += 2) {
    const uint16_t r = (static_cast<uint16_t>(frame[3 + i]) << 8) |
                       static_cast<uint16_t>(frame[3 + i + 1]);
    regs.push_back(r);
  }
  return true;
}

std::string describe_exception(uint8_t exception_code) {
  const char * desc = "unknown exception";
  switch (exception_code) {
    case 0x01: desc = "illegal function"; break;
    case 0x02: desc = "illegal data address"; break;
    case 0x03: desc = "illegal data value"; break;
    case 0x04: desc = "slave device failure"; break;
    case 0x05: desc = "acknowledge"; break;
    case 0x06: desc = "slave device busy"; break;
    case 0x08: desc = "memory parity error"; break;
    case 0x0A: desc = "gateway path unavailable"; break;
    case 0x0B: desc = "gateway target device failed to respond"; break;
    default: break;
  }
  char buf[64];
  std::snprintf(buf, sizeof(buf), "modbus exception 0x%02X (%s)",
                static_cast<unsigned>(exception_code), desc);
  return buf;
}

}  // namespace core
}  // namespace driver_gps
