// =============================================================================
// test_modbus_crc.cpp — Modbus-RTU 帧拼装 / CRC16 / 应答解析契约单测
// 纯逻辑，不依赖 ROS / 串口 / 硬件，CI 在容器内 g++ 即可跑。
// 金标准帧来自 2026-12-30 实机探测（E08 转接模组，9600 8N1 slave=1）。
// =============================================================================
#include <gtest/gtest.h>

#include <cstdint>
#include <vector>

#include "driver_ultrasonic/ultrasonic_modbus.hpp"

using driver_ultrasonic::ModbusError;
using driver_ultrasonic::ModbusResponse;
using driver_ultrasonic::build_read_holding;
using driver_ultrasonic::crc16_modbus;
using driver_ultrasonic::parse_read_response;

namespace {
std::string hex_str(const std::vector<uint8_t>& b) {
  std::string s;
  char buf[4];
  for (uint8_t c : b) {
    std::snprintf(buf, sizeof(buf), "%02x ", c);
    s += buf;
  }
  return s;
}
std::vector<uint8_t> to_bytes(std::initializer_list<uint8_t> il) {
  return std::vector<uint8_t>(il);
}
}  // namespace

// ---- CRC16 金标准（实机探测帧）----
// 请求帧 01 03 01 06 00 02 的 CRC = 0xF625（低字节在前 → 25 f6）
TEST(ModbusCrc, RequestFrameCrc) {
  const auto req = to_bytes({0x01, 0x03, 0x01, 0x06, 0x00, 0x02});
  EXPECT_EQ(crc16_modbus(req.data(), req.size()), 0xF625);
}

// 软件版本请求 01 03 00 00 00 01 的 CRC = 0x0A84（低字节在前 → 84 0a）
TEST(ModbusCrc, VersionQueryCrc) {
  const auto req = to_bytes({0x01, 0x03, 0x00, 0x00, 0x00, 0x01});
  EXPECT_EQ(crc16_modbus(req.data(), req.size()), 0x0A84);
}

// 响应帧 01 03 04 00 f6 00 e6 的 CRC = 0x8B9B（低字节在前 → 9b 8b）
TEST(ModbusCrc, ResponseFrameCrc) {
  const auto resp = to_bytes({0x01, 0x03, 0x04, 0x00, 0xF6, 0x00, 0xE6});
  EXPECT_EQ(crc16_modbus(resp.data(), resp.size()), 0x8B9B);
}

// ---- 帧拼装：读 E08 接口1+2 数据 ----
// 实机：slave=0x01 fc=0x03 reg=0x0106 count=2 → 01 03 01 06 00 02 25 f6
TEST(ModbusFrame, BuildReadE08Interfaces) {
  const auto f = build_read_holding(0x01, 0x0106, 0x0002);
  const auto expected = to_bytes({0x01, 0x03, 0x01, 0x06, 0x00, 0x02, 0x25, 0xF6});
  ASSERT_EQ(f.size(), expected.size()) << "got: " << hex_str(f);
  EXPECT_EQ(f, expected) << "got: " << hex_str(f);
}

// ---- 应答解析：E08 正常响应（左=246mm 右=230mm）----
// 实机：01 03 04 00 f6 00 e6 9b 8b
TEST(ModbusParse, E08NormalResponse) {
  const auto resp_bytes = to_bytes({0x01, 0x03, 0x04, 0x00, 0xF6, 0x00, 0xE6, 0x9B, 0x8B});
  const ModbusResponse r = parse_read_response(resp_bytes.data(), resp_bytes.size(),
                                                0x01, 0x03);
  EXPECT_EQ(r.error, ModbusError::OK);
  ASSERT_EQ(r.registers.size(), 2u);
  EXPECT_EQ(r.registers[0], 0x00F6);  // 左 A24A = 246mm
  EXPECT_EQ(r.registers[1], 0x00E6);  // 右 A24A = 230mm
}

// ---- 应答解析：软件版本响应（0x0016 = 22）----
// 实机：01 03 02 00 16 39 8a
TEST(ModbusParse, VersionResponse) {
  const auto resp_bytes = to_bytes({0x01, 0x03, 0x02, 0x00, 0x16, 0x39, 0x8A});
  const ModbusResponse r = parse_read_response(resp_bytes.data(), resp_bytes.size(),
                                                0x01, 0x03);
  EXPECT_EQ(r.error, ModbusError::OK);
  ASSERT_EQ(r.registers.size(), 1u);
  EXPECT_EQ(r.registers[0], 0x0016);
}

// ---- 应答解析：异常响应（FC bit7=1）----
// 实机：02 82 02 31 61（slave=2, fc=0x82→低7位=0x02, exception=0x02 illegal data address）
// 注：E08 固件异常响应 fc=0x82 而非规范的 0x83，expected_fc 取低7位 0x02 以通过 fc 校验
TEST(ModbusParse, ExceptionResponse) {
  const auto resp_bytes = to_bytes({0x02, 0x82, 0x02, 0x31, 0x61});
  const ModbusResponse r = parse_read_response(resp_bytes.data(), resp_bytes.size(),
                                                0x02, 0x02);
  EXPECT_EQ(r.error, ModbusError::EXCEPTION);
  EXPECT_EQ(r.exception_code, 0x02);
}

// ---- 应答解析：短帧 ----
TEST(ModbusParse, TooShort) {
  const auto resp_bytes = to_bytes({0x01, 0x03});
  const ModbusResponse r = parse_read_response(resp_bytes.data(), resp_bytes.size(),
                                                0x01, 0x03);
  EXPECT_EQ(r.error, ModbusError::TOO_SHORT);
}

// ---- 应答解析：从机地址不匹配 ----
TEST(ModbusParse, SlaveMismatch) {
  const auto resp_bytes = to_bytes({0x02, 0x03, 0x02, 0x00, 0x16, 0x39, 0x8A});
  const ModbusResponse r = parse_read_response(resp_bytes.data(), resp_bytes.size(),
                                                0x01, 0x03);
  EXPECT_EQ(r.error, ModbusError::SLAVE_MISMATCH);
}

// ---- 应答解析：坏 CRC ----
TEST(ModbusParse, BadCrc) {
  // 把正确 CRC 改成 0x0000
  const auto resp_bytes = to_bytes({0x01, 0x03, 0x04, 0x00, 0xF6, 0x00, 0xE6, 0x00, 0x00});
  const ModbusResponse r = parse_read_response(resp_bytes.data(), resp_bytes.size(),
                                                0x01, 0x03);
  EXPECT_EQ(r.error, ModbusError::BAD_CRC);
}
