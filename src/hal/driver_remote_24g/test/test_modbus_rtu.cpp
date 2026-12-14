// =============================================================================
// test_modbus_rtu.cpp — Modbus RTU 编解码契约单测（driver_remote_24g 自带实现）
// -----------------------------------------------------------------------------
// 钉住：CRC16 已知向量、FC03 读请求帧结构（遥控器读 0x0000 起 4 寄存器）、
//       响应解析（成功/从站不符/CRC 错/异常/过短/长度错）、int16 符号转换。
//       纯 C++，不拉起 ROS 节点（D6 合规）。
// =============================================================================
#include <gtest/gtest.h>

#include <cstdint>
#include <vector>

#include "driver_remote_24g/core/modbus_rtu.hpp"
#include "driver_remote_24g/core/remote_registers.hpp"

namespace driver_remote_24g {

namespace {
std::vector<uint8_t> with_crc(std::vector<uint8_t> body) {
  uint16_t c = crc16_modbus(body.data(), body.size());
  body.push_back(static_cast<uint8_t>(c & 0xFF));
  body.push_back(static_cast<uint8_t>((c >> 8) & 0xFF));
  return body;
}
bool crc_ok(const std::vector<uint8_t> &f) {
  if (f.size() < 2) return false;
  uint16_t calc = crc16_modbus(f.data(), f.size() - 2);
  uint16_t recv = static_cast<uint16_t>(f[f.size() - 2]) |
                  (static_cast<uint16_t>(f[f.size() - 1]) << 8);
  return calc == recv;
}
}  // namespace

// ---- CRC16 ----
TEST(ModbusRtu, Crc16KnownVector) {
  // 已知向量（与 driver_chassis_rs485 同一套实现，RK3588 实测通过）：
  // {01 03 00 00 00 01} → CRC 数值 0x0A84
  const uint8_t d[] = {0x01, 0x03, 0x00, 0x00, 0x00, 0x01};
  EXPECT_EQ(crc16_modbus(d, 6), 0x0A84);
}

TEST(ModbusRtu, Crc16StandardCheckString) {
  const char *s = "123456789";
  EXPECT_EQ(crc16_modbus(reinterpret_cast<const uint8_t *>(s), 9), 0x4B37);
}

TEST(ModbusRtu, Crc16EmptyIsInit) {
  EXPECT_EQ(crc16_modbus(nullptr, 0), 0xFFFF);
}

// ---- 请求帧构建：遥控器 FC03 读 0x0000 起 4 寄存器 ----
TEST(ModbusRtu, BuildReadHoldingRemoteStructure) {
  auto f = build_read_holding(DEFAULT_SLAVE, reg::WORD1, READ_REG_COUNT);
  ASSERT_EQ(f.size(), 8u);
  EXPECT_EQ(f[0], DEFAULT_SLAVE);  // 0x05
  EXPECT_EQ(f[1], FC_READ_HOLDING);
  EXPECT_EQ(f[2], 0x00); EXPECT_EQ(f[3], 0x00);  // reg 0x0000
  EXPECT_EQ(f[4], 0x00); EXPECT_EQ(f[5], 0x04);  // count 4
  EXPECT_EQ(crc16_modbus(f.data(), 6),
            static_cast<uint16_t>(f[6]) | (static_cast<uint16_t>(f[7]) << 8));
}

TEST(ModbusRtu, BuildWriteSingleStructure) {
  auto f = build_write_single(0x01, 0x0002, 2);
  ASSERT_EQ(f.size(), 8u);
  EXPECT_EQ(f[0], 0x01);
  EXPECT_EQ(f[1], FC_WRITE_SINGLE);
  EXPECT_EQ((f[2] << 8) | f[3], 0x0002);
  EXPECT_EQ((f[4] << 8) | f[5], 0x0002);
  EXPECT_TRUE(crc_ok(f));
}

TEST(ModbusRtu, BuildWriteMultipleNegativeValues) {
  std::vector<uint16_t> vals = {i16_to_u16(70), i16_to_u16(-50)};
  auto f = build_write_multiple(0x01, 0x0000, vals);
  ASSERT_EQ(f.size(), 13u);
  EXPECT_EQ(f[1], FC_WRITE_MULTIPLE);
  EXPECT_EQ((f[7] << 8) | f[8], 70);
  EXPECT_EQ((f[9] << 8) | f[10], 0xFFCE);  // -50 → 补码
  EXPECT_TRUE(crc_ok(f));
}

// ---- 读响应解析（FC03）----
TEST(ModbusRtu, ParseReadResponseValid4Regs) {
  // 遥控器响应：4 寄存器 W1~W4
  auto f = with_crc({0x05, 0x03, 0x08, 0x02, 0x85, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00});
  auto r = parse_read_response(f.data(), f.size(), DEFAULT_SLAVE, FC_READ_HOLDING);
  ASSERT_EQ(r.error, ModbusError::OK);
  ASSERT_EQ(r.registers.size(), 4u);
  EXPECT_EQ(r.registers[0], 0x0285);  // 前进键 + comm_ok + 心跳 5
  EXPECT_EQ(r.registers[1], 0x0000);
}

TEST(ModbusRtu, ParseReadResponseSlaveMismatch) {
  auto f = with_crc({0x01, 0x03, 0x02, 0x00, 0x00});
  auto r = parse_read_response(f.data(), f.size(), DEFAULT_SLAVE, FC_READ_HOLDING);
  EXPECT_EQ(r.error, ModbusError::SLAVE_MISMATCH);
}

TEST(ModbusRtu, ParseReadResponseBadCrc) {
  auto f = with_crc({0x05, 0x03, 0x02, 0x00, 0x00});
  f.back() ^= 0xFF;
  auto r = parse_read_response(f.data(), f.size(), DEFAULT_SLAVE, FC_READ_HOLDING);
  EXPECT_EQ(r.error, ModbusError::BAD_CRC);
}

TEST(ModbusRtu, ParseReadResponseException) {
  auto f = with_crc({0x05, 0x83, 0x02});
  auto r = parse_read_response(f.data(), f.size(), DEFAULT_SLAVE, FC_READ_HOLDING);
  EXPECT_EQ(r.error, ModbusError::EXCEPTION);
  EXPECT_EQ(r.exception_code, 0x02);
}

TEST(ModbusRtu, ParseReadResponseTooShort) {
  uint8_t d[] = {0x05, 0x03};
  auto r = parse_read_response(d, 2, DEFAULT_SLAVE, FC_READ_HOLDING);
  EXPECT_EQ(r.error, ModbusError::TOO_SHORT);
}

TEST(ModbusRtu, ParseReadResponseBadLength) {
  auto f = with_crc({0x05, 0x03, 0x04, 0x00, 0x64});  // 声明 4 字节但只给 2
  auto r = parse_read_response(f.data(), f.size(), DEFAULT_SLAVE, FC_READ_HOLDING);
  EXPECT_EQ(r.error, ModbusError::BAD_LENGTH);
}

// ---- 写响应解析 ----
TEST(ModbusRtu, ParseWriteSingleResponseEcho) {
  auto f = with_crc({0x01, 0x06, 0x00, 0x02, 0x00, 0x02});
  auto r = parse_write_single_response(f.data(), f.size(), 0x01);
  ASSERT_EQ(r.error, ModbusError::OK);
  ASSERT_EQ(r.registers.size(), 2u);
  EXPECT_EQ(r.registers[0], 0x0002);
  EXPECT_EQ(r.registers[1], 0x0002);
}

TEST(ModbusRtu, ParseWriteMultipleResponseOk) {
  auto f = with_crc({0x01, 0x10, 0x00, 0x00, 0x00, 0x02});
  auto r = parse_write_multiple_response(f.data(), f.size(), 0x01);
  EXPECT_EQ(r.error, ModbusError::OK);
}

// ---- 符号转换 ----
TEST(ModbusRtu, Int16SignConversion) {
  EXPECT_EQ(u16_to_i16(0xFFFF), -1);
  EXPECT_EQ(u16_to_i16(0xFFCE), -50);
  EXPECT_EQ(i16_to_u16(-50), 0xFFCE);
  EXPECT_EQ(i16_to_u16(-1), 0xFFFF);
}

}  // namespace driver_remote_24g
