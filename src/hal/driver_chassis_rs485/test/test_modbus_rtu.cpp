// =============================================================================
// test_modbus_rtu.cpp — Modbus RTU 编解码契约单测
// -----------------------------------------------------------------------------
// 钉住：CRC16 已知向量、请求帧结构（FC03/04/06/10）、响应解析（成功/从站
//       不符/CRC 错/异常/过短）、int16 符号转换、速度 ×100 往返。
//       纯 C++，不拉起 ROS 节点（D6 合规）。
// =============================================================================
#include <gtest/gtest.h>

#include <cstdint>
#include <vector>

#include "driver_chassis_rs485/core/chassis_registers.hpp"
#include "driver_chassis_rs485/core/modbus_rtu.hpp"

namespace driver_chassis_rs485 {

namespace {
// 给无 CRC 的帧追加正确 CRC，便于构造合法响应
std::vector<uint8_t> with_crc(std::vector<uint8_t> body) {
  uint16_t c = crc16_modbus(body.data(), body.size());
  body.push_back(static_cast<uint8_t>(c & 0xFF));
  body.push_back(static_cast<uint8_t>((c >> 8) & 0xFF));
  return body;
}
// 校验一帧的 CRC 自洽（重算前 n-2 字节，与末尾 2 字节比对）
bool crc_ok(const std::vector<uint8_t> &f) {
  if (f.size() < 2) return false;
  uint16_t calc = crc16_modbus(f.data(), f.size() - 2);
  uint16_t recv = static_cast<uint16_t>(f[f.size() - 2]) |
                  (static_cast<uint16_t>(f[f.size() - 1]) << 8);
  return calc == recv;
}
}  // namespace

// ---------------------------------------------------------------------------
// CRC16 已知向量（用 Python 实测验证过）
// ---------------------------------------------------------------------------
TEST(ModbusRtu, Crc16KnownVector) {
  // {01 03 00 00 00 01} → CRC 数值 0x0A84
  // 上帧时低字节在前 → 线上字节 [0x84, 0x0A]（即 Python 打印的 "840a"）
  const uint8_t d[] = {0x01, 0x03, 0x00, 0x00, 0x00, 0x01};
  EXPECT_EQ(crc16_modbus(d, 6), 0x0A84);
}

TEST(ModbusRtu, Crc16StandardCheckString) {
  // 业界标准校验串 ASCII "123456789" → Modbus CRC16 = 0x4B37
  const char *s = "123456789";
  EXPECT_EQ(crc16_modbus(reinterpret_cast<const uint8_t *>(s), 9), 0x4B37);
}

TEST(ModbusRtu, Crc16EmptyIsInit) {
  // 空数据 → 初始值 0xFFFF
  EXPECT_EQ(crc16_modbus(nullptr, 0), 0xFFFF);
}

// ---------------------------------------------------------------------------
// 请求帧构建
// ---------------------------------------------------------------------------
TEST(ModbusRtu, BuildReadHoldingStructure) {
  auto f = build_read_holding(0x01, 0x0003, 4);  // 读实际速度 4 寄存器
  ASSERT_EQ(f.size(), 8u);
  EXPECT_EQ(f[0], 0x01);   // slave
  EXPECT_EQ(f[1], 0x03);   // fc
  EXPECT_EQ(f[2], 0x00); EXPECT_EQ(f[3], 0x03);  // reg 0x0003
  EXPECT_EQ(f[4], 0x00); EXPECT_EQ(f[5], 0x04);  // count 4
  // 帧自洽：对前 6 字节重算 CRC 应等于末尾 2 字节
  EXPECT_EQ(crc16_modbus(f.data(), 6),
            static_cast<uint16_t>(f[6]) | (static_cast<uint16_t>(f[7]) << 8));
}

TEST(ModbusRtu, BuildWriteMultipleVelocity) {
  // 底盘写速度：2 寄存器（linear, angular），int16 值
  std::vector<uint16_t> vals = {i16_to_u16(100), i16_to_u16(-50)};  // 1.00, -0.50
  auto f = build_write_multiple(0x01, reg::TARGET_LINEAR, vals);
  // 1 slave + 1 fc + 2 reg + 2 count + 1 bytecount + 4 data + 2 crc = 13
  ASSERT_EQ(f.size(), 13u);
  EXPECT_EQ(f[0], 0x01);
  EXPECT_EQ(f[1], 0x10);
  EXPECT_EQ(f[2], 0x00); EXPECT_EQ(f[3], 0x00);  // reg 0x0000
  EXPECT_EQ(f[4], 0x00); EXPECT_EQ(f[5], 0x02);  // count 2
  EXPECT_EQ(f[6], 0x04);                          // byte_count 4
  EXPECT_EQ(f[7], 0x00); EXPECT_EQ(f[8], 0x64);  // 100
  EXPECT_EQ(f[9], 0xFF); EXPECT_EQ(f[10], 0xCE); // -50 → 0xFFCE
  EXPECT_TRUE(crc_ok(f));
}

TEST(ModbusRtu, BuildWriteSingleEstop) {
  // 急停：写 0x0002 = 2
  auto f = build_write_single(0x01, reg::CONTROL_CMD, CMD_ESTOP);
  ASSERT_EQ(f.size(), 8u);
  EXPECT_EQ(f[0], 0x01);
  EXPECT_EQ(f[1], 0x06);
  EXPECT_EQ(f[2], 0x00); EXPECT_EQ(f[3], 0x02);  // reg 0x0002
  EXPECT_EQ(f[4], 0x00); EXPECT_EQ(f[5], 0x02);  // value 2
  EXPECT_TRUE(crc_ok(f));
}

// ---------------------------------------------------------------------------
// 读响应解析（FC03）
// ---------------------------------------------------------------------------
TEST(ModbusRtu, ParseReadResponseValid) {
  // slave=1 fc=3 byte_count=4, data = [0x0064, 0xFF9C] → 100, -100
  auto f = with_crc({0x01, 0x03, 0x04, 0x00, 0x64, 0xFF, 0x9C});
  auto r = parse_read_response(f.data(), f.size(), 0x01, FC_READ_HOLDING);
  ASSERT_EQ(r.error, ModbusError::OK);
  ASSERT_EQ(r.registers.size(), 2u);
  EXPECT_EQ(r.registers[0], 0x0064);
  EXPECT_EQ(u16_to_i16(r.registers[0]), 100);
  EXPECT_EQ(r.registers[1], 0xFF9C);
  EXPECT_EQ(u16_to_i16(r.registers[1]), -100);
}

TEST(ModbusRtu, ParseReadResponseSlaveMismatch) {
  auto f = with_crc({0x02, 0x03, 0x02, 0x00, 0x00});  // slave 2，期望 1
  auto r = parse_read_response(f.data(), f.size(), 0x01, FC_READ_HOLDING);
  EXPECT_EQ(r.error, ModbusError::SLAVE_MISMATCH);
  EXPECT_TRUE(r.registers.empty());
}

TEST(ModbusRtu, ParseReadResponseBadCrc) {
  auto f = with_crc({0x01, 0x03, 0x02, 0x00, 0x00});
  f.back() ^= 0xFF;  // 破坏 CRC 高字节
  auto r = parse_read_response(f.data(), f.size(), 0x01, FC_READ_HOLDING);
  EXPECT_EQ(r.error, ModbusError::BAD_CRC);
}

TEST(ModbusRtu, ParseReadResponseException) {
  // 异常响应：fc | 0x80，随后一字节异常码（如 0x02 = 非法地址）
  auto f = with_crc({0x01, 0x83, 0x02});
  auto r = parse_read_response(f.data(), f.size(), 0x01, FC_READ_HOLDING);
  EXPECT_EQ(r.error, ModbusError::EXCEPTION);
  EXPECT_EQ(r.exception_code, 0x02);
}

TEST(ModbusRtu, ParseReadResponseTooShort) {
  uint8_t d[] = {0x01, 0x03};  // 只有 2 字节
  auto r = parse_read_response(d, 2, 0x01, FC_READ_HOLDING);
  EXPECT_EQ(r.error, ModbusError::TOO_SHORT);
}

TEST(ModbusRtu, ParseReadResponseBadLength) {
  // 声明 byte_count=4 但数据不够
  auto f = with_crc({0x01, 0x03, 0x04, 0x00, 0x64});  // 缺 2 字节
  auto r = parse_read_response(f.data(), f.size(), 0x01, FC_READ_HOLDING);
  EXPECT_EQ(r.error, ModbusError::BAD_LENGTH);
}

// ---------------------------------------------------------------------------
// 写响应解析（FC06 / FC10）
// ---------------------------------------------------------------------------
TEST(ModbusRtu, ParseWriteSingleResponseEcho) {
  // 回显 [reg=0x0002, value=0x0002]
  auto f = with_crc({0x01, 0x06, 0x00, 0x02, 0x00, 0x02});
  auto r = parse_write_single_response(f.data(), f.size(), 0x01);
  ASSERT_EQ(r.error, ModbusError::OK);
  ASSERT_EQ(r.registers.size(), 2u);
  EXPECT_EQ(r.registers[0], 0x0002);
  EXPECT_EQ(r.registers[1], CMD_ESTOP);
}

TEST(ModbusRtu, ParseWriteMultipleResponseOk) {
  // 回显 [reg=0x0000, count=0x0002]，无数据
  auto f = with_crc({0x01, 0x10, 0x00, 0x00, 0x00, 0x02});
  auto r = parse_write_multiple_response(f.data(), f.size(), 0x01);
  EXPECT_EQ(r.error, ModbusError::OK);
  EXPECT_TRUE(r.registers.empty());
}

TEST(ModbusRtu, ParseWriteMultipleResponseBadCrc) {
  auto f = with_crc({0x01, 0x10, 0x00, 0x00, 0x00, 0x02});
  f[3] ^= 0x01;  // 改数据（CRC 不重算）
  auto r = parse_write_multiple_response(f.data(), f.size(), 0x01);
  EXPECT_EQ(r.error, ModbusError::BAD_CRC);
}

// ---------------------------------------------------------------------------
// 符号转换与速度往返
// ---------------------------------------------------------------------------
TEST(ModbusRtu, Int16SignConversion) {
  EXPECT_EQ(u16_to_i16(0xFFFF), -1);
  EXPECT_EQ(u16_to_i16(0x8000), -32768);
  EXPECT_EQ(u16_to_i16(0x7FFF), 32767);
  EXPECT_EQ(u16_to_i16(0x0000), 0);
  EXPECT_EQ(i16_to_u16(-1), 0xFFFF);
  EXPECT_EQ(i16_to_u16(-100), 0xFF9C);
}

TEST(ModbusRtu, VelocityRegRoundTrip) {
  // 1.00 m/s → 100 → 1.00
  EXPECT_EQ(vel_to_reg(1.0f), 100);
  EXPECT_FLOAT_EQ(reg_to_vel(100), 1.0f);
  // -0.50 m/s → -50 → -0.50
  EXPECT_EQ(vel_to_reg(-0.5f), -50);
  EXPECT_FLOAT_EQ(reg_to_vel(-50), -0.5f);
  // 四舍五入：1.395 → 140
  EXPECT_EQ(vel_to_reg(1.395f), 140);
}

}  // namespace driver_chassis_rs485
