// ============================================================================
// test_gps_codec — Modbus-RTU 帧编解码 + ZL-GPS-012 寄存器块解码单测
// 金标准请求帧来自 Python 参考实现：
//   append_crc(bytes([0x01,0x03,0x00,0x96,0x00,0x12])) == 01 03 00 96 00 12 25 EB
// ============================================================================

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <cstring>
#include <string>
#include <vector>

#include "driver_gps/core/gps_codec.hpp"
#include "driver_gps/core/gps_registers.hpp"
#include "driver_gps/core/modbus_rtu.hpp"

using namespace driver_gps::core;

namespace {

uint16_t f32_hi(float v) {
  uint32_t bits = 0;
  std::memcpy(&bits, &v, sizeof(bits));
  return static_cast<uint16_t>((bits >> 16) & 0xFFFF);
}
uint16_t f32_lo(float v) {
  uint32_t bits = 0;
  std::memcpy(&bits, &v, sizeof(bits));
  return static_cast<uint16_t>(bits & 0xFFFF);
}
void put_float(std::vector<uint16_t> & r, std::size_t off, float v) {
  r[off] = f32_hi(v);
  r[off + 1] = f32_lo(v);
}
void put_double(std::vector<uint16_t> & r, std::size_t off, double v) {
  uint64_t bits = 0;
  std::memcpy(&bits, &v, sizeof(bits));
  r[off + 0] = static_cast<uint16_t>((bits >> 48) & 0xFFFF);
  r[off + 1] = static_cast<uint16_t>((bits >> 32) & 0xFFFF);
  r[off + 2] = static_cast<uint16_t>((bits >> 16) & 0xFFFF);
  r[off + 3] = static_cast<uint16_t>(bits & 0xFFFF);
}
void put_u32(std::vector<uint16_t> & r, std::size_t off, uint32_t v) {
  r[off] = static_cast<uint16_t>((v >> 16) & 0xFFFF);
  r[off + 1] = static_cast<uint16_t>(v & 0xFFFF);
}

std::vector<uint8_t> make_response(uint8_t slave, const std::vector<uint16_t> & regs) {
  std::vector<uint8_t> f;
  f.push_back(slave);
  f.push_back(0x03);
  f.push_back(static_cast<uint8_t>(regs.size() * 2));
  for (uint16_t r : regs) {
    f.push_back(static_cast<uint8_t>((r >> 8) & 0xFF));
    f.push_back(static_cast<uint8_t>(r & 0xFF));
  }
  const uint16_t crc = crc16_modbus(f.data(), f.size());
  f.push_back(static_cast<uint8_t>(crc & 0xFF));
  f.push_back(static_cast<uint8_t>((crc >> 8) & 0xFF));
  return f;
}

}  // namespace

TEST(GpsModbus, RequestFrameMatchesPythonGolden) {
  const auto req = build_read_holding_request(1, 150, 18);
  const std::vector<uint8_t> golden = {0x01, 0x03, 0x00, 0x96, 0x00, 0x12, 0x25, 0xEB};
  EXPECT_EQ(req, golden);
}

TEST(GpsModbus, ParseNormalResponse) {
  const std::vector<uint16_t> regs = {0x0001};
  const auto frame = make_response(1, regs);
  std::vector<uint16_t> out;
  std::string err;
  EXPECT_TRUE(parse_read_holding_response(frame.data(), frame.size(), 1, 1, out, &err));
  EXPECT_EQ(out, regs);
  EXPECT_TRUE(err.empty());
}

TEST(GpsModbus, RejectBadCrc) {
  auto frame = make_response(1, {0x0001});
  frame.back() ^= 0xFF;
  std::vector<uint16_t> out;
  std::string err;
  EXPECT_FALSE(parse_read_holding_response(frame.data(), frame.size(), 1, 1, out, &err));
  EXPECT_NE(err.find("CRC"), std::string::npos);
}

TEST(GpsModbus, ParseExceptionResponse) {
  std::vector<uint8_t> frame = {0x01, 0x83, 0x02};
  const uint16_t crc = crc16_modbus(frame.data(), frame.size());
  frame.push_back(static_cast<uint8_t>(crc & 0xFF));
  frame.push_back(static_cast<uint8_t>((crc >> 8) & 0xFF));
  std::vector<uint16_t> out;
  std::string err;
  EXPECT_FALSE(parse_read_holding_response(frame.data(), frame.size(), 1, 1, out, &err));
  EXPECT_NE(err.find("illegal data address"), std::string::npos);
}

TEST(GpsCodec, DecodeFixed3D) {
  std::vector<uint16_t> b1(18, 0);
  put_float(b1, 0, 31.2304f);
  put_float(b1, 2, 121.4737f);
  put_float(b1, 4, 12.5f);
  put_float(b1, 6, 2.0f);  // 节
  b1[8] = 1;               // fix=1
  b1[9] = 12;              // 可视卫星
  b1[10] = 10;             // 使用卫星
  b1[11] = 6;              // 时
  b1[12] = 30;
  b1[13] = 15;
  b1[14] = 28;
  b1[15] = 12;
  b1[16] = 26;
  b1[17] = 3;              // 3D 定位

  std::vector<uint16_t> b2(4, 0);
  put_u32(b2, 0, 1798437000u);
  put_u32(b2, 2, 1798465800u);

  std::vector<uint16_t> heading(2, 0);
  put_float(heading, 0, 90.0f);

  std::vector<uint16_t> latd(4, 0), lond(4, 0);
  put_double(latd, 0, 31.230400123);
  put_double(lond, 0, 121.473700456);

  GpsSample s;
  ASSERT_TRUE(decode_sample(b1, b2, heading, latd, lond, s));
  EXPECT_TRUE(s.valid);
  EXPECT_NEAR(s.latitude, 31.230400123, 1e-6);
  EXPECT_NEAR(s.longitude, 121.473700456, 1e-6);
  EXPECT_FLOAT_EQ(s.latitude_double, 31.230400123);
  EXPECT_FLOAT_EQ(s.altitude_m, 12.5f);
  EXPECT_NEAR(s.speed_mps, 2.0f * 0.514444f, 1e-5);
  EXPECT_FLOAT_EQ(s.heading_deg, 90.0f);
  EXPECT_EQ(s.fix, 1);
  EXPECT_EQ(s.visible_sats, 12);
  EXPECT_EQ(s.used_sats, 10);
  EXPECT_EQ(s.position_mode, 3);
  EXPECT_EQ(s.hour, 6);
  EXPECT_EQ(s.minute, 30);
  EXPECT_EQ(s.second, 15);
  EXPECT_EQ(s.day, 28);
  EXPECT_EQ(s.month, 12);
  EXPECT_EQ(s.year, 26);
  EXPECT_EQ(s.utc_timestamp, 1798437000u);
  EXPECT_EQ(s.local_timestamp, 1798465800u);
}

TEST(GpsCodec, NoFixMeansInvalid) {
  std::vector<uint16_t> b1(18, 0), b2(4, 0), heading(2, 0);
  std::vector<uint16_t> latd(4, 0), lond(4, 0);
  b1[17] = 1;  // 未定位
  GpsSample s;
  ASSERT_TRUE(decode_sample(b1, b2, heading, latd, lond, s));
  EXPECT_FALSE(s.valid);
}

TEST(GpsCodec, RejectShortBlocks) {
  std::vector<uint16_t> b1(17, 0), b2(4, 0), heading(2, 0), latd(4, 0), lond(4, 0);
  GpsSample s;
  EXPECT_FALSE(decode_sample(b1, b2, heading, latd, lond, s));
}
