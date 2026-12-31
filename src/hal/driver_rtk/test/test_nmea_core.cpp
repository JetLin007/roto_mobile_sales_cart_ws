// nmea_core.hpp 纯逻辑单测：checksum / 切行 / GGA / RMC / HDT 解析 / 度分换算
#include "driver_rtk/nmea_core.hpp"

#include <gtest/gtest.h>
#include <string>

using namespace driver_rtk::core;

TEST(NmeaCore, VerifyChecksumGood) {
  // $GNGGA,120000.00,3110.1234,N,12130.5678,E,4,12,0.8,10.0,M,0.0,M,1.0,1234*xx
  // 手工算 XOR
  const std::string body = "GNGGA,120000.00,3110.1234,N,12130.5678,E,4,12,0.8,10.0,M,0.0,M,1.0,1234";
  uint8_t x = 0;
  for (char c : body) x ^= static_cast<uint8_t>(c);
  char hex[8];
  snprintf(hex, sizeof(hex), "%02X", x);
  const std::string sentence = "$" + body + "*" + hex;
  EXPECT_TRUE(VerifyChecksum(sentence));
}

TEST(NmeaCore, VerifyChecksumBad) {
  EXPECT_FALSE(VerifyChecksum("$GNGGA,120000.00,3110.1234,N,12130.5678,E,4,12,0.8,10.0,M,0.0,M,1.0,1234*ZZ"));
  EXPECT_FALSE(VerifyChecksum("$GPGGA,123456*00"));
}

TEST(NmeaCore, LineBufferSplitsOnNewline) {
  NmeaLineBuffer buf;
  // 噪声 + 两条完整句 + 半截
  const std::string chunk = "xx$GPGGA,aaa*0A\r\n$GPRMC,bbb*0B\r\n$GPHDT,12.3,T*";
  auto out = buf.Feed(chunk.data(), chunk.size());
  ASSERT_EQ(out.size(), 2u);
  EXPECT_EQ(out[0], "$GPGGA,aaa*0A");
  EXPECT_EQ(out[1], "$GPRMC,bbb*0B");
  // 补完最后半截
  auto out2 = buf.Feed("3C\r\n", 4);
  ASSERT_EQ(out2.size(), 1u);
  EXPECT_EQ(out2[0], "$GPHDT,12.3,T*3C");
}

TEST(NmeaCore, DmmToDegLatLon) {
  // 31°10.1234' N = 31 + 10.1234/60 = 31.168723°
  EXPECT_NEAR(DmmToDeg("3110.1234", "N"), 31.168723, 1e-4);
  // 南纬为负
  EXPECT_NEAR(DmmToDeg("3110.1234", "S"), -31.168723, 1e-4);
  // 经度 121°30.5678' E
  EXPECT_NEAR(DmmToDeg("12130.5678", "E"), 121.509463, 1e-4);
  EXPECT_NEAR(DmmToDeg("12130.5678", "W"), -121.509463, 1e-4);
}

TEST(NmeaCore, ParseGgaRtkFixed) {
  // $GNGGA,120000.00,3110.1234,N,12130.5678,E,4,12,0.8,10.0,M,0.0,M,1.0,1234*xx
  // 直接构造一条 checksum 正确的句子
  const std::string body = "GNGGA,120000.00,3110.1234,N,12130.5678,E,4,12,0.8,10.0,M,0.0,M,1.0,1234";
  uint8_t x = 0; for (char c : body) x ^= static_cast<uint8_t>(c);
  const std::string s = "$" + body + "*" + [&] { char h[8]; snprintf(h,8,"%02X",x); return std::string(h); }();

  ASSERT_TRUE(VerifyChecksum(s));
  ASSERT_EQ(RouteType(s), SentenceType::kGga);
  auto f = ParseGga(s);
  EXPECT_TRUE(f.valid);
  EXPECT_EQ(f.quality, FixQuality::kRtkFixed);
  EXPECT_EQ(f.satellites, 12u);
  EXPECT_NEAR(f.hdop, 0.8f, 1e-3);
  EXPECT_NEAR(f.altitude_m, 10.0f, 1e-3);
  EXPECT_NEAR(f.diff_age_sec, 1.0f, 1e-3);
  EXPECT_EQ(f.base_station_id, 1234u);
}

TEST(NmeaCore, ParseGgaInvalidQuality) {
  // quality=0 → kInvalid
  const std::string body = "GNGGA,120000.00,0,N,0,E,0,0,99.0,0.0,M,0.0,M,,*xx";
  uint8_t x = 0; for (char c : body) x ^= static_cast<uint8_t>(c);
  const std::string s = "$" + body + "*" + [&] { char h[8]; snprintf(h,8,"%02X",x); return std::string(h); }();
  auto f = ParseGga(s);
  EXPECT_EQ(f.quality, FixQuality::kInvalid);
  // 空 diffAge 字段 → ToFloat 默认 0
  EXPECT_FLOAT_EQ(f.diff_age_sec, 0.0f);
}

TEST(NmeaCore, ParseRmcSpeedAndCourse) {
  // 速度 10 节 = 5.14444 m/s；航迹向 45°
  const std::string body = "GNRMC,120000.00,A,0,N,0,E,10.0,45.0,010126,,*xx";
  uint8_t x = 0; for (char c : body) x ^= static_cast<uint8_t>(c);
  const std::string s = "$" + body + "*" + [&] { char h[8]; snprintf(h,8,"%02X",x); return std::string(h); }();
  ASSERT_EQ(RouteType(s), SentenceType::kRmc);
  auto m = ParseRmc(s);
  EXPECT_TRUE(m.valid);
  EXPECT_TRUE(m.active);
  EXPECT_NEAR(m.speed_mps, 5.14444f, 1e-3);
  EXPECT_NEAR(m.course_deg, 45.0f, 1e-3);
}

TEST(NmeaCore, ParseHdt) {
  const std::string body = "GPHDT,123.45,T*xx";
  uint8_t x = 0; for (char c : body) x ^= static_cast<uint8_t>(c);
  const std::string s = "$" + body + "*" + [&] { char h[8]; snprintf(h,8,"%02X",x); return std::string(h); }();
  ASSERT_EQ(RouteType(s), SentenceType::kHdt);
  auto h = ParseHdt(s);
  EXPECT_TRUE(h.valid);
  EXPECT_NEAR(h.heading_deg, 123.45f, 1e-3);
}

// 真机 YXT-982V7 航向语句为 $GBTHS（True Heading + Status），去 talker 后是 "THS"
TEST(NmeaCore, ParseThsValid) {
  // $GBTHS,45.6,A*xx  (A=航向有效)
  const std::string body = "GBTHS,45.6,A*xx";
  uint8_t x = 0; for (char c : body) x ^= static_cast<uint8_t>(c);
  const std::string s = "$" + body + "*" + [&] { char h[8]; snprintf(h,8,"%02X",x); return std::string(h); }();
  ASSERT_EQ(RouteType(s), SentenceType::kHdt);   // THS 也路由到 kHdt
  auto h = ParseHdt(s);
  EXPECT_TRUE(h.valid);
  EXPECT_NEAR(h.heading_deg, 45.6f, 1e-3);
}

// 真机未定位时输出 $GBTHS,,V → 必须判无效，避免发出 heading=0 的假航向
TEST(NmeaCore, ParseThsInvalidWhenNoFix) {
  const std::string body = "GBTHS,,V*xx";
  uint8_t x = 0; for (char c : body) x ^= static_cast<uint8_t>(c);
  const std::string s = "$" + body + "*" + [&] { char h[8]; snprintf(h,8,"%02X",x); return std::string(h); }();
  ASSERT_EQ(RouteType(s), SentenceType::kHdt);
  auto h = ParseHdt(s);
  EXPECT_FALSE(h.valid);                          // 空 heading + V 状态 → invalid
}

int main(int argc, char** argv) {
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
