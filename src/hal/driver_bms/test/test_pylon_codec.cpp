// ============================================================================
// test_pylon_codec — 帧编解码/两级校验单测
// 金标准由 PC 端权威 Python 实现（checksum.py + pylon_client.build_frame）生成：
//   frame_42_ff / frame_4f 为 Python 实际输出的完整字节流，C++ 必须逐字节一致。
// ============================================================================

#include <gtest/gtest.h>

#include <string>

#include "driver_bms/core/pylon_codec.hpp"

using driver_bms::pylon::Bytes;
using namespace driver_bms::pylon;

namespace {

Bytes hx(const std::string & s) {
  Bytes out;
  for (std::size_t i = 0; i + 1 < s.size(); i += 2) {
    auto nib = [](char c) -> int {
      if (c >= '0' && c <= '9') return c - '0';
      if (c >= 'A' && c <= 'F') return c - 'A' + 10;
      return c - 'a' + 10;
    };
    out.push_back(static_cast<uint8_t>((nib(s[i]) << 4) | nib(s[i + 1])));
  }
  return out;
}

}  // namespace

TEST(PylonChecksum, LchksumGolden) {
  // Python: lchksum(0x012) == 0xD, make_length(0x012) == 0xD012
  EXPECT_EQ(lchksum(0x012), 0x0D);
  EXPECT_EQ(make_length(0x012), 0xD012);
  EXPECT_TRUE(verify_length(0xD012));
  EXPECT_FALSE(verify_length(0x0012));
}

TEST(PylonChecksum, HexRoundTrip) {
  const Bytes raw = {0x46, 0x42, 0x00, 0xFF, 0x0D};
  const std::string enc = hex_encode(raw);
  EXPECT_EQ(enc, "464200FF0D");
  EXPECT_EQ(hex_decode(enc), raw);
  EXPECT_THROW(hex_decode("ABC"), PylonError);  // 奇数长度
}

TEST(PylonFrame, Build42InfoFF_MatchesPythonGolden) {
  // Python build_frame(0x22, 2, 0x4A, 0x42, b'\xff') 实际输出
  const Bytes expected = hx(
      "3E3232303234413432453030324646464346430D");
  const Bytes actual = build_frame(0x22, 0x02, 0x4A, 0x42, Bytes{0xFF});
  EXPECT_EQ(actual, expected);
}

TEST(PylonFrame, Build4fEmptyInfo_MatchesPythonGolden) {
  // Python build_frame(0x22, 2, 0x4A, 0x4F, b'') 实际输出
  const Bytes expected = hx("3E323230323441344630303030464438420D");
  const Bytes actual = build_frame(0x22, 0x02, 0x4A, 0x4F, Bytes{});
  EXPECT_EQ(actual, expected);
}

TEST(PylonFrame, ParseGolden42) {
  const Bytes frame = hx("3E3232303234413432453030324646464346430D");
  ParsedFrame f = parse_frame(frame);
  EXPECT_EQ(f.ver, 0x22);
  EXPECT_EQ(f.adr, 0x02);
  EXPECT_EQ(f.cid1, 0x4A);
  EXPECT_EQ(f.cid2, 0x42);
  EXPECT_TRUE(f.lchksum_ok);
  EXPECT_TRUE(f.chksum_ok);
  ASSERT_EQ(f.info_raw.size(), 1u);
  EXPECT_EQ(f.info_raw[0], 0xFF);
}

TEST(PylonFrame, BuildParseRoundTripVariableInfo) {
  const Bytes info = {0x01, 0x1F, 0x40, 0xFE, 0x0C, 0x00, 0x80};
  const Bytes frame = build_frame(0x22, 0x02, 0x4A, 0x00, info);
  ParsedFrame f = parse_frame(frame);
  EXPECT_TRUE(f.lchksum_ok);
  EXPECT_TRUE(f.chksum_ok);
  EXPECT_EQ(f.rtn(), 0x00);
  EXPECT_EQ(f.info_raw, info);
}

TEST(PylonFrame, DetectsCorruptedChecksum) {
  Bytes frame = build_frame(0x22, 0x02, 0x4A, 0x42, Bytes{0xFF});
  ASSERT_GE(frame.size(), 6u);
  // 翻转 INFO 区一个字节但不重算 CHKSUM
  frame[13] = static_cast<uint8_t>(frame[13] ^ 0xFF);
  ParsedFrame f = parse_frame(frame);
  EXPECT_FALSE(f.chksum_ok);
}

TEST(PylonFrame, RejectsGarbage) {
  EXPECT_THROW(parse_frame(Bytes{0x00, 0x01, 0x02}), PylonError);
  Bytes no_soi = hx("3132330D");  // 有 EOI 但无 SOI 且过短
  EXPECT_THROW(parse_frame(no_soi), PylonError);
}
