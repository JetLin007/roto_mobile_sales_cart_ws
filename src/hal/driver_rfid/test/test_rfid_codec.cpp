// =============================================================================
// test_rfid_codec.cpp — EPCList 解析 / 集合 diff / 核验判定 / 波特率映射单测
// 纯逻辑测试，不链接厂家 so，可在任意构建机（含 x86 CI）运行。
// =============================================================================
#include "driver_rfid/core/rfid_types.hpp"

#include <gtest/gtest.h>

#include <string>
#include <vector>

namespace core = driver_rfid::core;

namespace {

// 12 字节标准 EPC 样本（与现场 CSV/标签编码同风格）
const std::vector<unsigned char> kEpc12A = {
    0xE2, 0x00, 0x00, 0x17, 0x22, 0x11, 0x01, 0x46, 0x21, 0x90, 0xAB, 0xCD};
const std::vector<unsigned char> kEpc12B = {
    0xE2, 0x00, 0x00, 0x17, 0x22, 0x11, 0x01, 0x46, 0x21, 0x90, 0xAB, 0xCE};
const char * kEpc12AHex = "E2000017221101462190ABCD";
const char * kEpc12BHex = "E2000017221101462190ABCE";

void append_segment(std::vector<unsigned char> & buf,
                   const std::vector<unsigned char> & epc,
                   unsigned char rssi, bool phase_ext = false) {
  unsigned char len_byte = static_cast<unsigned char>(epc.size());
  if (phase_ext) len_byte |= 0x40;  // bit6：RSSI 后附加 7 字节相位/频点
  buf.push_back(len_byte);
  buf.insert(buf.end(), epc.begin(), epc.end());
  buf.push_back(rssi);
  if (phase_ext) {
    // 起始相位(2)+结束相位(2)+频点(3)
    const unsigned char ext[7] = {0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07};
    buf.insert(buf.end(), ext, ext + 7);
  }
}

}  // namespace

TEST(RfidCodec, NormalizeEpcStripsSeparatorsAndPrefix) {
  EXPECT_EQ(core::normalize_epc(" e200:0017-AB "), "E2000017AB");
  EXPECT_EQ(core::normalize_epc("0xe200"), "E200");
  EXPECT_EQ(core::normalize_epc("E2000017221101462190ABCD"),
            "E2000017221101462190ABCD");
  EXPECT_EQ(core::normalize_epc(""), "");
}

TEST(RfidCodec, BytesToHexUpper) {
  EXPECT_EQ(core::bytes_to_hex_upper(kEpc12A.data(),
                                     static_cast<int>(kEpc12A.size())),
            kEpc12AHex);
  EXPECT_EQ(core::bytes_to_hex_upper(nullptr, 3), "");
  EXPECT_EQ(core::bytes_to_hex_upper(kEpc12A.data(), 0), "");
}

TEST(RfidCodec, ParsePlainSegments) {
  std::vector<unsigned char> buf;
  append_segment(buf, kEpc12A, 0x5A);  // RSSI=90
  append_segment(buf, kEpc12B, 0x33);  // RSSI=51

  auto tags = core::parse_epc_list(buf.data(), static_cast<int>(buf.size()), 2);
  ASSERT_EQ(tags.size(), 2u);
  EXPECT_EQ(tags[0].epc, kEpc12AHex);
  EXPECT_EQ(tags[0].rssi, 90);
  EXPECT_EQ(tags[1].epc, kEpc12BHex);
  EXPECT_EQ(tags[1].rssi, 51);
}

TEST(RfidCodec, ParseDeduplicatesRepeatedEpc) {
  std::vector<unsigned char> buf;
  append_segment(buf, kEpc12A, 0x10);
  append_segment(buf, kEpc12A, 0x20);

  auto tags = core::parse_epc_list(buf.data(), static_cast<int>(buf.size()), 2);
  ASSERT_EQ(tags.size(), 1u);
  EXPECT_EQ(tags[0].epc, kEpc12AHex);
}

TEST(RfidCodec, ParsePhaseExtensionSkipsSevenBytes) {
  std::vector<unsigned char> buf;
  append_segment(buf, kEpc12A, 0x5A, /*phase_ext=*/true);
  append_segment(buf, kEpc12B, 0x33, /*phase_ext=*/false);

  auto tags = core::parse_epc_list(buf.data(), static_cast<int>(buf.size()), 2);
  ASSERT_EQ(tags.size(), 2u);
  EXPECT_EQ(tags[0].epc, kEpc12AHex);
  EXPECT_EQ(tags[1].epc, kEpc12BHex);  // 偏移必须正确跨过 7 字节扩展
}

TEST(RfidCodec, ParseTruncatedBufferIsSafe) {
  // 声明 12 字节 EPC 但缓冲在 EPC 中途结束：放弃该段，不产生越界/半截标签
  std::vector<unsigned char> buf = {0x0C, 0xE2, 0x00, 0x00};
  auto tags = core::parse_epc_list(buf.data(), static_cast<int>(buf.size()), 1);
  EXPECT_TRUE(tags.empty());

  EXPECT_TRUE(core::parse_epc_list(nullptr, 10, 1).empty());
  EXPECT_TRUE(core::parse_epc_list(buf.data(), 0, 1).empty());
  EXPECT_TRUE(core::parse_epc_list(buf.data(), 3, 0).empty());
}

TEST(RfidCodec, ToEpcSetNormalizesDedupAndSorts) {
  std::vector<core::TagReading> readings = {
      {"e2000017221101462190abce", 1},
      {kEpc12AHex, 2},
      {"e200:0017:2211:0146:2190:abcd", 3},  // 与 kEpc12A 同一标签
  };
  auto set = core::to_epc_set(readings);
  ASSERT_EQ(set.size(), 2u);
  EXPECT_EQ(set[0], kEpc12AHex);  // 排序后 ABCD < ABCE
  EXPECT_EQ(set[1], kEpc12BHex);
}

TEST(RfidCodec, DiffSetsClassifiesTakenAndAdded) {
  std::vector<std::string> base = {"A", "B", "C"};
  std::vector<std::string> cur = {"b", "C", "D"};  // B 小写验证归一化

  auto diffs = core::diff_sets(base, cur);
  ASSERT_EQ(diffs.size(), 2u);
  // 输出按 epc 排序：A(TAKEN) 在 D(ADDED) 前
  EXPECT_EQ(diffs[0].epc, "A");
  EXPECT_EQ(diffs[0].status, core::DiffStatus::Taken);
  EXPECT_EQ(diffs[1].epc, "D");
  EXPECT_EQ(diffs[1].status, core::DiffStatus::Added);

  EXPECT_TRUE(core::diff_sets(base, base).empty());
}

TEST(RfidCodec, JudgeWithoutAuthorizationDefersToCloud) {
  // 云端未下发授权清单：不做硬裁决，客观 diff 照常上报，判定给 MATCH
  EXPECT_EQ(core::judge_verification({"A"}, {}, {}),
            core::Verification::Match);
}

TEST(RfidCodec, JudgeFullAuthorizedPickupIsMatch) {
  std::vector<std::string> base = {"A", "B"};
  std::vector<std::string> auth = {"a", "b"};  // 小写也应匹配
  // 两件授权商品全部取走，无新增
  EXPECT_EQ(core::judge_verification(base, {}, auth),
            core::Verification::Match);
}

TEST(RfidCodec, JudgePartialPickupIsPartialMatch) {
  std::vector<std::string> base = {"A", "B"};
  std::vector<std::string> auth = {"A", "B"};
  // 只取走 B，A 仍在柜内（少拿/漏拿）
  EXPECT_EQ(core::judge_verification(base, {"A"}, auth),
            core::Verification::PartialMatch);
}

TEST(RfidCodec, JudgeTakingUnauthorizedItemIsMismatch) {
  // X 是非授权的柜内标签，被一起取走（多拿）
  std::vector<std::string> base = {"A", "B", "X"};
  std::vector<std::string> auth = {"A", "B"};
  EXPECT_EQ(core::judge_verification(base, {"A"}, auth),
            core::Verification::Mismatch);
}

TEST(RfidCodec, JudgeAddedTagIsMismatch) {
  // 柜内出现 baseline 之外的新增标签（混入/异常放回）
  std::vector<std::string> base = {"A", "B"};
  std::vector<std::string> auth = {"A", "B"};
  EXPECT_EQ(core::judge_verification(base, {"Z"}, auth),
            core::Verification::Mismatch);
}

TEST(RfidCodec, JudgeAuthorizedTagMissingFromBaselineIsConservative) {
  // 授权标签基线漏读，且没有任何取走：无法证明交易完成 → PARTIAL，绝不虚报 MATCH
  std::vector<std::string> base = {"A"};
  std::vector<std::string> auth = {"GHOST"};
  EXPECT_EQ(core::judge_verification(base, {"A"}, auth),
            core::Verification::PartialMatch);
  // 发生了取走但取的是未授权的 A → MISMATCH
  EXPECT_EQ(core::judge_verification(base, {}, auth),
            core::Verification::Mismatch);
}

TEST(RfidCodec, BaudrateVendorCodes) {
  // 手册 §3.1.2：57600 编码为 5（非连续序号），这是本项目现场固定波特率
  EXPECT_EQ(core::baud_to_code(9600), 0);
  EXPECT_EQ(core::baud_to_code(19200), 1);
  EXPECT_EQ(core::baud_to_code(38400), 2);
  EXPECT_EQ(core::baud_to_code(57600), 5);
  EXPECT_EQ(core::baud_to_code(115200), 6);
  EXPECT_EQ(core::baud_to_code(921600), 7);
  EXPECT_EQ(core::baud_to_code(12345), -1);
}

TEST(RfidCodec, VerificationNamesAreStable) {
  EXPECT_STREQ(core::verification_name(core::Verification::Match), "MATCH");
  EXPECT_STREQ(core::verification_name(core::Verification::PartialMatch),
               "PARTIAL_MATCH");
  EXPECT_STREQ(core::verification_name(core::Verification::Mismatch), "MISMATCH");
}

TEST(RfidTransport, ParsesCanonicalAndAliasValues) {
  core::RfidTransport out = core::RfidTransport::Serial;

  EXPECT_TRUE(core::transport_from_string("auto", &out));
  EXPECT_EQ(out, core::RfidTransport::Auto);
  EXPECT_TRUE(core::transport_from_string(" AUTO ", &out));
  EXPECT_EQ(out, core::RfidTransport::Auto);

  EXPECT_TRUE(core::transport_from_string("serial", &out));
  EXPECT_EQ(out, core::RfidTransport::Serial);
  EXPECT_TRUE(core::transport_from_string("UART", &out));
  EXPECT_EQ(out, core::RfidTransport::Serial);

  EXPECT_TRUE(core::transport_from_string("tcp", &out));
  EXPECT_EQ(out, core::RfidTransport::Tcp);
  EXPECT_TRUE(core::transport_from_string("Network", &out));
  EXPECT_EQ(out, core::RfidTransport::Tcp);
  EXPECT_TRUE(core::transport_from_string("eth", &out));
  EXPECT_EQ(out, core::RfidTransport::Tcp);
}

TEST(RfidTransport, RejectsUnknownAndNullOutput) {
  core::RfidTransport out = core::RfidTransport::Auto;
  EXPECT_FALSE(core::transport_from_string("bluetooth", &out));
  EXPECT_FALSE(core::transport_from_string("", &out));
  // 解析失败不得改写调用方传入的当前值
  EXPECT_EQ(out, core::RfidTransport::Auto);
  EXPECT_FALSE(core::transport_from_string("tcp", nullptr));
}

TEST(RfidTransport, NamesRoundTrip) {
  EXPECT_STREQ(core::transport_name(core::RfidTransport::Auto), "auto");
  EXPECT_STREQ(core::transport_name(core::RfidTransport::Serial), "serial");
  EXPECT_STREQ(core::transport_name(core::RfidTransport::Tcp), "tcp");

  core::RfidTransport parsed = core::RfidTransport::Serial;
  ASSERT_TRUE(core::transport_from_string(
      core::transport_name(core::RfidTransport::Tcp), &parsed));
  EXPECT_EQ(parsed, core::RfidTransport::Tcp);
}
