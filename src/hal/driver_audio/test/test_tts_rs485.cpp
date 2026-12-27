// =============================================================================
// test_tts_rs485.cpp — BY-E001 帧拼装契约单测（iconv UTF-8→GB2312 字节金标准）
// 纯逻辑，不依赖 ROS / 串口 / DB，CI 在 WSL2 用 g++ 即可跑。
// 金标准字节来自已在容器实测的 Python 版输出（保证 C++ 重写逐字节等价）。
// =============================================================================
#include <gtest/gtest.h>

#include <cstdint>
#include <vector>

#include "driver_audio/core/tts_rs485.hpp"

using driver_audio::core::TtsRs485;

namespace {
std::string hex_str(const std::vector<uint8_t> & b) {
  std::string s;
  char buf[4];
  for (uint8_t c : b) {
    std::snprintf(buf, sizeof(buf), "%02x ", c);
    s += buf;
  }
  return s;
}
}  // namespace

TEST(TtsRs485, ValidSpeakerSet) {
  EXPECT_TRUE(TtsRs485::is_valid_speaker(3));
  EXPECT_TRUE(TtsRs485::is_valid_speaker(51));
  EXPECT_TRUE(TtsRs485::is_valid_speaker(55));
  EXPECT_FALSE(TtsRs485::is_valid_speaker(0));
  EXPECT_FALSE(TtsRs485::is_valid_speaker(99));
}

// scene=order_start → #[m3][v5] + "您的订单已开始制作，请稍候" GB2312，共 35 字节
TEST(TtsRs485, BuildFrameSceneOrderStart) {
  const std::vector<uint8_t> f =
      TtsRs485::build_frame("您的订单已开始制作，请稍候", 3, 5);
  const std::vector<uint8_t> expected = {
      '#', '[', 'm', '3', ']', '[', 'v', '5', ']',
      0xc4, 0xfa, 0xb5, 0xc4, 0xb6, 0xa9, 0xb5, 0xa5,
      0xd2, 0xd1, 0xbf, 0xaa, 0xca, 0xbc, 0xd6, 0xc6,
      0xd7, 0xf7, 0xa3, 0xac, 0xc7, 0xeb, 0xc9, 0xd4,
      0xba, 0xf2};
  ASSERT_EQ(f.size(), expected.size()) << "got: " << hex_str(f);
  EXPECT_EQ(f, expected) << "got: " << hex_str(f);
}

// 云端 cmd/voice text="云端测试语音" speaker=55 volume=8 → 22 字节
TEST(TtsRs485, BuildFrameCloudText) {
  const std::vector<uint8_t> f =
      TtsRs485::build_frame("云端测试语音", 55, 8);
  const std::vector<uint8_t> expected = {
      '#', '[', 'm', '5', '5', ']', '[', 'v', '8', ']',
      0xd4, 0xc6, 0xb6, 0xcb, 0xb2, 0xe2, 0xca, 0xd4,
      0xd3, 0xef, 0xd2, 0xf4};
  ASSERT_EQ(f.size(), expected.size()) << "got: " << hex_str(f);
  EXPECT_EQ(f, expected) << "got: " << hex_str(f);
}

// 非法发音人/越界音量 → 不加对应标记
TEST(TtsRs485, BuildFrameSkipsInvalidMarkers) {
  const std::vector<uint8_t> f =
      TtsRs485::build_frame("测试", 99, 0);
  // 仅 '#' + "测试" GB2312（测=b2 e2, 试=ca d4）
  const std::vector<uint8_t> expected = {'#', 0xb2, 0xe2, 0xca, 0xd4};
  EXPECT_EQ(f, expected) << "got: " << hex_str(f);
}

// 播报时长估算（用于节流，避免下一条提前写入打断当前播报）
TEST(TtsRs485, EstimateSpeakDuration) {
  // 空串 = base 300ms
  EXPECT_EQ(TtsRs485::estimate_speak_ms(""), 300);
  // ASCII：150ms/字
  EXPECT_EQ(TtsRs485::estimate_speak_ms("OK"), 300 + 2 * 150);
  // 中文：280ms/字（多字节 UTF-8 只计 1 次）
  EXPECT_EQ(TtsRs485::estimate_speak_ms("欢迎光临"), 300 + 4 * 280);
  // 长句 18 个全角字符（含全角逗号）→ 300 + 18*280 = 5340
  EXPECT_EQ(TtsRs485::estimate_speak_ms("您的餐品已制作完成，请取餐，谢谢惠顾"),
            300 + 18 * 280);
}

int main(int argc, char ** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
