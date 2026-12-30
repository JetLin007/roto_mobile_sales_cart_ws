#include <gtest/gtest.h>
#include <cstring>
#include "driver_radar/radar_core.hpp"

// radar_core 为 header-only 自由函数集（无 RadarCore 类），直接用命名空间
using namespace driver_radar::core;

class RadarCoreTest : public ::testing::Test {
 protected:
  // 构造一个完整 COM 帧：AA AA [帧ID_H 帧ID_L] [8字节数据] 55 55
  std::array<uint8_t, 14> make_frame(uint16_t frame_id, const uint8_t data[8]) {
    std::array<uint8_t, 14> f;
    f[0] = 0xAA; f[1] = 0xAA;
    f[2] = static_cast<uint8_t>(frame_id & 0xFF);         // little-endian
    f[3] = static_cast<uint8_t>((frame_id >> 8) & 0xFF);
    for (int i = 0; i < 8; ++i) f[4 + i] = data[i];
    f[12] = 0x55; f[13] = 0x55;
    return f;
  }
};

// 帧边界检测：完整帧返回 14
TEST_F(RadarCoreTest, FrameBoundaryDetected) {
  uint8_t data[8] = {0};
  auto f = make_frame(0x60B, data);
  EXPECT_EQ(driver_radar::core::find_frame_len(f.data(), f.size()), 14u);
}

// 帧边界检测：数据不足返回 0
TEST_F(RadarCoreTest, ShortBufferNoFrame) {
  uint8_t buf[5] = {0xAA, 0xAA, 0x60, 0x06, 0x00};
  EXPECT_EQ(driver_radar::core::find_frame_len(buf, 5), 0u);
}

// 帧边界检测：头尾不对返回 0
TEST_F(RadarCoreTest, WrongTailNoFrame) {
  uint8_t buf[14] = {0xAA, 0xAA, 0x60, 0x06, 0,0,0,0,0,0,0,0, 0x00, 0x00};
  EXPECT_EQ(driver_radar::core::find_frame_len(buf, 14), 0u);
}

// 帧ID 提取（little-endian）
TEST_F(RadarCoreTest, FrameIdExtract) {
  uint8_t data[8] = {0};
  auto f = make_frame(0x60B, data);
  EXPECT_EQ(driver_radar::core::frame_id_of(f.data()), 0x060Bu);
}

// 位域解析：构造一个已知目标，验证物理值换算
// 布局：DistLong start=19 len=13，我们直接测 bits() 提取与 offset/res 换算
TEST_F(RadarCoreTest, TargetParsing) {
  // 手工构造 8 字节：ID=5，DistLong raw=500(→0.1m 分辨率，offset -500 → 0m? 不对)
  // 为可测，直接构造一个 le64 再喂 parse_target。
  // DistLong raw=500*10=5000? 我们用更简单方式：data 全 0 时所有物理值应= offset
  uint8_t data[8] = {0};
  auto t = driver_radar::core::parse_target(data);
  // raw=0 → dist_long = 0*0.1 - 500 = -500m（极端最小值）
  EXPECT_FLOAT_EQ(t.dist_long_m, -500.0f);
  EXPECT_FLOAT_EQ(t.vrel_long_mps, -128.0f);
  EXPECT_FLOAT_EQ(t.rcs_db, -64.0f);
  EXPECT_EQ(t.target_id, 0u);
}

// 列表头解析：目标数量 + 循环计数
TEST_F(RadarCoreTest, ListHeaderParsing) {
  // le64: NofObjects 在 start0 len8=0x07, MeasCount 在 start16 len16=0x000A
  uint8_t data[8] = {0x07, 0x00, 0x0A, 0x00, 0, 0, 0, 0};
  uint8_t nobj = 0; uint16_t mcnt = 0;
  driver_radar::core::parse_list_header(data, nobj, mcnt);
  EXPECT_EQ(nobj, 7u);
  EXPECT_EQ(mcnt, 10u);
}

int main(int argc, char** argv) {
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
