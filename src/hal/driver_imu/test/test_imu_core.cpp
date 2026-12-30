#include <gtest/gtest.h>
#include <cmath>
#include "driver_imu/imu_core.hpp"

using driver_imu::core::ImuCore;
using driver_imu::core::ImuRawFrame;

class ImuCoreTest : public ::testing::Test {
 protected:
  ImuCore core;
};

// 满量程加速度：raw=32768*0.5 → 16g 的一半
TEST_F(ImuCoreTest, AccelerometeConversion) {
  ImuRawFrame r;
  // raw = 16384 ≈ 32768/2 → 8g
  r.ax = 16384;
  auto p = core.convert(r);
  const float g = 9.80665f;
  EXPECT_NEAR(p.ax_mps2, 8.0f * g, 0.05f);
}

// 满量程角速度：raw=16384 → 2000°/s 的一半 = 1000°/s ≈ 17.45 rad/s
TEST_F(ImuCoreTest, GyroConversion) {
  ImuRawFrame r;
  r.gz = 16384;
  auto p = core.convert(r);
  const float deg2rad = 0.01745329252f;
  EXPECT_NEAR(p.gz_rad, 1000.0f * deg2rad, 0.01f);
}

// 角度：raw=32768 → 180°
TEST_F(ImuCoreTest, AngleConversion) {
  ImuRawFrame r;
  r.yaw = 32768;  // 180°
  auto p = core.convert(r);
  const float deg2rad = 0.01745329252f;
  EXPECT_NEAR(p.yaw_rad, 180.0f * deg2rad, 0.01f);
}

// 零输入：全 0
TEST_F(ImuCoreTest, ZeroInput) {
  ImuRawFrame r;
  auto p = core.convert(r);
  EXPECT_FLOAT_EQ(p.ax_mps2, 0.0f);
  EXPECT_FLOAT_EQ(p.gz_rad, 0.0f);
  EXPECT_FLOAT_EQ(p.yaw_rad, 0.0f);
}

// 磁场原样透传
TEST_F(ImuCoreTest, MagneticPassthrough) {
  ImuRawFrame r;
  r.hx = 100;
  r.hy = -200;
  auto p = core.convert(r);
  EXPECT_FLOAT_EQ(p.hx, 100.0f);
  EXPECT_FLOAT_EQ(p.hy, -200.0f);
}

int main(int argc, char** argv) {
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
