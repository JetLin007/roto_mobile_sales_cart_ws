// =============================================================================
// test_remote_controller.cpp — 2.4G 遥控安全映射器契约单测
// -----------------------------------------------------------------------------
// 钉住：寄存器位解析、方向→速度映射、档位边沿、协议限幅、急停/通讯丢失/
//       心跳失速 → 安全停车。纯 C++，不拉起 ROS 节点（D6 合规）。
// =============================================================================
#include <gtest/gtest.h>

#include <cmath>

#include "driver_remote_24g/core/remote_controller.hpp"
#include "driver_remote_24g/core/remote_registers.hpp"

namespace driver_remote_24g {

namespace {
// 构造一个"通讯健康、无按键"的基线按键
RemoteKeys healthy_keys(uint8_t hb = 1) {
  RemoteKeys k;
  k.comm_ok = true;
  k.heartbeat_raw = hb;
  return k;
}
}  // namespace

// ---------------------------------------------------------------------------
// 寄存器位 → 按键解析
// ---------------------------------------------------------------------------
TEST(RemoteController, ParseKeysForwardAndComm) {
  // W1 = 0x0285：bit9(前进)=1, bit7(comm_ok)=1, 低7位=0x05
  auto k = parse_keys(0x0285, 0x0000, 0x0000);
  EXPECT_TRUE(k.up);
  EXPECT_FALSE(k.down);
  EXPECT_TRUE(k.comm_ok);
  EXPECT_EQ(k.heartbeat_raw, 0x05);
}

TEST(RemoteController, ParseKeysEstop) {
  auto k = parse_keys(BIT_ESTOP, 0, 0);
  EXPECT_TRUE(k.estop);
  EXPECT_FALSE(k.comm_ok);
}

TEST(RemoteController, ParseKeysAllDirections) {
  uint16_t w1 = BIT_UP | BIT_DOWN | BIT_LEFT | BIT_RIGHT | BIT_COMM_OK;
  auto k = parse_keys(w1, BIT_DOOR_B | BIT_DOOR_C | BIT_SPARE_1, BIT_START);
  EXPECT_TRUE(k.up && k.down && k.left && k.right);
  EXPECT_TRUE(k.door_b && k.door_c);
  EXPECT_TRUE(k.spare_1);
  EXPECT_TRUE(k.start);
  EXPECT_TRUE(k.comm_ok);
}

// ---------------------------------------------------------------------------
// 驻车按键：备用1(W2 bit3)=驻车，START(W3 bit1)=解除驻车（边沿触发）
// ---------------------------------------------------------------------------
TEST(RemoteController, Spare1EdgeEngagesParking) {
  RemoteController c;
  auto k = healthy_keys();
  k.spare_1 = true;
  auto d = c.tick(0, k, true);
  EXPECT_EQ(d.parking_cmd, RemoteController::ParkingCmd::ENGAGE);
  d = c.tick(10, k, true);  // 持续按住不重复触发
  EXPECT_EQ(d.parking_cmd, RemoteController::ParkingCmd::NONE);
  k.spare_1 = false;
  c.tick(20, k, true);
  k.spare_1 = true;
  d = c.tick(30, k, true);
  EXPECT_EQ(d.parking_cmd, RemoteController::ParkingCmd::ENGAGE);
}

TEST(RemoteController, StartEdgeReleasesParking) {
  RemoteController c;
  auto k = healthy_keys();
  k.start = true;
  auto d = c.tick(0, k, true);
  EXPECT_EQ(d.parking_cmd, RemoteController::ParkingCmd::RELEASE);
  d = c.tick(10, k, true);
  EXPECT_EQ(d.parking_cmd, RemoteController::ParkingCmd::NONE);
  k.start = false;
  c.tick(20, k, true);
  k.start = true;
  d = c.tick(30, k, true);
  EXPECT_EQ(d.parking_cmd, RemoteController::ParkingCmd::RELEASE);
}

TEST(RemoteController, ParkingKeysIgnoredWhenCommLost) {
  RemoteController c;
  auto k = healthy_keys();
  k.spare_1 = true;
  k.comm_ok = false;
  auto d = c.tick(0, k, true);
  EXPECT_EQ(d.parking_cmd, RemoteController::ParkingCmd::NONE);
}

// ---------------------------------------------------------------------------
// 门键 A/B/C/D：边沿触发 → 通道 1~4 开锁事件（bit0..bit3）
// ---------------------------------------------------------------------------
TEST(RemoteController, DoorKeysEdgeEventsMapToChannels) {
  RemoteController c;
  auto k = healthy_keys();
  k.door_a = true;
  auto d = c.tick(0, k, true);
  EXPECT_EQ(d.door_events, 0x01u);
  d = c.tick(10, k, true);  // 持续按住不重复触发
  EXPECT_EQ(d.door_events, 0u);

  k.door_a = false;
  c.tick(20, k, true);
  k.door_d = true;  // D 门 → 通道 4
  d = c.tick(30, k, true);
  EXPECT_EQ(d.door_events, 0x08u);
}

TEST(RemoteController, DoorKeysIgnoredWhenCommLost) {
  RemoteController c;
  auto k = healthy_keys();
  k.door_b = true;
  k.comm_ok = false;
  auto d = c.tick(0, k, true);
  EXPECT_EQ(d.door_events, 0u);
}

TEST(RemoteController, DoorKeysStillWorkWhenEstopPressed) {
  RemoteController c;
  auto k = healthy_keys();
  k.estop = true;
  k.door_c = true;
  auto d = c.tick(0, k, true);
  EXPECT_EQ(d.door_events, 0x04u);  // C 门 → 通道 3，急停不阻止开门
  EXPECT_FALSE(d.enable);
}

// ---------------------------------------------------------------------------
// 方向 → 速度（默认档位 1：0.70 / 1.00）
// ---------------------------------------------------------------------------
TEST(RemoteController, ForwardMapsToPositiveLinear) {
  RemoteController c;
  auto k = healthy_keys();
  k.up = true;
  auto d = c.tick(0, k, true);
  EXPECT_TRUE(d.enable);
  EXPECT_FLOAT_EQ(d.linear_x, 0.70f);
  EXPECT_FLOAT_EQ(d.angular_z, 0.0f);
}

TEST(RemoteController, BackwardMapsToNegativeLinear) {
  RemoteController c;
  auto k = healthy_keys();
  k.down = true;
  auto d = c.tick(0, k, true);
  EXPECT_FLOAT_EQ(d.linear_x, -0.70f);
}

TEST(RemoteController, LeftRightAngular) {
  RemoteController c;
  auto kl = healthy_keys(); kl.left = true;
  auto kr = healthy_keys(); kr.right = true;
  EXPECT_FLOAT_EQ(c.tick(0, kl, true).angular_z, 1.00f);
  EXPECT_FLOAT_EQ(c.tick(10, kr, true).angular_z, -1.00f);
}

TEST(RemoteController, NoKeysZeroVelocityButEnabled) {
  RemoteController c;
  auto d = c.tick(0, healthy_keys(), true);
  EXPECT_TRUE(d.enable);
  EXPECT_FLOAT_EQ(d.linear_x, 0.0f);
  EXPECT_FLOAT_EQ(d.angular_z, 0.0f);
}

TEST(RemoteController, DiagonalCombinesLinearAndAngular) {
  RemoteController c;
  auto k = healthy_keys();
  k.up = true; k.left = true;
  auto d = c.tick(0, k, true);
  EXPECT_FLOAT_EQ(d.linear_x, 0.70f);
  EXPECT_FLOAT_EQ(d.angular_z, 1.00f);
}

// ---------------------------------------------------------------------------
// 档位：加速/减速边沿触发
// ---------------------------------------------------------------------------
TEST(RemoteController, DefaultGearIsOne) {
  RemoteController c;
  EXPECT_EQ(c.gear(), 1);
}

TEST(RemoteController, SpeedUpEdgeAdvancesGear) {
  RemoteController c;
  auto k = healthy_keys();
  k.speed_up = true;
  auto d = c.tick(0, k, true);
  EXPECT_TRUE(d.gear_changed);
  EXPECT_EQ(c.gear(), 2);

  // 持续按住不重复升档
  d = c.tick(10, k, true);
  EXPECT_FALSE(d.gear_changed);
  EXPECT_EQ(c.gear(), 2);

  // 释放再按 → 再升一档
  k.speed_up = false;
  c.tick(20, k, true);
  k.speed_up = true;
  d = c.tick(30, k, true);
  EXPECT_EQ(c.gear(), 3);
}

TEST(RemoteController, SpeedDownEdgeDecreasesGear) {
  RemoteController c;
  auto k = healthy_keys();
  k.speed_down = true;
  c.tick(0, k, true);
  EXPECT_EQ(c.gear(), 0);
  c.tick(10, k, true);
  EXPECT_EQ(c.gear(), 0);  // 不再降
}

TEST(RemoteController, GearBounded) {
  RemoteController c;
  for (int i = 0; i < 10; ++i) {
    auto k = healthy_keys();
    k.speed_up = true;
    c.tick(i * 10, k, true);
    k.speed_up = false;
    c.tick(i * 10 + 5, k, true);
  }
  EXPECT_EQ(c.gear(), 3);  // 最高档
}

TEST(RemoteController, HigherGearYieldsFasterSpeed) {
  RemoteController c;
  auto k = healthy_keys();
  k.up = true;
  c.tick(0, k, true);          // gear 1
  float v1 = c.tick(10, k, true).linear_x;
  k.speed_up = true; c.tick(20, k, true);  // → gear 2
  k.speed_up = false;
  float v2 = c.tick(30, k, true).linear_x;
  k.speed_up = true; c.tick(40, k, true);  // → gear 3
  k.speed_up = false;
  float v3 = c.tick(50, k, true).linear_x;
  EXPECT_LT(v1, v2);
  EXPECT_LT(v2, v3);
}

// ---------------------------------------------------------------------------
// 协议限幅
// ---------------------------------------------------------------------------
TEST(RemoteController, RespectsGlobalMaxLinear) {
  RemoteControllerConfig cfg;
  cfg.max_linear = 0.30f;
  cfg.max_angular = 0.50f;
  RemoteController c(cfg);
  auto k = healthy_keys();
  k.up = true; k.left = true;
  // 推到最高档
  for (int i = 0; i < 10; ++i) {
    k.speed_up = true; c.tick(i, k, true);
    k.speed_up = false; c.tick(i + 100, k, true);
  }
  auto d = c.tick(2000, k, true);
  EXPECT_LE(std::abs(d.linear_x), 0.30f + 1e-6);
  EXPECT_LE(std::abs(d.angular_z), 0.50f + 1e-6);
}

// ---------------------------------------------------------------------------
// 安全联锁：急停
// ---------------------------------------------------------------------------
TEST(RemoteController, EstopDisablesMotion) {
  RemoteController c;
  auto k = healthy_keys();
  k.up = true; k.estop = true;
  auto d = c.tick(0, k, true);
  EXPECT_FALSE(d.enable);
  EXPECT_TRUE(d.estop_active);
  EXPECT_FLOAT_EQ(d.linear_x, 0.0f);
  EXPECT_EQ(d.reason, "estop_pressed");
}

TEST(RemoteController, EstopReleaseRestoresControl) {
  RemoteController c;
  auto k = healthy_keys();
  k.up = true; k.estop = true;
  c.tick(0, k, true);  // 急停
  k.estop = false;
  auto d = c.tick(10, k, true);  // 释放
  EXPECT_TRUE(d.enable);
  EXPECT_FALSE(d.estop_active);
  EXPECT_FLOAT_EQ(d.linear_x, 0.70f);
}

// ---------------------------------------------------------------------------
// 安全联锁：通讯丢失
// ---------------------------------------------------------------------------
TEST(RemoteController, CommOkFalseDisables) {
  RemoteController c;
  RemoteKeys k;  // comm_ok=false
  auto d = c.tick(0, k, true);
  EXPECT_FALSE(d.enable);
  EXPECT_EQ(d.reason, "comm_lost");
}

TEST(RemoteController, ReadFailDisables) {
  RemoteController c;
  auto d = c.tick(0, healthy_keys(), false);
  EXPECT_FALSE(d.enable);
  EXPECT_EQ(d.reason, "read_fail");
}

TEST(RemoteController, NeverConnectedDisables) {
  // 从未成功过（last_ok_ms_ < 0）→ 即使按键健康也停车
  RemoteController c;
  RemoteKeys k;
  k.comm_ok = false;
  auto d = c.tick(0, k, false);
  EXPECT_FALSE(d.enable);
}

TEST(RemoteController, HeartbeatStallDisables) {
  RemoteControllerConfig cfg;
  cfg.hb_stall_ms = 100;
  cfg.comm_timeout_ms = 5000;  // 排除 comm_timeout 干扰，专测心跳失速
  RemoteController c(cfg);
  auto k = healthy_keys(/*hb=*/7);  // 心跳固定 7，不再变化
  auto d0 = c.tick(0, k, true);
  EXPECT_TRUE(d0.enable);  // 首帧正常（last_hb_change=0）
  auto d1 = c.tick(50, k, true);
  EXPECT_TRUE(d1.enable);  // 50 < 100，未失速
  auto d2 = c.tick(200, k, true);
  EXPECT_FALSE(d2.enable);  // 200-0=200 > 100，心跳失速 → 停车
  EXPECT_EQ(d2.reason, "hb_or_frame_timeout");
}

// ---------------------------------------------------------------------------
// reset
// ---------------------------------------------------------------------------
TEST(RemoteController, ResetRestoresDefaultGear) {
  RemoteController c;
  auto k = healthy_keys();
  k.speed_up = true;
  c.tick(0, k, true);  // → gear 2
  EXPECT_EQ(c.gear(), 2);
  c.reset();
  EXPECT_EQ(c.gear(), 1);
}

}  // namespace driver_remote_24g
