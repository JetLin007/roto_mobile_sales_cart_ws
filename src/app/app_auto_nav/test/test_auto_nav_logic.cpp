#include <gtest/gtest.h>
#include "app_auto_nav/auto_nav_logic.hpp"

using app_auto_nav::core::AutoNavLogic;

class AutoNavLogicTest : public ::testing::Test {
 protected:
  void SetUp() override {
    // 默认就绪环境：底盘在线、无急停、未驻车
    logic.on_chassis_snapshot(true, false, false);
  }
  // 简化 tick 调用：固定心跳超时 500ms、云端远控抢占窗口 800ms
  bool tick_at(int64_t now, float& lx, float& az) {
    return logic.tick(now, 500, 800, lx, az);
  }
  AutoNavLogic logic;
  int64_t t_{1000000};  // 固定起始时间
};

TEST_F(AutoNavLogicTest, IdleDoesNotForward) {
  float lx, az;
  EXPECT_FALSE(tick_at(t_, lx, az));
  EXPECT_EQ(logic.state(), AutoNavLogic::ST_IDLE);
}

TEST_F(AutoNavLogicTest, ArmWaitsHeartbeat) {
  logic.on_arm_request(t_);
  EXPECT_EQ(logic.state(), AutoNavLogic::ST_ARMING);
  float lx, az;
  // 无心跳：保持 ARMING，不转发
  EXPECT_FALSE(tick_at(t_ + 10, lx, az));
  EXPECT_EQ(logic.state(), AutoNavLogic::ST_ARMING);
}

TEST_F(AutoNavLogicTest, ArmThenActiveForwards) {
  logic.on_arm_request(t_);
  logic.on_heartbeat(t_ + 5);
  float lx, az;
  // 心跳就绪 + 底盘就绪 → ACTIVE
  EXPECT_TRUE(tick_at(t_ + 10, lx, az));
  EXPECT_EQ(logic.state(), AutoNavLogic::ST_ACTIVE);
}

TEST_F(AutoNavLogicTest, LimitsClamp) {
  AutoNavLogic::Limits lim;
  lim.max_linear_x = 1.0f;
  lim.min_linear_x = -0.5f;
  lim.max_angular_z = 1.0f;
  logic.set_limits(lim);

  logic.on_arm_request(t_);
  logic.on_heartbeat(t_);
  float lx, az;
  tick_at(t_, lx, az);  // 进 ACTIVE

  // 算法给超限值 +2.5 / -3.0，应被钳到 [−0.5, 1.0] / ±1.0
  AutoNavLogic::Proposal p;
  p.linear_x = 2.5f;
  p.angular_z = -3.0f;
  p.enable = true;
  p.expire_at_ms = t_ + 1000;
  logic.on_proposal(p);
  EXPECT_TRUE(tick_at(t_ + 1, lx, az));
  EXPECT_FLOAT_EQ(lx, 1.0f);
  EXPECT_FLOAT_EQ(az, -1.0f);
}

TEST_F(AutoNavLogicTest, HeartbeatLostGoesFault) {
  logic.on_arm_request(t_);
  logic.on_heartbeat(t_);
  float lx, az;
  tick_at(t_, lx, az);  // ACTIVE
  EXPECT_EQ(logic.state(), AutoNavLogic::ST_ACTIVE);

  // 超过 500ms 无心跳 → FAULT，不转发
  EXPECT_FALSE(tick_at(t_ + 600, lx, az));
  EXPECT_EQ(logic.state(), AutoNavLogic::ST_FAULT);
}

TEST_F(AutoNavLogicTest, ChassisEstopGoesFault) {
  logic.on_arm_request(t_);
  logic.on_heartbeat(t_);
  float lx, az;
  tick_at(t_, lx, az);  // ACTIVE

  logic.on_chassis_snapshot(true, true, false);  // 急停
  EXPECT_FALSE(tick_at(t_ + 1, lx, az));
  EXPECT_EQ(logic.state(), AutoNavLogic::ST_FAULT);
}

TEST_F(AutoNavLogicTest, RcTakeoverPausesForward) {
  logic.on_arm_request(t_);
  logic.on_heartbeat(t_);
  float lx, az;
  tick_at(t_, lx, az);  // ACTIVE

  AutoNavLogic::Proposal p;
  p.linear_x = 0.3f;
  p.enable = true;
  p.expire_at_ms = t_ + 1000;
  logic.on_proposal(p);
  EXPECT_TRUE(tick_at(t_ + 1, lx, az));  // 正常转发

  // RC 抢占：暂停转发
  logic.on_active_source(3 /*SRC_RC*/);
  EXPECT_FALSE(tick_at(t_ + 2, lx, az));
  EXPECT_EQ(logic.state(), AutoNavLogic::ST_ACTIVE);  // 仍 ACTIVE，只是暂停
}

TEST_F(AutoNavLogicTest, CloudRemoteTakeoverPausesForward) {
  logic.on_arm_request(t_);
  logic.on_heartbeat(t_);
  float lx, az;
  tick_at(t_, lx, az);  // ACTIVE

  AutoNavLogic::Proposal p;
  p.linear_x = 0.3f;
  p.enable = true;
  p.expire_at_ms = t_ + 5000;
  logic.on_proposal(p);
  EXPECT_TRUE(tick_at(t_ + 1, lx, az));  // 正常转发

  // 云端远控帧到达：800ms 窗口内 auto 暂停转发（让位给云端远控）
  logic.on_cloud_remote_frame(t_ + 2);
  EXPECT_FALSE(tick_at(t_ + 3, lx, az));          // 窗口内
  EXPECT_EQ(logic.reason(), "cloud_remote_takeover");
  EXPECT_EQ(logic.state(), AutoNavLogic::ST_ACTIVE);

  // 窗口到期 + 算法持续心跳（避免触发 500ms 心跳看门狗）：auto 恢复转发
  logic.on_heartbeat(t_ + 820);
  EXPECT_TRUE(tick_at(t_ + 900, lx, az));
}

TEST_F(AutoNavLogicTest, DisarmBackToIdle) {
  logic.on_arm_request(t_);
  logic.on_heartbeat(t_);
  float lx, az;
  tick_at(t_, lx, az);  // ACTIVE
  logic.on_disarm_request();
  EXPECT_EQ(logic.state(), AutoNavLogic::ST_IDLE);
  EXPECT_FALSE(tick_at(t_ + 1, lx, az));
}

int main(int argc, char** argv) {
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
