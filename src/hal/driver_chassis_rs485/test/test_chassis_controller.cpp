// =============================================================================
// test_chassis_controller.cpp — 底盘安全控制器契约单测
// -----------------------------------------------------------------------------
// 钉住：模式状态机 NORMAL/OTA/FAULT 互斥、指令看门狗（边界 60/61ms）、
//       速度限幅、通信在线窗口、feedback 超时降级 FAULT、OTA 进入先停车、
//       force 复位。纯 C++，不拉起 ROS 节点（D6 合规）。
// =============================================================================
#include <gtest/gtest.h>

#include <string>

#include "driver_chassis_rs485/core/chassis_controller.hpp"

using driver_chassis_rs485::ChassisController;
using driver_chassis_rs485::ChassisMode;

namespace {
ChassisController::Config make_cfg() {
  ChassisController::Config c;
  c.cmd_timeout_ms = 60;
  c.offline_timeout_ms = 500;
  c.online_window_ms = 60;
  return c;
}
}  // namespace

// ---------------------------------------------------------------------------
// 初始态
// ---------------------------------------------------------------------------
TEST(ChassisController, InitialStateNormalAndEstops) {
  ChassisController c(make_cfg());
  EXPECT_EQ(c.mode(), ChassisMode::NORMAL);
  // 启动无指令 → 必须急停（安全默认）
  EXPECT_EQ(c.tick(1000).action, ChassisController::Action::ESTOP);
  EXPECT_TRUE(c.estop_latched());
}

// ---------------------------------------------------------------------------
// 指令看门狗
// ---------------------------------------------------------------------------
TEST(ChassisController, ValidCmdWritesVelocityAndClearsEstop) {
  ChassisController c(make_cfg());
  c.on_cmd_vel(1000, 1.0f, 0.5f, /*enable=*/true);
  auto d = c.tick(1000);
  EXPECT_EQ(d.action, ChassisController::Action::WRITE_VELOCITY);
  EXPECT_FALSE(c.estop_latched());
  EXPECT_EQ(d.linear_reg, 100);   // 1.0 ×100
  EXPECT_EQ(d.angular_reg, 50);  // 0.5 ×100
}

TEST(ChassisController, WatchdogBoundary60Valid61Expired) {
  ChassisController c(make_cfg());
  c.on_cmd_vel(1000, 1.0f, 0.0f, true);
  EXPECT_EQ(c.tick(1060).action, ChassisController::Action::WRITE_VELOCITY);  // ==60 有效
  EXPECT_EQ(c.tick(1061).action, ChassisController::Action::ESTOP);          // 61 超时
  EXPECT_TRUE(c.estop_latched());
}

TEST(ChassisController, FreshCmdRecoversFromWatchdogEstop) {
  ChassisController c(make_cfg());
  c.on_cmd_vel(1000, 1.0f, 0.0f, true);
  ASSERT_EQ(c.tick(1070).action, ChassisController::Action::ESTOP);
  c.on_cmd_vel(1070, 0.5f, 0.0f, true);
  EXPECT_EQ(c.tick(1070).action, ChassisController::Action::WRITE_VELOCITY);
  EXPECT_FALSE(c.estop_latched());
}

TEST(ChassisController, DisabledCmdCausesEstop) {
  ChassisController c(make_cfg());
  c.on_cmd_vel(1000, 1.0f, 0.0f, true);
  c.on_cmd_vel(1000, 1.0f, 0.0f, /*enable=*/false);
  EXPECT_EQ(c.tick(1000).action, ChassisController::Action::ESTOP);
}

// ---------------------------------------------------------------------------
// 速度限幅
// ---------------------------------------------------------------------------
TEST(ChassisController, ClampsLinearToProtocolLimit) {
  ChassisController c(make_cfg());
  c.on_cmd_vel(1000, 5.0f, 0.0f, true);
  EXPECT_EQ(c.tick(1000).linear_reg, 139);   // 5.0 → clamp 1.39 → 139
  c.on_cmd_vel(1000, -5.0f, 0.0f, true);
  EXPECT_EQ(c.tick(1000).linear_reg, -139);
  EXPECT_FLOAT_EQ(c.clamp_linear(1.39f), 1.39f);
  EXPECT_FLOAT_EQ(c.clamp_linear(0.0f), 0.0f);
}

// ---------------------------------------------------------------------------
// 模式状态机：OTA
// ---------------------------------------------------------------------------
TEST(ChassisController, EnterOtaStopsAndPausesControl) {
  ChassisController c(make_cfg());
  c.on_cmd_vel(1000, 1.0f, 0.0f, true);
  c.tick(1000);  // 先处于有效 NORMAL

  std::string err;
  ASSERT_TRUE(c.enter_ota(1010, err));
  EXPECT_EQ(c.mode(), ChassisMode::OTA);
  EXPECT_EQ(c.tick(1020).action, ChassisController::Action::IDLE);  // OTA 不发速度
}

TEST(ChassisController, ExitOtaReturnsToNormal) {
  ChassisController c(make_cfg());
  std::string err;
  c.enter_ota(1000, err);
  ASSERT_TRUE(c.exit_ota(/*force=*/false, 1010, err));
  EXPECT_EQ(c.mode(), ChassisMode::NORMAL);
}

TEST(ChassisController, CannotEnterOtaWhenNotNormal) {
  ChassisController c(make_cfg());
  std::string err;
  c.mark_fault(0x01, "test");
  EXPECT_FALSE(c.enter_ota(1000, err));   // FAULT 态拒绝
  EXPECT_EQ(c.mode(), ChassisMode::FAULT);
}

// ---------------------------------------------------------------------------
// 通信在线 & FAULT
// ---------------------------------------------------------------------------
TEST(ChassisController, OnlineWindowBoundary) {
  ChassisController c(make_cfg());
  c.mark_feedback_ok(1000);
  EXPECT_TRUE(c.online(1000));
  EXPECT_TRUE(c.online(1060));   // ==60 在线
  EXPECT_FALSE(c.online(1061));  // 61 离线
  EXPECT_EQ(c.heartbeat(), 1u);
  c.mark_feedback_ok(1061);
  EXPECT_EQ(c.heartbeat(), 2u);
}

TEST(ChassisController, FeedbackTimeoutGoesFaultAndKeepsEstopping) {
  ChassisController c(make_cfg());
  c.mark_feedback_ok(1000);
  c.mark_feedback_fail(1600);  // 距上次 ok 600ms > 500ms
  EXPECT_EQ(c.mode(), ChassisMode::FAULT);
  EXPECT_NE(c.fault_code(), 0u);
  EXPECT_EQ(c.tick(1600).action, ChassisController::Action::ESTOP);
}

// 启动期从未成功过：失败给真实 offline_timeout 宽限，不立即锁存 FAULT。
// （修复前第一次失败就 FAULT，导致启动期一次读抖动永久锁死、电机不转）
TEST(ChassisController, StartupGraceAvoidsInstantFault) {
  ChassisController c(make_cfg());
  c.mark_feedback_fail(1000);
  EXPECT_EQ(c.mode(), ChassisMode::NORMAL);
  c.mark_feedback_fail(1400);  // 距首次失败 400ms < 500
  EXPECT_EQ(c.mode(), ChassisMode::NORMAL);
  c.mark_feedback_fail(1500);  // ==500，不触发（>500 才触发）
  EXPECT_EQ(c.mode(), ChassisMode::NORMAL);
  c.mark_feedback_fail(1501);  // 501ms > 500 → FAULT
  EXPECT_EQ(c.mode(), ChassisMode::FAULT);
  EXPECT_EQ(c.fault_code(), 0x0101u);
}

// 反馈恢复：仅反馈离线(0x0101)故障自动回 NORMAL，且清看门狗不窜车。
TEST(ChassisController, FeedbackOkAutoRecoversOfflineFault) {
  ChassisController c(make_cfg());
  c.mark_feedback_ok(1000);
  c.mark_feedback_fail(1600);  // → FAULT 0x0101
  ASSERT_EQ(c.mode(), ChassisMode::FAULT);
  c.mark_feedback_ok(1601);    // 反馈恢复 → 自动回 NORMAL
  EXPECT_EQ(c.mode(), ChassisMode::NORMAL);
  EXPECT_EQ(c.fault_code(), 0u);
  EXPECT_EQ(c.tick(1601).action, ChassisController::Action::ESTOP);  // 无指令不窜车
}

// 硬件类故障（非 0x0101）不因反馈恢复而自动清除，需人工复位。
TEST(ChassisController, NonOfflineFaultNotAutoRecovered) {
  ChassisController c(make_cfg());
  c.mark_fault(0x9999, "hw fault");
  ASSERT_EQ(c.mode(), ChassisMode::FAULT);
  c.mark_feedback_ok(1000);
  EXPECT_EQ(c.mode(), ChassisMode::FAULT);
  EXPECT_EQ(c.fault_code(), 0x9999u);
}

TEST(ChassisController, ForceExitResetsFaultToNormal) {
  ChassisController c(make_cfg());
  c.mark_fault(0x0101, "offline");
  ASSERT_EQ(c.mode(), ChassisMode::FAULT);
  std::string err;
  EXPECT_TRUE(c.exit_ota(/*force=*/true, 1000, err));
  EXPECT_EQ(c.mode(), ChassisMode::NORMAL);
  EXPECT_EQ(c.fault_code(), 0u);
  EXPECT_FALSE(c.estop_latched());
}

// ---------------------------------------------------------------------------
// 驻车联锁
// ---------------------------------------------------------------------------
TEST(ChassisController, ParkingBlocksMotionUntilRelease) {
  ChassisController c(make_cfg());
  c.on_cmd_vel(1000, 1.0f, 0.0f, true);
  ASSERT_EQ(c.tick(1000).action, ChassisController::Action::WRITE_VELOCITY);

  std::string err;
  ASSERT_TRUE(c.set_parked(/*on=*/true, 1005, err));
  EXPECT_TRUE(c.parked());
  // 驻车期间即使收到有效速度指令也恒急停
  c.on_cmd_vel(1010, 1.0f, 0.0f, true);
  EXPECT_EQ(c.tick(1010).action, ChassisController::Action::ESTOP);
  EXPECT_TRUE(c.estop_latched());

  // 解除驻车后不沿用旧指令，必须等新的有效 /cmd_vel
  ASSERT_TRUE(c.set_parked(/*on=*/false, 1020, err));
  EXPECT_FALSE(c.parked());
  EXPECT_EQ(c.tick(1020).action, ChassisController::Action::ESTOP);

  c.on_cmd_vel(1030, 0.5f, 0.0f, true);
  auto d = c.tick(1030);
  EXPECT_EQ(d.action, ChassisController::Action::WRITE_VELOCITY);
  EXPECT_EQ(d.linear_reg, 50);
}

TEST(ChassisController, ParkingRejectedInOta) {
  ChassisController c(make_cfg());
  std::string err;
  ASSERT_TRUE(c.enter_ota(1000, err));
  EXPECT_FALSE(c.set_parked(true, 1010, err));
  EXPECT_FALSE(c.parked());
}
