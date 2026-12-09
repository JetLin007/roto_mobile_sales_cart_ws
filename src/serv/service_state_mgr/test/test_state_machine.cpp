// =============================================================================
// test_state_machine.cpp — 整车状态机契约单测（架构 v1.2 §6.6）
// -----------------------------------------------------------------------------
// 钉住：8 状态集、合法/非法转移裁决、OFFLINE 禁止显式进入、INIT 自检门槛、
//       心跳超时降级、自检超时降级。纯 C++，不拉起 ROS 节点。
// =============================================================================
#include <gtest/gtest.h>

#include "robot_msgs/msg/cart_state.hpp"
#include "service_state_mgr/core/state_machine.hpp"

using C = robot_msgs::msg::CartState;
using SM = service_state_mgr::core::StateMachine;

namespace {
// 把状态机推到 IDLE：标记关键驱动就绪 + tick 触发自检通过
void go_idle(SM & sm, int64_t now = 1000) {
  sm.heartbeat_seen(SM::DRV_CHASSIS, now);
  sm.heartbeat_seen(SM::DRV_BMS, now);
  sm.tick(now, 1500, now + 15000);  // now < deadline → 自检通过 → IDLE
}
}  // namespace

// ---------------------------------------------------------------------------
// 基本状态查询
// ---------------------------------------------------------------------------
TEST(StateMachine, InitialStateIsInit) {
  SM sm;
  EXPECT_EQ(sm.current_state(), C::STATE_INIT);
  EXPECT_FALSE(sm.current_message().empty());
}

TEST(StateMachine, StateNameAndValidity) {
  EXPECT_STREQ(SM::state_name(C::STATE_INIT), "INIT");
  EXPECT_STREQ(SM::state_name(C::STATE_IDLE), "IDLE");
  EXPECT_STREQ(SM::state_name(C::STATE_ORDERING), "ORDERING");
  EXPECT_STREQ(SM::state_name(C::STATE_MAKING), "MAKING");
  EXPECT_STREQ(SM::state_name(C::STATE_REMOTE_DRIVE), "REMOTE_DRIVE");
  EXPECT_STREQ(SM::state_name(C::STATE_OTA), "OTA");
  EXPECT_STREQ(SM::state_name(C::STATE_FAULT), "FAULT");
  EXPECT_STREQ(SM::state_name(C::STATE_OFFLINE), "OFFLINE");
  EXPECT_STREQ(SM::state_name(99), "UNKNOWN");

  EXPECT_TRUE(SM::is_valid_state(C::STATE_INIT));
  EXPECT_TRUE(SM::is_valid_state(C::STATE_OFFLINE));
  EXPECT_FALSE(SM::is_valid_state(8));
  EXPECT_FALSE(SM::is_valid_state(200));
}

// ---------------------------------------------------------------------------
// 非法目标：超出枚举 / OFFLINE
// ---------------------------------------------------------------------------
TEST(StateMachine, RejectsInvalidTarget) {
  SM sm;
  auto r = sm.request_transition(200, "tester", "");
  EXPECT_FALSE(r.accepted);
  EXPECT_EQ(r.error_code, "INVALID_PARAMS");
  EXPECT_EQ(r.current_state, C::STATE_INIT);
}

TEST(StateMachine, RejectsEnterOfflineViaSet) {
  SM sm;
  go_idle(sm);
  ASSERT_EQ(sm.current_state(), C::STATE_IDLE);
  auto r = sm.request_transition(C::STATE_OFFLINE, "tester", "");
  EXPECT_FALSE(r.accepted);
  EXPECT_EQ(r.error_code, "INVALID_PARAMS");
  EXPECT_EQ(r.current_state, C::STATE_IDLE);  // 未被改动
}

// ---------------------------------------------------------------------------
// INIT 自检门槛
// ---------------------------------------------------------------------------
TEST(StateMachine, InitRejectsBusinessBeforeSelfCheck) {
  SM sm;
  auto r = sm.request_transition(C::STATE_ORDERING, "app", "");
  EXPECT_FALSE(r.accepted);
  EXPECT_EQ(r.error_code, "BUSY");
  EXPECT_EQ(sm.current_state(), C::STATE_INIT);
}

TEST(StateMachine, InitRejectsIdleBeforeSelfCheck) {
  SM sm;
  auto r = sm.request_transition(C::STATE_IDLE, "app", "");
  EXPECT_FALSE(r.accepted);
  EXPECT_EQ(r.error_code, "BUSY");
}

TEST(StateMachine, InitToIdleAfterSelfCheck) {
  SM sm;
  EXPECT_FALSE(sm.self_check_passed());
  sm.heartbeat_seen(SM::DRV_CHASSIS, 100);
  EXPECT_FALSE(sm.self_check_passed());  // bms 还没就绪
  sm.heartbeat_seen(SM::DRV_BMS, 100);
  EXPECT_TRUE(sm.self_check_passed());
  sm.tick(100, 1500, 100 + 15000);
  EXPECT_EQ(sm.current_state(), C::STATE_IDLE);
}

TEST(StateMachine, GpsIsOptionalForSelfCheck) {
  SM sm;
  // 只就绪 chassis + bms（默认关键驱动），gps 不在其中 → 自检应通过
  sm.heartbeat_seen(SM::DRV_CHASSIS, 100);
  sm.heartbeat_seen(SM::DRV_BMS, 100);
  EXPECT_TRUE(sm.self_check_passed());
}

TEST(StateMachine, SelfCheckTimeoutGoesFault) {
  SM sm;
  const int64_t start = 1000;
  const int64_t deadline = start + 5000;
  // 未就绪任何驱动，且未到截止时间 → 仍 INIT
  sm.tick(start + 1000, 1500, deadline);
  EXPECT_EQ(sm.current_state(), C::STATE_INIT);
  // 超过截止时间仍未就绪 → FAULT
  sm.tick(deadline + 1, 1500, deadline);
  EXPECT_EQ(sm.current_state(), C::STATE_FAULT);
}

// ---------------------------------------------------------------------------
// 合法业务转移表
// ---------------------------------------------------------------------------
TEST(StateMachine, OrderFlowTransitions) {
  SM sm;
  go_idle(sm);
  ASSERT_EQ(sm.current_state(), C::STATE_IDLE);

  // IDLE → ORDERING → MAKING → IDLE
  EXPECT_TRUE(sm.request_transition(C::STATE_ORDERING, "app", "user start").accepted);
  EXPECT_EQ(sm.current_state(), C::STATE_ORDERING);

  EXPECT_TRUE(sm.request_transition(C::STATE_MAKING, "app", "paid").accepted);
  EXPECT_EQ(sm.current_state(), C::STATE_MAKING);

  EXPECT_TRUE(sm.request_transition(C::STATE_IDLE, "app", "done").accepted);
  EXPECT_EQ(sm.current_state(), C::STATE_IDLE);
}

TEST(StateMachine, IdleToMakingDirectlyAllowed) {
  SM sm;
  go_idle(sm);
  // 云端 cmd/order 可能直接要求进入制作（略过下单态）
  EXPECT_TRUE(sm.request_transition(C::STATE_MAKING, "app", "cmd/order").accepted);
  EXPECT_EQ(sm.current_state(), C::STATE_MAKING);
}

TEST(StateMachine, RemoteDriveFlow) {
  SM sm;
  go_idle(sm);
  EXPECT_TRUE(sm.request_transition(C::STATE_REMOTE_DRIVE, "cloud", "enter remote").accepted);
  EXPECT_EQ(sm.current_state(), C::STATE_REMOTE_DRIVE);
  EXPECT_TRUE(sm.request_transition(C::STATE_IDLE, "cloud", "exit remote").accepted);
  EXPECT_EQ(sm.current_state(), C::STATE_IDLE);
}

TEST(StateMachine, OtaFlow) {
  SM sm;
  go_idle(sm);
  EXPECT_TRUE(sm.request_transition(C::STATE_OTA, "ota_app", "upgrade").accepted);
  EXPECT_EQ(sm.current_state(), C::STATE_OTA);
  EXPECT_TRUE(sm.request_transition(C::STATE_IDLE, "ota_app", "success").accepted);
  EXPECT_EQ(sm.current_state(), C::STATE_IDLE);
}

TEST(StateMachine, FaultResetToIdle) {
  SM sm;
  go_idle(sm);
  EXPECT_TRUE(sm.request_transition(C::STATE_FAULT, "app", "device error").accepted);
  EXPECT_EQ(sm.current_state(), C::STATE_FAULT);
  // 人工复位 / 自愈
  EXPECT_TRUE(sm.request_transition(C::STATE_IDLE, "ops", "reset").accepted);
  EXPECT_EQ(sm.current_state(), C::STATE_IDLE);
}

TEST(StateMachine, SameStateRequestIsIdempotent) {
  SM sm;
  go_idle(sm);
  auto r = sm.request_transition(C::STATE_IDLE, "app", "noop");
  EXPECT_TRUE(r.accepted);
  EXPECT_EQ(sm.current_state(), C::STATE_IDLE);
}

// ---------------------------------------------------------------------------
// 非法转移裁决（互斥冲突）
// ---------------------------------------------------------------------------
TEST(StateMachine, ForbiddenTransitionsRejectedWithBusy) {
  SM sm;
  go_idle(sm);

  // 制作中禁止切 OTA
  ASSERT_TRUE(sm.request_transition(C::STATE_MAKING, "app", "").accepted);
  auto r1 = sm.request_transition(C::STATE_OTA, "ota_app", "");
  EXPECT_FALSE(r1.accepted);
  EXPECT_EQ(r1.error_code, "BUSY");
  EXPECT_EQ(sm.current_state(), C::STATE_MAKING);

  // 远控中禁止切制作
  ASSERT_TRUE(sm.request_transition(C::STATE_IDLE, "app", "").accepted);
  ASSERT_TRUE(sm.request_transition(C::STATE_REMOTE_DRIVE, "cloud", "").accepted);
  auto r2 = sm.request_transition(C::STATE_MAKING, "app", "");
  EXPECT_FALSE(r2.accepted);
  EXPECT_EQ(r2.error_code, "BUSY");

  // 下单中禁止接新单（同态除外）：模拟 ORDERING → ORDERING 之外的目标
  // 这里验证 ORDERING → OTA 非法
  auto r3 = sm.request_transition(C::STATE_IDLE, "cloud", "").accepted;
  (void)r3;
  ASSERT_TRUE(sm.request_transition(C::STATE_ORDERING, "app", "").accepted);
  auto r4 = sm.request_transition(C::STATE_OTA, "ota_app", "");
  EXPECT_FALSE(r4.accepted);
  EXPECT_EQ(r4.error_code, "BUSY");
}

TEST(StateMachine, CanTransitionToPrecheck) {
  SM sm;
  go_idle(sm);
  EXPECT_TRUE(sm.can_transition_to(C::STATE_ORDERING));
  EXPECT_TRUE(sm.can_transition_to(C::STATE_MAKING));
  EXPECT_TRUE(sm.can_transition_to(C::STATE_IDLE));   // 同态
  EXPECT_TRUE(sm.can_transition_to(C::STATE_FAULT));  // 通用降级
  EXPECT_FALSE(sm.can_transition_to(C::STATE_OFFLINE));
  EXPECT_FALSE(sm.can_transition_to(200));
}

// ---------------------------------------------------------------------------
// 心跳看门狗：关键驱动超时 → 强制 FAULT
// ---------------------------------------------------------------------------
TEST(StateMachine, HeartbeatLossForcesFault) {
  SM sm;
  go_idle(sm, 1000);
  ASSERT_EQ(sm.current_state(), C::STATE_IDLE);

  // 持续刷新心跳 → 保持 IDLE
  sm.tick(1500, 1500, 0);
  EXPECT_EQ(sm.current_state(), C::STATE_IDLE);

  // 停止刷新，超过 timeout → FAULT
  sm.tick(1000 + 1500 + 1, 1500, 0);
  EXPECT_EQ(sm.current_state(), C::STATE_FAULT);
}

TEST(StateMachine, PanicToFaultFromAnyState) {
  SM sm;
  go_idle(sm);
  ASSERT_TRUE(sm.request_transition(C::STATE_ORDERING, "app", "").accepted);
  // 任意非 FAULT 态都允许进 FAULT
  EXPECT_TRUE(sm.request_transition(C::STATE_FAULT, "app", "boom").accepted);
  EXPECT_EQ(sm.current_state(), C::STATE_FAULT);
  // FAULT → FAULT 同态也算放行
  EXPECT_TRUE(sm.request_transition(C::STATE_FAULT, "app", "").accepted);
}

// ---------------------------------------------------------------------------
// 远控会话与运动仲裁（协议 2.2.4 cmd/motion / 架构 §6.9）
// ---------------------------------------------------------------------------
namespace {
// 推到 REMOTE_DRIVE 并登记活动会话
void go_remote(SM & sm, const std::string & sid = "SESS-1", int64_t now = 1000) {
  go_idle(sm, now);
  ASSERT_TRUE(sm.request_transition(C::STATE_REMOTE_DRIVE, "cloud", "enter").accepted);
  sm.remote_enter(sid, now);
}
}  // namespace

TEST(MotionArbiter, RejectsOutsideRemoteDrive) {
  SM sm;
  go_idle(sm);
  EXPECT_EQ(sm.current_state(), C::STATE_IDLE);
  EXPECT_FALSE(sm.admit_motion("SESS-1", 1, 999999, 1000));  // 状态外丢弃
}

TEST(MotionArbiter, RejectsSessionMismatch) {
  SM sm;
  go_remote(sm, "SESS-A");
  EXPECT_FALSE(sm.admit_motion("SESS-B", 1, 999999, 1000));  // 非授权会话
  EXPECT_FALSE(sm.admit_motion("", 1, 999999, 1000));       // 空会话
}

TEST(MotionArbiter, SeqMustBeStrictlyIncreasing) {
  SM sm;
  go_remote(sm, "SESS-1", 1000);
  EXPECT_TRUE(sm.admit_motion("SESS-1", 1, 999999, 1000));
  EXPECT_FALSE(sm.admit_motion("SESS-1", 1, 999999, 1001));  // 重复 seq 丢弃
  EXPECT_FALSE(sm.admit_motion("SESS-1", 0, 999999, 1002));  // 回退丢弃
  EXPECT_TRUE(sm.admit_motion("SESS-1", 5, 999999, 1003));   // 跳号递增仍放行
  EXPECT_FALSE(sm.admit_motion("SESS-1", 4, 999999, 1004));  // 乱序丢弃
}

TEST(MotionArbiter, RejectsExpiredFrame) {
  SM sm;
  go_remote(sm, "SESS-1", 1000);
  // 协议：未过期要求 now < expire_at
  EXPECT_FALSE(sm.admit_motion("SESS-1", 1, 1000, 1000));  // now == expire → 过期
  EXPECT_FALSE(sm.admit_motion("SESS-1", 2, 999, 1000));   // now > expire → 过期
  EXPECT_TRUE(sm.admit_motion("SESS-1", 3, 1001, 1000));   // expire > now → 放行
}

TEST(MotionArbiter, StaleTriggersWatchdogStop) {
  SM sm;
  go_remote(sm, "SESS-1", 1000);
  EXPECT_TRUE(sm.motion_stale(1000 + 500 + 1, 500));   // 进入后无帧 → 超过阈值判过期
  ASSERT_TRUE(sm.admit_motion("SESS-1", 1, 999999, 1500));
  EXPECT_FALSE(sm.motion_stale(1500, 500));             // 刚收到 → 未过期
  EXPECT_FALSE(sm.motion_stale(1500 + 500, 500));       // == 阈值不算过期
  EXPECT_TRUE(sm.motion_stale(1500 + 500 + 1, 500));    // 超过 → 过期，触发停车
}

TEST(MotionArbiter, ExitClearsSessionAndBlocksMotion) {
  SM sm;
  go_remote(sm, "SESS-1");
  ASSERT_TRUE(sm.admit_motion("SESS-1", 1, 999999, 1000));
  sm.remote_exit();
  EXPECT_TRUE(sm.active_session_id().empty());
  EXPECT_FALSE(sm.admit_motion("SESS-1", 2, 999999, 1001));  // 会话已清，后续帧丢弃
}

TEST(MotionArbiter, NewSessionResetsSeqBaseline) {
  SM sm;
  go_remote(sm, "SESS-A", 1000);
  ASSERT_TRUE(sm.admit_motion("SESS-A", 10, 999999, 1000));  // 上一会话 seq=10
  sm.remote_exit();
  ASSERT_TRUE(sm.request_transition(C::STATE_IDLE, "cloud", "exit").accepted);
  // 新会话：seq 基线重置为 0，首帧 seq=1 不受上一会话影响
  ASSERT_TRUE(sm.request_transition(C::STATE_REMOTE_DRIVE, "cloud", "enter2").accepted);
  sm.remote_enter("SESS-B", 2000);
  EXPECT_TRUE(sm.admit_motion("SESS-B", 1, 999999, 2000));
}
