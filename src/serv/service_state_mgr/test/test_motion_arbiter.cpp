// =============================================================================
// test_motion_arbiter.cpp — 多源运动指令仲裁契约单测（架构 v1.2 §6.2）
// -----------------------------------------------------------------------------
// 钉住：优先级 ALARM>RC>CLOUD>LOCAL、同源后到覆盖、过期帧失效、
//       无有效帧返回 false（node 据此发停车兜底）。纯 C++，不拉起 ROS。
// =============================================================================
#include <gtest/gtest.h>

#include "service_state_mgr/core/motion_arbiter.hpp"

using MA = service_state_mgr::core::MotionArbiter;

namespace {
MA::Frame make_frame(uint8_t source, float vx, float wz, bool enable,
                     int64_t expire_at_ms, uint32_t seq = 1) {
  MA::Frame f;
  f.source = source;
  f.linear_x = vx;
  f.angular_z = wz;
  f.enable = enable;
  f.seq = seq;
  f.expire_at_ms = expire_at_ms;
  f.msg_id = "m" + std::to_string(seq);
  f.protocol_version = "1.3";
  f.cart_id = "cart-test";
  return f;
}
}  // namespace

// 单源有效 → 选中该源
TEST(MotionArbiter, SingleCloudFrameSelected) {
  MA arb;
  const int64_t now = 10000;
  arb.feed(make_frame(MA::SRC_CLOUD, 0.5f, 0.0f, true, now + 500));
  MA::Frame out;
  ASSERT_TRUE(arb.select(now, out));
  EXPECT_EQ(out.source, MA::SRC_CLOUD);
  EXPECT_FLOAT_EQ(out.linear_x, 0.5f);
  EXPECT_TRUE(out.enable);
}

// 优先级：RC(3) 覆盖 CLOUD(2)，即使 CLOUD 先喂入
TEST(MotionArbiter, RcOverridesCloud) {
  MA arb;
  const int64_t now = 10000;
  arb.feed(make_frame(MA::SRC_CLOUD, 0.5f, 0.0f, true, now + 500, /*seq=*/1));
  arb.feed(make_frame(MA::SRC_RC, -0.7f, 0.0f, true, now + 500, /*seq=*/2));
  MA::Frame out;
  ASSERT_TRUE(arb.select(now, out));
  EXPECT_EQ(out.source, MA::SRC_RC);
  EXPECT_FLOAT_EQ(out.linear_x, -0.7f);
}

// 优先级：ALARM(4) 最高，覆盖 RC
TEST(MotionArbiter, AlarmHighestPriority) {
  MA arb;
  const int64_t now = 10000;
  arb.feed(make_frame(MA::SRC_RC, 1.0f, 0.0f, true, now + 500));
  arb.feed(make_frame(MA::SRC_ALARM, 0.0f, 0.0f, false, now + 500));  // 急停限速
  MA::Frame out;
  ASSERT_TRUE(arb.select(now, out));
  EXPECT_EQ(out.source, MA::SRC_ALARM);
  EXPECT_FALSE(out.enable);
}

// LOCAL(1) 优先级最低：有 CLOUD 时选 CLOUD
TEST(MotionArbiter, CloudOverridesLocal) {
  MA arb;
  const int64_t now = 10000;
  arb.feed(make_frame(MA::SRC_LOCAL, 0.2f, 0.0f, true, now + 500));
  arb.feed(make_frame(MA::SRC_CLOUD, 0.8f, 0.0f, true, now + 500));
  MA::Frame out;
  ASSERT_TRUE(arb.select(now, out));
  EXPECT_EQ(out.source, MA::SRC_CLOUD);
}

// 同源后到覆盖先到
TEST(MotionArbiter, SameSourceLaterWins) {
  MA arb;
  const int64_t now = 10000;
  arb.feed(make_frame(MA::SRC_RC, 0.3f, 0.0f, true, now + 500, /*seq=*/1));
  arb.feed(make_frame(MA::SRC_RC, 1.2f, 0.0f, true, now + 500, /*seq=*/2));
  MA::Frame out;
  ASSERT_TRUE(arb.select(now, out));
  EXPECT_FLOAT_EQ(out.linear_x, 1.2f);
  EXPECT_EQ(out.seq, 2u);
}

// 高优先级源过期 → 降级到次高优先级有效源
TEST(MotionArbiter, ExpiredSourceFallsBack) {
  MA arb;
  const int64_t now = 10000;
  arb.feed(make_frame(MA::SRC_RC, 0.7f, 0.0f, true, now - 1));     // RC 已过期
  arb.feed(make_frame(MA::SRC_CLOUD, 0.4f, 0.0f, true, now + 500));
  MA::Frame out;
  ASSERT_TRUE(arb.select(now, out));
  EXPECT_EQ(out.source, MA::SRC_CLOUD);  // 降级到云端
}

// 所有源都过期 → 无有效帧，返回 false（node 据此发停车）
TEST(MotionArbiter, AllExpiredReturnsFalse) {
  MA arb;
  const int64_t now = 10000;
  arb.feed(make_frame(MA::SRC_RC, 0.7f, 0.0f, true, now - 1));
  arb.feed(make_frame(MA::SRC_CLOUD, 0.4f, 0.0f, true, now - 1));
  MA::Frame out;
  EXPECT_FALSE(arb.select(now, out));
  EXPECT_EQ(arb.active_source(now), MA::SRC_NONE);
}

// clear_source 清除指定源后降级
TEST(MotionArbiter, ClearSourceFallsBack) {
  MA arb;
  const int64_t now = 10000;
  arb.feed(make_frame(MA::SRC_RC, 0.7f, 0.0f, true, now + 500));
  arb.feed(make_frame(MA::SRC_CLOUD, 0.4f, 0.0f, true, now + 500));
  arb.clear_source(MA::SRC_RC);  // 模拟 EXIT_REMOTE 清遥控（实际清云端会话）
  MA::Frame out;
  ASSERT_TRUE(arb.select(now, out));
  EXPECT_EQ(out.source, MA::SRC_CLOUD);
}

// 非法 source 被忽略
TEST(MotionArbiter, IllegalSourceIgnored) {
  MA arb;
  const int64_t now = 10000;
  arb.feed(make_frame(99, 1.0f, 0.0f, true, now + 500));
  MA::Frame out;
  EXPECT_FALSE(arb.select(now, out));
}

// RC 空闲（enable=true 零速）不压制云端远控
TEST(MotionArbiter, RcIdleDoesNotBlockCloud) {
  MA arb;
  const int64_t now = 10000;
  arb.feed(make_frame(MA::SRC_RC, 0.0f, 0.0f, true, now + 500, /*seq=*/2));
  arb.feed(make_frame(MA::SRC_CLOUD, 0.5f, 0.0f, true, now + 500, /*seq=*/3));
  MA::Frame out;
  ASSERT_TRUE(arb.select(now, out));
  EXPECT_EQ(out.source, MA::SRC_CLOUD);
  EXPECT_FLOAT_EQ(out.linear_x, 0.5f);
}

// RC 失联停车帧（comm_lost）不压制云端远控
TEST(MotionArbiter, RcCommLostDoesNotBlockCloud) {
  MA arb;
  const int64_t now = 10000;
  MA::Frame rc = make_frame(MA::SRC_RC, 0.0f, 0.0f, false, now + 500, /*seq=*/2);
  rc.note = "comm_lost";
  arb.feed(rc);
  arb.feed(make_frame(MA::SRC_CLOUD, 0.5f, 0.0f, true, now + 500, /*seq=*/3));
  MA::Frame out;
  ASSERT_TRUE(arb.select(now, out));
  EXPECT_EQ(out.source, MA::SRC_CLOUD);
}

// RC 急停键按下（enable=false + note=estop_pressed）仍压制云端
TEST(MotionArbiter, RcEstopOverridesCloud) {
  MA arb;
  const int64_t now = 10000;
  MA::Frame rc = make_frame(MA::SRC_RC, 0.0f, 0.0f, false, now + 500, /*seq=*/2);
  rc.note = "estop_pressed";
  arb.feed(rc);
  arb.feed(make_frame(MA::SRC_CLOUD, 0.5f, 0.0f, true, now + 500, /*seq=*/3));
  MA::Frame out;
  ASSERT_TRUE(arb.select(now, out));
  EXPECT_EQ(out.source, MA::SRC_RC);
  EXPECT_FALSE(out.enable);
}

// 无云端时，RC 失联帧仍作为兜底停车帧被选中
TEST(MotionArbiter, RcCommLostAloneFallsBackToRcStop) {
  MA arb;
  const int64_t now = 10000;
  MA::Frame rc = make_frame(MA::SRC_RC, 0.0f, 0.0f, false, now + 500, /*seq=*/2);
  rc.note = "comm_lost";
  arb.feed(rc);
  MA::Frame out;
  ASSERT_TRUE(arb.select(now, out));
  EXPECT_EQ(out.source, MA::SRC_RC);
  EXPECT_FALSE(out.enable);
}
