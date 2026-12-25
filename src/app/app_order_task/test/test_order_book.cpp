// =============================================================================
// test_order_book.cpp — 订单/任务账本契约单测（架构 §6.1 / §6.7）
// -----------------------------------------------------------------------------
// 钉住：查重幂等、墓碑拦截、过期拒收、取消三态裁决、查询对账、结果应用、
//       event_version 递增、数量恒等式锁存、终态不翻转。纯 C++，不拉 ROS 节点。
// =============================================================================
#include <gtest/gtest.h>

#include "robot_msgs/msg/cancel_result.hpp"
#include "robot_msgs/msg/order_action.hpp"
#include "robot_msgs/msg/order_cancel.hpp"
#include "robot_msgs/msg/order_command.hpp"
#include "robot_msgs/msg/peripheral_result.hpp"
#include "robot_msgs/msg/task_action.hpp"
#include "robot_msgs/msg/task_event.hpp"
#include "app_order_task/core/order_book.hpp"

using OB = app_order_task::core::OrderBook;
using TA = robot_msgs::msg::TaskAction;
using PR = robot_msgs::msg::PeripheralResult;
using CR = robot_msgs::msg::CancelResult;

namespace {
// 构造一个含 1 个咖啡动作、qty=2 的订单
robot_msgs::msg::OrderCommand make_order(const std::string & task_id,
                                         const std::string & action_id = "a1",
                                         uint16_t qty = 2,
                                         int64_t expire = 0) {
  robot_msgs::msg::OrderCommand c;
  c.task_id = task_id;
  c.order_id = "o_" + task_id;
  c.expire_at_ms = expire;
  robot_msgs::msg::OrderAction a;
  a.action_id = action_id;
  a.order_item_id = "oi1";
  a.sku = "sku1";
  a.action_type = robot_msgs::msg::OrderAction::ACTION_MAKE;
  a.target = robot_msgs::msg::OrderAction::TARGET_COFFEE_MACHINE;
  a.module_id = "cm1";
  a.params.qty = qty;
  c.actions.push_back(a);
  return c;
}
PR make_res(const std::string & action_id, uint8_t status, uint32_t success, uint32_t failed) {
  PR r;
  r.action_id = action_id;
  r.status = status;
  r.success_qty = success;
  r.failed_qty = failed;
  return r;
}
}  // namespace

// ---- 受理：新订单 ----
TEST(OrderBook, AcceptNewOrder) {
  OB book;
  auto r = book.record_order(make_order("t1"), 1000);
  EXPECT_EQ(r.outcome, OB::AcceptOutcome::ACCEPTED);
  EXPECT_EQ(r.event_version, 1u);
  auto * rec = book.find("t1");
  ASSERT_NE(rec, nullptr);
  ASSERT_EQ(rec->actions.size(), 1u);
  EXPECT_EQ(rec->actions[0].status, TA::ST_QUEUED);
  EXPECT_EQ(rec->actions[0].requested_qty, 2u);
  EXPECT_EQ(rec->actions[0].pending_qty, 2u);
  EXPECT_EQ(rec->actions[0].success_qty, 0u);
  EXPECT_FALSE(rec->actions[0].is_final);
  EXPECT_TRUE(rec->actions[0].unexecuted);
  EXPECT_FALSE(book.is_task_final("t1"));
}

// ---- 幂等查重 ----
TEST(OrderBook, DuplicateIsIdempotent) {
  OB book;
  book.record_order(make_order("t1"), 1000);
  ASSERT_EQ(book.size(), 1u);
  auto r = book.record_order(make_order("t1"), 2000);
  EXPECT_EQ(r.outcome, OB::AcceptOutcome::DUPLICATE);
  EXPECT_EQ(book.size(), 1u);  // 不重复登记
}

// ---- 墓碑：cancel 先于 order ----
TEST(OrderBook, CancelBeforeOrderTombstones) {
  OB book;
  // 先取消一个不存在的任务 → 记墓碑
  robot_msgs::msg::OrderCancel c;
  c.task_id = "t_future";
  std::vector<CR> results;
  bool existed = book.apply_cancel(c, results);
  EXPECT_FALSE(existed);
  ASSERT_EQ(results.size(), 1u);
  EXPECT_EQ(results[0].result, CR::RESULT_TOMBSTONED);
  EXPECT_TRUE(results[0].unexecuted);
  // 后到的订单被拒绝
  auto r = book.record_order(make_order("t_future"), 1000);
  EXPECT_EQ(r.outcome, OB::AcceptOutcome::TOMBSTONED);
  EXPECT_EQ(r.error_code, "CANCELLED");
}

// ---- 过期拒收 ----
TEST(OrderBook, ExpiredOrderRejected) {
  OB book;
  auto c = make_order("t_exp", "a1", 2, /*expire=*/500);
  auto r = book.record_order(c, /*now=*/1000);  // now > expire
  EXPECT_EQ(r.outcome, OB::AcceptOutcome::EXPIRED);
  EXPECT_EQ(r.error_code, "EXPIRED");
  auto * rec = book.find("t_exp");
  ASSERT_NE(rec, nullptr);
  EXPECT_EQ(rec->actions[0].status, TA::ST_EXPIRED);
  EXPECT_TRUE(rec->actions[0].is_final);
  EXPECT_TRUE(book.is_task_final("t_exp"));  // 过期即终态
}

TEST(OrderBook, NotExpiredAccepted) {
  OB book;
  auto c = make_order("t_ok", "a1", 2, /*expire=*/5000);
  auto r = book.record_order(c, 1000);
  EXPECT_EQ(r.outcome, OB::AcceptOutcome::ACCEPTED);
}

// ---- 查询对账 ----
TEST(OrderBook, QueryFoundAndNotFound) {
  OB book;
  book.record_order(make_order("t1"), 1000);
  robot_msgs::msg::TaskEvent ev;
  EXPECT_TRUE(book.build_event("t1", "q1", ev));
  EXPECT_EQ(ev.task_id, "t1");
  EXPECT_EQ(ev.query_msg_id, "q1");
  EXPECT_EQ(ev.event_version, 1u);
  ASSERT_EQ(ev.actions.size(), 1u);
  // 查不到
  EXPECT_FALSE(book.build_event("nope", "q2", ev));
}

// ---- 取消：未启动 → CANCELLED + unexecuted ----
TEST(OrderBook, CancelQueuedAction) {
  OB book;
  book.record_order(make_order("t1"), 1000);
  robot_msgs::msg::OrderCancel c;
  c.task_id = "t1";
  std::vector<CR> results;
  bool existed = book.apply_cancel(c, results);
  EXPECT_TRUE(existed);
  ASSERT_EQ(results.size(), 1u);
  EXPECT_EQ(results[0].result, CR::RESULT_CANCELLED);
  EXPECT_TRUE(results[0].unexecuted);
  auto * rec = book.find("t1");
  ASSERT_NE(rec, nullptr);
  EXPECT_EQ(rec->actions[0].status, TA::ST_CANCELLED);
  EXPECT_EQ(rec->actions[0].cancelled_qty, 2u);
  EXPECT_EQ(rec->actions[0].pending_qty, 0u);
  EXPECT_TRUE(rec->actions[0].is_final);
  EXPECT_TRUE(book.is_task_final("t1"));  // 全部终态
  EXPECT_EQ(rec->event_version, 2u);      // 取消使版本 +1
}

// ---- 取消：执行中 → TOO_LATE ----
TEST(OrderBook,CancelTooLateWhenExecuting) {
  OB book;
  book.record_order(make_order("t1"), 1000);
  // 推进到 EXECUTING（非终态）
  book.apply_result("t1", make_res("a1", PR::STATUS_EXECUTING, 0, 0));
  robot_msgs::msg::OrderCancel c;
  c.task_id = "t1";
  std::vector<CR> results;
  book.apply_cancel(c, results);
  ASSERT_EQ(results.size(), 1u);
  EXPECT_EQ(results[0].result, CR::RESULT_TOO_LATE);
  EXPECT_FALSE(results[0].unexecuted);
  // 动作状态不被取消翻转
  EXPECT_EQ(book.find("t1")->actions[0].status, TA::ST_EXECUTING);
}

// ---- 取消：指定动作列表 ----
TEST(OrderBook, CancelSpecificActionIds) {
  OB book;
  auto c = make_order("t1", "a1", 2);
  robot_msgs::msg::OrderAction a2;
  a2.action_id = "a2"; a2.params.qty = 1;
  c.actions.push_back(a2);
  book.record_order(c, 1000);

  robot_msgs::msg::OrderCancel cc;
  cc.task_id = "t1";
  cc.action_ids = {"a2"};  // 只取消 a2
  std::vector<CR> results;
  book.apply_cancel(cc, results);
  ASSERT_EQ(results.size(), 1u);
  EXPECT_EQ(results[0].action_id, "a2");
  EXPECT_EQ(results[0].result, CR::RESULT_CANCELLED);
  // a1 仍 QUEUED
  auto * rec = book.find("t1");
  EXPECT_EQ(rec->actions[0].status, TA::ST_QUEUED);   // a1 未动
  EXPECT_EQ(rec->actions[1].status, TA::ST_CANCELLED); // a2 已取消
  EXPECT_FALSE(book.is_task_final("t1"));  // a1 还没终态
}

// ---- 结果应用：状态推进 + 版本递增 + 数量恒等 ----
TEST(OrderBook, ApplyResultProgressesAndIncrementsVersion) {
  OB book;
  book.record_order(make_order("t1", "a1", 2), 1000);
  ASSERT_EQ(book.find("t1")->event_version, 1u);

  auto r1 = book.apply_result("t1", make_res("a1", PR::STATUS_EXECUTING, 0, 0));
  EXPECT_TRUE(r1.changed);
  EXPECT_FALSE(r1.all_final);
  EXPECT_EQ(book.find("t1")->event_version, 2u);
  EXPECT_EQ(book.find("t1")->actions[0].pending_qty, 2u);

  auto r2 = book.apply_result("t1", make_res("a1", PR::STATUS_PRODUCED, 2, 0));
  EXPECT_TRUE(r2.changed);
  EXPECT_TRUE(r2.all_final);
  auto * rec = book.find("t1");
  EXPECT_EQ(rec->event_version, 3u);
  EXPECT_EQ(rec->actions[0].status, TA::ST_PRODUCED);
  EXPECT_EQ(rec->actions[0].success_qty, 2u);
  EXPECT_EQ(rec->actions[0].pending_qty, 0u);
  // 数量恒等式：2 = 2 + 0 + 0 + 0 + 0
  EXPECT_EQ(rec->actions[0].unknown_qty, 0u);
}

// ---- 终态锁存：已 PRODUCED 不接受翻转到 FAILED ----
TEST(OrderBook, FinalStateLatchedNoFlip) {
  OB book;
  book.record_order(make_order("t1"), 1000);
  book.apply_result("t1", make_res("a1", PR::STATUS_PRODUCED, 2, 0));
  auto r = book.apply_result("t1", make_res("a1", PR::STATUS_FAILED, 0, 2));
  EXPECT_FALSE(r.changed);  // 翻转被拒绝
  EXPECT_EQ(book.find("t1")->actions[0].status, TA::ST_PRODUCED);
  EXPECT_EQ(book.find("t1")->actions[0].success_qty, 2u);  // 不回退
}

// ---- 数量恒等式：越权上报 success 被夹取 ----
TEST(OrderBook, QuantityInvariantClampsOverReport) {
  OB book;
  book.record_order(make_order("t1", "a1", 2), 1000);  // requested=2
  // 驱动上报 success=99（越权）
  book.apply_result("t1", make_res("a1", PR::STATUS_PRODUCED, 99, 0));
  auto & a = book.find("t1")->actions[0];
  EXPECT_EQ(a.success_qty, 2u);  // 夹取到 requested
  EXPECT_EQ(a.pending_qty, 0u);
  EXPECT_EQ(a.unknown_qty, 0u);
  // 恒等式成立
  uint32_t sum = a.success_qty + a.failed_qty + a.cancelled_qty + a.pending_qty + a.unknown_qty;
  EXPECT_EQ(sum, a.requested_qty);
}

// ---- apply_result 对未知任务/动作静默忽略 ----
TEST(OrderBook, ApplyResultUnknownIgnored) {
  OB book;
  auto r = book.apply_result("nope", make_res("a1", PR::STATUS_PRODUCED, 1, 0));
  EXPECT_FALSE(r.changed);
  EXPECT_FALSE(r.all_final);
}

// ---- 幂等重复结果：同终态同数量不递增版本 ----
TEST(OrderBook, IdempotentDuplicateResultNoVersionBump) {
  OB book;
  book.record_order(make_order("t1"), 1000);
  book.apply_result("t1", make_res("a1", PR::STATUS_PRODUCED, 2, 0));
  uint32_t v = book.find("t1")->event_version;
  auto r = book.apply_result("t1", make_res("a1", PR::STATUS_PRODUCED, 2, 0));
  EXPECT_FALSE(r.changed);
  EXPECT_EQ(book.find("t1")->event_version, v);
}

// ---- 同终态重复帧携带新的展示进度（如 RFID 先裁决、执行器迟到 100% 帧）时，
//      必须判定为变化并递增版本，否则 Kiosk/云端会一直显示旧进度（“已取餐 60%”）----
TEST(OrderBook, SameTerminalProgressRefreshBumpsVersion) {
  OB book;
  book.record_order(make_order("t1", "a1", 1), 1000);

  PR stale = make_res("a1", PR::STATUS_PICKED_UP, 1, 0);
  stale.progress = 60;
  stale.stage = "unlocked";
  auto r1 = book.apply_result("t1", stale);
  EXPECT_TRUE(r1.changed);
  const uint32_t v1 = book.find("t1")->event_version;
  EXPECT_EQ(book.find("t1")->actions[0].progress, 60);

  PR full = make_res("a1", PR::STATUS_PICKED_UP, 1, 0);
  full.progress = 100;
  full.stage = "picked_up";
  auto r2 = book.apply_result("t1", full);
  EXPECT_TRUE(r2.changed);
  EXPECT_GT(book.find("t1")->event_version, v1);
  const auto & a = book.find("t1")->actions[0];
  EXPECT_EQ(a.progress, 100);
  EXPECT_EQ(a.stage, "picked_up");
  EXPECT_EQ(a.status, TA::ST_PICKED_UP);
  EXPECT_TRUE(a.is_final);
}

// ---- 柜体动作：UNLOCKED/DOOR_CLOSED 非终态且 success 夹 0（协议 §2.2.12，ICE-01 事故回归）----
TEST(OrderBook, CabinetUnlockNotFinalAndSuccessClamped) {
  OB book;
  robot_msgs::msg::OrderCommand c;
  c.task_id = "t_cab";
  c.order_id = "o_cab";
  robot_msgs::msg::OrderAction a;
  a.action_id = "a1";
  a.action_type = robot_msgs::msg::OrderAction::ACTION_UNLOCK;
  a.target = robot_msgs::msg::OrderAction::TARGET_ICE_CREAM_CABINET;
  a.cabinet_id = "ICE-01";
  a.params.qty = 1;
  c.actions.push_back(a);
  book.record_order(c, 1000);

  book.apply_result("t_cab", make_res("a1", PR::STATUS_EXECUTING, 0, 0));
  // 即使执行器/驱动误带 success=1，UNLOCKED 也必须夹 0 且不置终态
  auto r1 = book.apply_result("t_cab", make_res("a1", PR::STATUS_UNLOCKED, 1, 0));
  EXPECT_FALSE(r1.all_final);  // 货未取走，任务不得 DONE
  const auto * act = &book.find("t_cab")->actions[0];
  EXPECT_EQ(act->status, TA::ST_UNLOCKED);
  EXPECT_EQ(act->success_qty, 0u);
  EXPECT_FALSE(act->is_final);
  EXPECT_EQ(act->pending_qty, 1u);

  book.apply_result("t_cab", make_res("a1", PR::STATUS_DOOR_CLOSED, 1, 0));
  act = &book.find("t_cab")->actions[0];
  EXPECT_EQ(act->success_qty, 0u);
  EXPECT_FALSE(act->is_final);
  EXPECT_FALSE(book.is_task_final("t_cab"));

  // 取货核验后 PICKED_UP 才是终态并带实际领取数量
  auto r2 = book.apply_result("t_cab", make_res("a1", PR::STATUS_PICKED_UP, 1, 0));
  EXPECT_TRUE(r2.all_final);
  act = &book.find("t_cab")->actions[0];
  EXPECT_EQ(act->status, TA::ST_PICKED_UP);
  EXPECT_EQ(act->success_qty, 1u);
  EXPECT_TRUE(act->is_final);
  EXPECT_EQ(act->pending_qty, 0u);
}
