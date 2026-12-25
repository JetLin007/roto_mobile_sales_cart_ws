// =============================================================================
// test_order_book_rfid.cpp — RFID FINAL 事后权威裁决矩阵单测（协议 §2.2.14/§4.7）
// -----------------------------------------------------------------------------
// 钉住：全拿确认、可信少拿、外单/多拿/矛盾挂 UNKNOWN、同柜多动作分别裁决、
//       中间帧不入账、FINAL 重放幂等、未知任务安全、action_ids 降级、无授权
//       清单退化粗裁、CANCELLED 不被翻转、RFID 码归一化。纯 C++，不拉 ROS 节点。
// =============================================================================
#include <gtest/gtest.h>

#include <cstdint>
#include <string>
#include <utility>
#include <vector>

#include "robot_msgs/msg/order_action.hpp"
#include "robot_msgs/msg/order_command.hpp"
#include "robot_msgs/msg/peripheral_result.hpp"
#include "robot_msgs/msg/rfid_diff.hpp"
#include "robot_msgs/msg/rfid_inventory.hpp"
#include "robot_msgs/msg/task_action.hpp"
#include "app_order_task/core/order_book.hpp"

using OB = app_order_task::core::OrderBook;
using TA = robot_msgs::msg::TaskAction;
using RI = robot_msgs::msg::RfidInventory;
using RD = robot_msgs::msg::RfidDiff;
using PR = robot_msgs::msg::PeripheralResult;

namespace {

struct ActSpec {
  std::string action_id;
  uint16_t qty = 1;
  std::vector<std::string> tags;
};

std::vector<ActSpec> one_action(std::string id, uint16_t qty,
                                 std::vector<std::string> tags) {
  std::vector<ActSpec> v;
  ActSpec s;
  s.action_id = std::move(id);
  s.qty = qty;
  s.tags = std::move(tags);
  v.push_back(std::move(s));
  return v;
}

robot_msgs::msg::OrderCommand make_order(const std::string & task_id,
                                         const std::vector<ActSpec> & acts) {
  robot_msgs::msg::OrderCommand c;
  c.task_id = task_id;
  c.order_id = "o_" + task_id;
  for (const auto & spec : acts) {
    robot_msgs::msg::OrderAction a;
    a.action_id = spec.action_id;
    a.order_item_id = "oi_" + spec.action_id;
    a.sku = "sku_" + spec.action_id;
    a.action_type = robot_msgs::msg::OrderAction::ACTION_UNLOCK;
    a.target = robot_msgs::msg::OrderAction::TARGET_MERCHANDISE_CABINET;
    a.cabinet_id = "MERCH-01";
    a.params.qty = spec.qty;
    a.params.authorized_rfid_list = spec.tags;
    c.actions.push_back(a);
  }
  return c;
}

struct DiffSpec {
  std::string code;
  uint8_t status;
};

RI make_inv(const std::string & task_id,
            std::vector<std::string> action_ids,
            std::string action_id,
            std::vector<std::string> baseline,
            std::vector<std::string> current,
            std::vector<DiffSpec> diffs,
            uint8_t verdict,
            bool is_final = true) {
  RI m;
  m.task_id = task_id;
  m.action_ids = std::move(action_ids);
  m.action_id = std::move(action_id);
  m.transaction_id = "TXN-001";
  m.cabinet_id = "MERCH-01";
  m.baseline_tags = std::move(baseline);
  m.current_tags = std::move(current);
  for (const auto & d : diffs) {
    RD rd;
    rd.rfid_code = d.code;
    rd.status = d.status;
    m.diff_tags.push_back(rd);
  }
  m.verification_result = verdict;
  m.is_final = is_final;
  return m;
}

const TA * find_action(const OB & book, const std::string & task_id,
                       const std::string & action_id) {
  const auto * rec = book.find(task_id);
  if (rec == nullptr) return nullptr;
  for (const auto & a : rec->actions) {
    if (a.action_id == action_id) return &a;
  }
  return nullptr;
}

DiffSpec taken(std::string code) { return DiffSpec{std::move(code), RD::STATUS_TAKEN}; }
DiffSpec added(std::string code) { return DiffSpec{std::move(code), RD::STATUS_ADDED}; }

PR make_pr(const std::string & action_id, uint8_t status, uint32_t success = 0) {
  PR r;
  r.action_id = action_id;
  r.status = status;
  r.success_qty = success;
  return r;
}

}  // namespace

// ---- 1. 授权标签全部取走 + MATCH → PICKED_UP 全量成功 ----
TEST(OrderBookRfid, FullAuthorizedPickupConfirmsPickedUp) {
  OB book;
  book.record_order(
      make_order("t1", one_action("a1", 2, {"RFID_M_001", "RFID_M_002"})), 1000);

  RI inv = make_inv("t1", {"a1"}, "a1",
                    {"RFID_M_001", "RFID_M_002"}, {},
                    {taken("RFID_M_001"), taken("RFID_M_002")}, RI::VR_MATCH);
  auto r = book.apply_rfid_inventory(inv);
  EXPECT_TRUE(r.found);
  EXPECT_TRUE(r.changed);
  EXPECT_TRUE(r.all_final);
  EXPECT_EQ(r.target_actions, 1u);
  EXPECT_EQ(r.event_version, 2u);  // 受理 v1 → 裁决 v2

  const TA * a = find_action(book, "t1", "a1");
  ASSERT_NE(a, nullptr);
  EXPECT_EQ(a->status, TA::ST_PICKED_UP);
  EXPECT_TRUE(a->is_final);
  EXPECT_FALSE(a->unexecuted);
  EXPECT_EQ(a->success_qty, 2u);
  EXPECT_EQ(a->failed_qty, 0u);
  EXPECT_EQ(a->cancelled_qty, 0u);
  EXPECT_EQ(a->pending_qty, 0u);
  EXPECT_EQ(a->unknown_qty, 0u);
  EXPECT_TRUE(a->error_code.empty());
  // 权威取货终裁即使在此前没有进度帧（初始 -1=null）时，也应收敛到 100%
  EXPECT_EQ(a->progress, 100);
  EXPECT_EQ(a->stage, "picked_up");
}

// ---- 2. 干净帧但少拿一件 → FAILED + PICKUP_UNVERIFIED，success=1/failed=1 ----
TEST(OrderBookRfid, TrustedShortPickMarksFailedUnverified) {
  OB book;
  book.record_order(
      make_order("t1", one_action("a1", 2, {"RFID_M_001", "RFID_M_002"})), 1000);

  RI inv = make_inv("t1", {"a1"}, "a1",
                    {"RFID_M_001", "RFID_M_002"}, {"RFID_M_002"},
                    {taken("RFID_M_001")}, RI::VR_PARTIAL_MATCH);
  auto r = book.apply_rfid_inventory(inv);
  EXPECT_TRUE(r.changed);
  EXPECT_TRUE(r.all_final);

  const TA * a = find_action(book, "t1", "a1");
  ASSERT_NE(a, nullptr);
  EXPECT_EQ(a->status, TA::ST_FAILED);
  EXPECT_EQ(a->success_qty, 1u);
  EXPECT_EQ(a->failed_qty, 1u);
  EXPECT_EQ(a->pending_qty, 0u);
  EXPECT_EQ(a->unknown_qty, 0u);
  EXPECT_EQ(a->error_code, "PICKUP_UNVERIFIED");
}

// ---- 3. 取走外单标签 → UNKNOWN + RFID_UNSTABLE，已取授权件计 success ----
TEST(OrderBookRfid, ForeignTakenMarksUnknownUnstable) {
  OB book;
  book.record_order(
      make_order("t1", one_action("a1", 2, {"RFID_M_001", "RFID_M_002"})), 1000);

  // M_003 不在任何授权清单中却被取走；M_002 仍在柜
  RI inv = make_inv("t1", {"a1"}, "a1",
                    {"RFID_M_001", "RFID_M_002", "RFID_M_003"}, {"RFID_M_002"},
                    {taken("RFID_M_001"), taken("RFID_M_003")}, RI::VR_MISMATCH);
  auto r = book.apply_rfid_inventory(inv);
  EXPECT_TRUE(r.changed);

  const TA * a = find_action(book, "t1", "a1");
  ASSERT_NE(a, nullptr);
  EXPECT_EQ(a->status, TA::ST_UNKNOWN);
  EXPECT_EQ(a->success_qty, 1u);  // 可归因的授权已取件
  EXPECT_EQ(a->failed_qty, 0u);
  EXPECT_EQ(a->unknown_qty, 1u);  // 残量挂未知
  EXPECT_EQ(a->pending_qty, 0u);
  EXPECT_EQ(a->error_code, "RFID_UNSTABLE");
}

// ---- 4. 出现 ADDED 多拿/混入 → UNKNOWN + RFID_UNSTABLE ----
TEST(OrderBookRfid, AddedTagMarksUnknownUnstable) {
  OB book;
  book.record_order(
      make_order("t1", one_action("a1", 2, {"RFID_M_001", "RFID_M_002"})), 1000);

  RI inv = make_inv("t1", {"a1"}, "a1",
                    {"RFID_M_001", "RFID_M_002"},
                    {"RFID_M_001", "RFID_M_002", "RFID_X_999"},
                    {added("RFID_X_999")}, RI::VR_MISMATCH);
  auto r = book.apply_rfid_inventory(inv);
  EXPECT_TRUE(r.changed);

  const TA * a = find_action(book, "t1", "a1");
  ASSERT_NE(a, nullptr);
  EXPECT_EQ(a->status, TA::ST_UNKNOWN);
  EXPECT_EQ(a->success_qty, 0u);
  EXPECT_EQ(a->unknown_qty, 2u);
  EXPECT_EQ(a->error_code, "RFID_UNSTABLE");
}

// ---- 5. 同柜两动作：按各自授权标签分别 PICKED_UP / FAILED，版本只 +1 ----
TEST(OrderBookRfid, SameCabinetTwoActionsAdjudicatedSeparately) {
  OB book;
  std::vector<ActSpec> acts;
  acts.push_back({"a1", 1, {"RFID_M_001"}});
  acts.push_back({"a2", 1, {"RFID_M_002"}});
  book.record_order(make_order("t1", acts), 1000);

  RI inv = make_inv("t1", {"a1", "a2"}, "a1",
                    {"RFID_M_001", "RFID_M_002"}, {"RFID_M_002"},
                    {taken("RFID_M_001")}, RI::VR_PARTIAL_MATCH);
  auto r = book.apply_rfid_inventory(inv);
  EXPECT_TRUE(r.changed);
  EXPECT_TRUE(r.all_final);
  EXPECT_EQ(r.target_actions, 2u);
  EXPECT_EQ(r.event_version, 2u);  // 同一帧只递增一次版本

  const TA * a1 = find_action(book, "t1", "a1");
  const TA * a2 = find_action(book, "t1", "a2");
  ASSERT_NE(a1, nullptr);
  ASSERT_NE(a2, nullptr);
  EXPECT_EQ(a1->status, TA::ST_PICKED_UP);
  EXPECT_EQ(a1->success_qty, 1u);
  EXPECT_EQ(a1->error_code, "");
  EXPECT_EQ(a2->status, TA::ST_FAILED);
  EXPECT_EQ(a2->success_qty, 0u);
  EXPECT_EQ(a2->failed_qty, 1u);
  EXPECT_EQ(a2->error_code, "PICKUP_UNVERIFIED");
}

// ---- 6. 集合干净但 verdict=MISMATCH（云端/驱动判定可疑）→ UNKNOWN ----
TEST(OrderBookRfid, VerdictMismatchForcesUnknown) {
  OB book;
  book.record_order(make_order("t1", one_action("a1", 1, {"RFID_M_001"})), 1000);

  RI inv = make_inv("t1", {"a1"}, "a1",
                    {"RFID_M_001"}, {}, {taken("RFID_M_001")}, RI::VR_MISMATCH);
  auto r = book.apply_rfid_inventory(inv);
  EXPECT_TRUE(r.changed);

  const TA * a = find_action(book, "t1", "a1");
  ASSERT_NE(a, nullptr);
  EXPECT_EQ(a->status, TA::ST_UNKNOWN);
  EXPECT_EQ(a->error_code, "RFID_UNSTABLE");
}

// ---- 7. is_final=false 中间帧：不动账本 ----
TEST(OrderBookRfid, IntermediateFrameIgnored) {
  OB book;
  book.record_order(make_order("t1", one_action("a1", 1, {"RFID_M_001"})), 1000);

  RI inv = make_inv("t1", {"a1"}, "a1",
                    {"RFID_M_001"}, {}, {taken("RFID_M_001")}, RI::VR_MATCH,
                    /*is_final=*/false);
  auto r = book.apply_rfid_inventory(inv);
  EXPECT_FALSE(r.changed);
  EXPECT_EQ(r.event_version, 0u);  // 提前返回，未读取版本

  const TA * a = find_action(book, "t1", "a1");
  ASSERT_NE(a, nullptr);
  EXPECT_EQ(a->status, TA::ST_QUEUED);
  EXPECT_FALSE(a->is_final);
  EXPECT_EQ(book.find("t1")->event_version, 1u);
}

// ---- 8. 同一 FINAL 重放：第二次 changed=false 且版本不增（幂等）----
TEST(OrderBookRfid, DuplicateFinalIsIdempotent) {
  OB book;
  book.record_order(make_order("t1", one_action("a1", 1, {"RFID_M_001"})), 1000);

  RI inv = make_inv("t1", {"a1"}, "a1",
                    {"RFID_M_001"}, {}, {taken("RFID_M_001")}, RI::VR_MATCH);
  auto r1 = book.apply_rfid_inventory(inv);
  ASSERT_TRUE(r1.changed);
  ASSERT_EQ(r1.event_version, 2u);

  auto r2 = book.apply_rfid_inventory(inv);
  EXPECT_TRUE(r2.found);
  EXPECT_FALSE(r2.changed);
  EXPECT_EQ(r2.event_version, 2u);
  const TA * a = find_action(book, "t1", "a1");
  ASSERT_NE(a, nullptr);
  EXPECT_EQ(a->status, TA::ST_PICKED_UP);
  EXPECT_EQ(a->success_qty, 1u);
}

// ---- 9. 未知 task：found=false 且安全返回 ----
TEST(OrderBookRfid, UnknownTaskSafe) {
  OB book;
  RI inv = make_inv("ghost", {"a1"}, "a1",
                    {"RFID_M_001"}, {}, {taken("RFID_M_001")}, RI::VR_MATCH);
  auto r = book.apply_rfid_inventory(inv);
  EXPECT_FALSE(r.found);
  EXPECT_FALSE(r.changed);
  EXPECT_EQ(r.target_actions, 0u);
}

// ---- 10. action_ids 为空时降级使用 action_id ----
TEST(OrderBookRfid, EmptyActionIdsFallsBackToActionId) {
  OB book;
  book.record_order(make_order("t1", one_action("ACT-002", 1, {"RFID_M_001"})), 1000);

  RI inv = make_inv("t1", /*action_ids=*/{}, "ACT-002",
                    {"RFID_M_001"}, {}, {taken("RFID_M_001")}, RI::VR_MATCH);
  auto r = book.apply_rfid_inventory(inv);
  EXPECT_TRUE(r.changed);
  EXPECT_EQ(r.target_actions, 1u);
  const TA * a = find_action(book, "t1", "ACT-002");
  ASSERT_NE(a, nullptr);
  EXPECT_EQ(a->status, TA::ST_PICKED_UP);
}

// ---- 11. baseline/current/diff 自相矛盾 → UNKNOWN ----
TEST(OrderBookRfid, InconsistentDiffMarksUnknown) {
  OB book;
  book.record_order(make_order("t1", one_action("a1", 1, {"RFID_M_001"})), 1000);

  // 客观集合差是 M_001 消失；diff 却声称 M_002 被取走（且 M_002 仍在 current）
  RI inv = make_inv("t1", {"a1"}, "a1",
                    {"RFID_M_001", "RFID_M_002"}, {"RFID_M_002"},
                    {taken("RFID_M_002")}, RI::VR_PARTIAL_MATCH);
  auto r = book.apply_rfid_inventory(inv);
  EXPECT_TRUE(r.changed);

  const TA * a = find_action(book, "t1", "a1");
  ASSERT_NE(a, nullptr);
  EXPECT_EQ(a->status, TA::ST_UNKNOWN);
  EXPECT_EQ(a->error_code, "RFID_UNSTABLE");
}

// ---- 12. action_ids 与 action_id 全空：匹配 0 动作，不变化不崩溃 ----
TEST(OrderBookRfid, NoTargetNoChange) {
  OB book;
  book.record_order(make_order("t1", one_action("a1", 1, {"RFID_M_001"})), 1000);

  RI inv = make_inv("t1", {}, "",
                    {"RFID_M_001"}, {}, {taken("RFID_M_001")}, RI::VR_MATCH);
  auto r = book.apply_rfid_inventory(inv);
  EXPECT_TRUE(r.found);
  EXPECT_FALSE(r.changed);
  EXPECT_EQ(r.target_actions, 0u);
  EXPECT_EQ(find_action(book, "t1", "a1")->status, TA::ST_QUEUED);
}

// ---- 13a. 无授权清单 + MATCH（仿真/mock 单）→ 按 verdict 全量 PICKED_UP ----
TEST(OrderBookRfid, NoAuthorizedTagsMatchDegradesToPickedUp) {
  OB book;
  book.record_order(make_order("t1", one_action("a1", 2, {})), 1000);

  RI inv = make_inv("t1", {"a1"}, "a1",
                    {"E2000017000", "E2000017001"}, {"E2000017000"},
                    {taken("E2000017001")}, RI::VR_MATCH);
  auto r = book.apply_rfid_inventory(inv);
  EXPECT_TRUE(r.changed);
  const TA * a = find_action(book, "t1", "a1");
  ASSERT_NE(a, nullptr);
  EXPECT_EQ(a->status, TA::ST_PICKED_UP);
  EXPECT_EQ(a->success_qty, 2u);
}

// ---- 13b. 无授权清单 + PARTIAL → 保守 UNKNOWN，不虚报成功 ----
TEST(OrderBookRfid, NoAuthorizedTagsPartialDegradesToUnknown) {
  OB book;
  book.record_order(make_order("t1", one_action("a1", 2, {})), 1000);

  RI inv = make_inv("t1", {"a1"}, "a1",
                    {"E2000017000", "E2000017001"}, {"E2000017000"},
                    {taken("E2000017001")}, RI::VR_PARTIAL_MATCH);
  auto r = book.apply_rfid_inventory(inv);
  EXPECT_TRUE(r.changed);
  const TA * a = find_action(book, "t1", "a1");
  ASSERT_NE(a, nullptr);
  EXPECT_EQ(a->status, TA::ST_UNKNOWN);
  EXPECT_EQ(a->success_qty, 0u);
  EXPECT_EQ(a->unknown_qty, 2u);
  EXPECT_EQ(a->error_code, "RFID_UNSTABLE");
}

// ---- 14. 已 CANCELLED 的动作不被 RFID 权威帧翻转 ----
TEST(OrderBookRfid, CancelledActionNotOverriddenByRfid) {
  OB book;
  book.record_order(make_order("t1", one_action("a1", 1, {"RFID_M_001"})), 1000);

  robot_msgs::msg::OrderCancel cancel;
  cancel.task_id = "t1";  // action_ids 空 = 取消全部 QUEUED 动作
  std::vector<robot_msgs::msg::CancelResult> results;
  ASSERT_TRUE(book.apply_cancel(cancel, results));
  ASSERT_EQ(find_action(book, "t1", "a1")->status, TA::ST_CANCELLED);
  const uint32_t version_after_cancel = book.find("t1")->event_version;

  RI inv = make_inv("t1", {"a1"}, "a1",
                    {"RFID_M_001"}, {}, {taken("RFID_M_001")}, RI::VR_MATCH);
  auto r = book.apply_rfid_inventory(inv);
  EXPECT_FALSE(r.changed);
  EXPECT_EQ(r.target_actions, 1u);  // 匹配到但跳过
  const TA * a = find_action(book, "t1", "a1");
  ASSERT_NE(a, nullptr);
  EXPECT_EQ(a->status, TA::ST_CANCELLED);
  EXPECT_EQ(a->error_code, "CANCELLED");
  EXPECT_EQ(book.find("t1")->event_version, version_after_cancel);
}

// ---- 15. 授权码小写/带分隔符时归一化后仍能匹配盘存 EPC ----
TEST(OrderBookRfid, TagNormalizationMatchesCaseAndSeparators) {
  OB book;
  // 订单侧小写下划线；盘存侧大写（同串仅大小写差异）
  book.record_order(
      make_order("t1", one_action("a1", 1, {"rfid_m_001"})), 1000);

  RI inv = make_inv("t1", {"a1"}, "a1",
                    {"RFID_M_001"}, {}, {taken("RFID_M_001")}, RI::VR_MATCH);
  auto r = book.apply_rfid_inventory(inv);
  EXPECT_TRUE(r.changed);
  EXPECT_EQ(find_action(book, "t1", "a1")->status, TA::ST_PICKED_UP);
}

// =============================================================================
// 阶段二：RFID 软门控（FINAL 前执行器乐观终态不结算）+ 超时兜底 + 告警描述
// =============================================================================

// ---- 16. 门控动作：UNLOCKED/DOOR_CLOSED/PICKED_UP 回流只刷进度，不置终态/数量 ----
TEST(OrderBookRfid, GateHoldsOptimisticFinalUntilRfid) {
  OB book;
  book.record_order(
      make_order("tg", one_action("a1", 1, {"RFID_M_001"})), 1000);
  ASSERT_TRUE(book.enable_rfid_gate("tg", {"a1"}));

  // 模拟执行器 300ms 的 UNLOCKED 回流（旧逻辑此处已 is_final=true success=1）
  PR unlock_pr = make_pr("a1", PR::STATUS_UNLOCKED, 1);
  unlock_pr.progress = 60;
  unlock_pr.stage = "unlocked";
  auto r1 = book.apply_result("tg", unlock_pr);
  EXPECT_FALSE(r1.all_final);
  const TA * a = find_action(book, "tg", "a1");
  ASSERT_NE(a, nullptr);
  EXPECT_EQ(a->status, TA::ST_UNLOCKED);
  EXPECT_FALSE(a->is_final);
  EXPECT_EQ(a->success_qty, 0u);
  EXPECT_EQ(a->pending_qty, 1u);
  EXPECT_EQ(a->progress, 60);
  EXPECT_EQ(a->stage, "unlocked");

  // 800ms DOOR_CLOSED 同样不得结算
  PR close_pr = make_pr("a1", PR::STATUS_DOOR_CLOSED, 1);
  close_pr.progress = 80;
  close_pr.stage = "door_closed";
  book.apply_result("tg", close_pr);
  a = find_action(book, "tg", "a1");
  EXPECT_EQ(a->status, TA::ST_DOOR_CLOSED);
  EXPECT_FALSE(a->is_final);
  EXPECT_EQ(a->success_qty, 0u);

  // RFID FINAL 全拿 → 权威结算 PICKED_UP；展示字段必须同步收敛到 100%/picked_up，
  // 不得停留在 UNLOCKED 的 60%（Kiosk 时间线“已取餐 60%”事故回归）。
  RI inv = make_inv("tg", {"a1"}, "a1",
                    {"RFID_M_001"}, {}, {taken("RFID_M_001")}, RI::VR_MATCH);
  auto rr = book.apply_rfid_inventory(inv);
  EXPECT_TRUE(rr.changed);
  EXPECT_TRUE(rr.all_final);
  EXPECT_TRUE(rr.alarms.empty());
  a = find_action(book, "tg", "a1");
  EXPECT_EQ(a->status, TA::ST_PICKED_UP);
  EXPECT_TRUE(a->is_final);
  EXPECT_EQ(a->success_qty, 1u);
  EXPECT_EQ(a->pending_qty, 0u);
  EXPECT_EQ(a->progress, 100);
  EXPECT_EQ(a->stage, "picked_up");

  // 执行器迟到的同态 PICKED_UP(100%) 帧：字段已一致，幂等不递增版本
  const uint32_t v_after_rfid = rr.event_version;
  PR pickup_pr = make_pr("a1", PR::STATUS_PICKED_UP, 1);
  pickup_pr.progress = 100;
  pickup_pr.stage = "picked_up";
  auto r2 = book.apply_result("tg", pickup_pr);
  EXPECT_FALSE(r2.changed);
  EXPECT_EQ(book.find("tg")->event_version, v_after_rfid);
}

// ---- 17. FINAL 超时：未终结门控动作 → UNKNOWN/RFID_UNSTABLE + 告警，且幂等 ----
TEST(OrderBookRfid, GateTimeoutSettlesUnknownWithAlarm) {
  OB book;
  book.record_order(
      make_order("tt", one_action("a1", 2, {"T1", "T2"})), 1000);
  ASSERT_TRUE(book.enable_rfid_gate("tt", {"a1"}));
  book.apply_result("tt", make_pr("a1", PR::STATUS_UNLOCKED, 2));

  auto tr = book.apply_rfid_gate_timeout("tt");
  EXPECT_TRUE(tr.found);
  EXPECT_TRUE(tr.changed);
  EXPECT_TRUE(tr.all_final);
  ASSERT_EQ(tr.alarms.size(), 1u);
  EXPECT_EQ(tr.alarms[0].action_id, "a1");
  EXPECT_EQ(tr.alarms[0].code, "RFID_UNSTABLE");
  EXPECT_EQ(tr.alarms[0].level, 2);

  const TA * a = find_action(book, "tt", "a1");
  ASSERT_NE(a, nullptr);
  EXPECT_EQ(a->status, TA::ST_UNKNOWN);
  EXPECT_TRUE(a->is_final);
  EXPECT_EQ(a->unknown_qty, 2u);
  EXPECT_EQ(a->pending_qty, 0u);
  EXPECT_EQ(a->error_code, "RFID_UNSTABLE");

  // 再次超时：已终态 → 无变化无告警（定时器重复触发/并发安全）
  auto tr2 = book.apply_rfid_gate_timeout("tt");
  EXPECT_FALSE(tr2.changed);
  EXPECT_TRUE(tr2.alarms.empty());
}

// ---- 18. 超时只作用于门控动作；非门控动作保持原状 ----
TEST(OrderBookRfid, GateTimeoutOnlyTouchesGatedActions) {
  OB book;
  auto cmd = make_order("tm", one_action("g1", 1, {"T1"}));
  robot_msgs::msg::OrderAction other;
  other.action_id = "n1";
  other.action_type = robot_msgs::msg::OrderAction::ACTION_MAKE;
  other.target = robot_msgs::msg::OrderAction::TARGET_COFFEE_MACHINE;
  other.params.qty = 1;
  cmd.actions.push_back(other);
  book.record_order(cmd, 1000);
  ASSERT_TRUE(book.enable_rfid_gate("tm", {"g1"}));

  auto tr = book.apply_rfid_gate_timeout("tm");
  EXPECT_TRUE(tr.changed);
  EXPECT_FALSE(tr.all_final);  // n1 仍 QUEUED 非终态
  EXPECT_EQ(find_action(book, "tm", "g1")->status, TA::ST_UNKNOWN);
  const TA * n = find_action(book, "tm", "n1");
  ASSERT_NE(n, nullptr);
  EXPECT_EQ(n->status, TA::ST_QUEUED);
  EXPECT_FALSE(n->is_final);
}

// ---- 19. enable_rfid_gate 未知任务返回 false ----
TEST(OrderBookRfid, EnableGateUnknownTaskReturnsFalse) {
  OB book;
  EXPECT_FALSE(book.enable_rfid_gate("ghost", {"a1"}));
}

// ---- 20. 结算告警：外单 → RFID_UNSTABLE；可信少拿 → PICKUP_UNVERIFIED(WARN) ----
TEST(OrderBookRfid, SettlementAlarmsCarriedInResult) {
  // 外单被拿：授权 T1，baseline {T1,FOREIGN}，current {T1}，消失 FOREIGN
  {
    OB book;
    book.record_order(
        make_order("ta", one_action("a1", 1, {"T1"})), 1000);
    RI inv = make_inv("ta", {"a1"}, "a1",
                      {"T1", "FOREIGN"}, {"T1"}, {taken("FOREIGN")}, RI::VR_MATCH);
    auto r = book.apply_rfid_inventory(inv);
    ASSERT_EQ(r.alarms.size(), 1u);
    EXPECT_EQ(r.alarms[0].code, "RFID_UNSTABLE");
    EXPECT_EQ(r.alarms[0].level, 2);
    EXPECT_NE(r.alarms[0].message.find("外单"), std::string::npos);
    // 重放：changed=false 且不重复产生告警
    auto r2 = book.apply_rfid_inventory(inv);
    EXPECT_FALSE(r2.changed);
    EXPECT_TRUE(r2.alarms.empty());
  }
  // 可信少拿：授权 {T1,T2}，只取 T1（T2 仍在柜）
  {
    OB book;
    book.record_order(
        make_order("tb", one_action("a1", 2, {"T1", "T2"})), 1000);
    RI inv = make_inv("tb", {"a1"}, "a1",
                      {"T1", "T2"}, {"T2"}, {taken("T1")}, RI::VR_MATCH);
    auto r = book.apply_rfid_inventory(inv);
    ASSERT_EQ(r.alarms.size(), 1u);
    EXPECT_EQ(r.alarms[0].code, "PICKUP_UNVERIFIED");
    EXPECT_EQ(r.alarms[0].level, 1);
    EXPECT_EQ(find_action(book, "tb", "a1")->status, TA::ST_FAILED);
  }
}
