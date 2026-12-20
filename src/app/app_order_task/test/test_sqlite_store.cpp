// =============================================================================
// test_sqlite_store.cpp — SQLite 持久化契约单测（架构 §9.1 / §6.7）
// -----------------------------------------------------------------------------
// 钉住：
//   1. TaskAction 全字段 JSON 序列化/反序列化往返不丢字段
//      （尤其 pickup_code / cabinet_label / assigned_slot / stage 这些易漏字段）
//   2. OrderBook 注入 store 后，账本写入同步落盘
//   3. 崩溃恢复：新 OrderBook 实例 restore_from_store() 后快照与版本号一致
//   4. 墓碑持久化：重启后迟到订单仍被 TOMBSTONED 拦截
// 纯 C++，不拉 ROS 节点；用临时 db 文件，测试前后清理。
// =============================================================================
#include <cstdio>
#include <gtest/gtest.h>

#include "robot_msgs/msg/order_action.hpp"
#include "robot_msgs/msg/order_cancel.hpp"
#include "robot_msgs/msg/order_command.hpp"
#include "robot_msgs/msg/peripheral_result.hpp"
#include "robot_msgs/msg/rfid_diff.hpp"
#include "robot_msgs/msg/rfid_inventory.hpp"
#include "robot_msgs/msg/task_action.hpp"
#include "app_order_task/core/order_book.hpp"
#include "app_order_task/core/sqlite_store.hpp"

using app_order_task::core::OrderBook;
using app_order_task::core::SqliteStore;
using app_order_task::core::TaskRecord;
using TA = robot_msgs::msg::TaskAction;
using PR = robot_msgs::msg::PeripheralResult;

namespace {
const char * kDb = "/tmp/app_order_task_test.db";

void cleanup_db() {
  std::remove(kDb);
  std::remove("/tmp/app_order_task_test.db-wal");
  std::remove("/tmp/app_order_task_test.db-shm");
}

// 构造一个填满所有字段的 TaskAction（用于验证序列化不丢字段）
TA make_full_action(const std::string & id) {
  TA a;
  a.action_id = id;
  a.order_item_id = "oi-" + id;
  a.sku = "sku-" + id;
  a.status = TA::ST_EXECUTING;
  a.requested_qty = 3;
  a.success_qty = 1;
  a.failed_qty = 1;
  a.cancelled_qty = 0;
  a.pending_qty = 1;
  a.unknown_qty = 0;
  a.is_final = false;
  a.unexecuted = false;
  a.pickup_code = "PC123";
  a.cabinet_id = "cab1";
  a.cabinet_label = "A柜";
  a.assigned_slot = "S2";
  a.transaction_id = "tx-001";
  a.progress = 50;
  a.stage = "brewing";
  a.estimated_remaining_sec = 30;
  a.error_code = "";
  return a;
}

void expect_full_action_eq(const TA & a, const std::string & id) {
  EXPECT_EQ(a.action_id, id);
  EXPECT_EQ(a.order_item_id, "oi-" + id);
  EXPECT_EQ(a.sku, "sku-" + id);
  EXPECT_EQ(a.status, TA::ST_EXECUTING);
  EXPECT_EQ(a.requested_qty, 3u);
  EXPECT_EQ(a.success_qty, 1u);
  EXPECT_EQ(a.failed_qty, 1u);
  EXPECT_EQ(a.cancelled_qty, 0u);
  EXPECT_EQ(a.pending_qty, 1u);
  EXPECT_EQ(a.unknown_qty, 0u);
  EXPECT_FALSE(a.is_final);
  EXPECT_FALSE(a.unexecuted);
  EXPECT_EQ(a.pickup_code, "PC123");
  EXPECT_EQ(a.cabinet_id, "cab1");
  EXPECT_EQ(a.cabinet_label, "A柜");
  EXPECT_EQ(a.assigned_slot, "S2");
  EXPECT_EQ(a.transaction_id, "tx-001");
  EXPECT_EQ(a.progress, 50);
  EXPECT_EQ(a.stage, "brewing");
  EXPECT_EQ(a.estimated_remaining_sec, 30);
}

robot_msgs::msg::OrderCommand make_order(const std::string & task_id) {
  robot_msgs::msg::OrderCommand c;
  c.task_id = task_id;
  c.order_id = "o_" + task_id;
  c.pickup_code = "PK99";
  c.expire_at_ms = 0;
  robot_msgs::msg::OrderAction a;
  a.action_id = "a1";
  a.order_item_id = "oi1";
  a.sku = "sku1";
  a.action_type = robot_msgs::msg::OrderAction::ACTION_MAKE;
  a.target = robot_msgs::msg::OrderAction::TARGET_COFFEE_MACHINE;
  a.module_id = "cm1";
  a.params.qty = 2;
  c.actions.push_back(a);
  return c;
}
}  // namespace

// ---- 1. 全字段序列化往返 ----
TEST(SqliteStore, RoundTripAllFields) {
  cleanup_db();
  SqliteStore s;
  ASSERT_TRUE(s.open(kDb));
  ASSERT_TRUE(s.is_open());

  TaskRecord r;
  r.task_id = "t-round";
  r.order_id = "o-round";
  r.pickup_code = "PK0";
  r.tombstoned = false;
  r.event_version = 7;
  r.expire_at_ms = 1234567890;
  r.actions.push_back(make_full_action("a-round"));

  ASSERT_TRUE(s.upsert_task(r));

  TaskRecord out;
  ASSERT_TRUE(s.find_task("t-round", out));
  EXPECT_EQ(out.task_id, "t-round");
  EXPECT_EQ(out.order_id, "o-round");
  EXPECT_EQ(out.pickup_code, "PK0");
  EXPECT_FALSE(out.tombstoned);
  EXPECT_EQ(out.event_version, 7u);
  EXPECT_EQ(out.expire_at_ms, 1234567890);
  ASSERT_EQ(out.actions.size(), 1u);
  expect_full_action_eq(out.actions[0], "a-round");

  s.close();
  cleanup_db();
}

// ---- 2. OrderBook 写入落盘 ----
TEST(SqliteStore, OrderBookPersistsOnWrite) {
  cleanup_db();
  SqliteStore s;
  ASSERT_TRUE(s.open(kDb));

  OrderBook book(&s);
  auto acc = book.record_order(make_order("t-persist"), 1000);
  ASSERT_EQ(acc.outcome, OrderBook::AcceptOutcome::ACCEPTED);

  // 不经 book，直接从 SQLite 读：验证确实落盘了
  TaskRecord out;
  ASSERT_TRUE(s.find_task("t-persist", out));
  EXPECT_EQ(out.event_version, 1u);
  ASSERT_EQ(out.actions.size(), 1u);
  EXPECT_EQ(out.actions[0].status, TA::ST_QUEUED);
  EXPECT_EQ(out.actions[0].requested_qty, 2u);
  EXPECT_EQ(out.actions[0].pending_qty, 2u);

  // apply_result 后版本递增并落盘
  PR res;
  res.action_id = "a1";
  res.status = TA::ST_PRODUCED;
  res.success_qty = 2;
  res.failed_qty = 0;
  auto ar = book.apply_result("t-persist", res);
  EXPECT_TRUE(ar.changed);
  EXPECT_EQ(ar.event_version, 2u);

  TaskRecord out2;
  ASSERT_TRUE(s.find_task("t-persist", out2));
  EXPECT_EQ(out2.event_version, 2u);
  EXPECT_EQ(out2.actions[0].status, TA::ST_PRODUCED);

  s.close();
  cleanup_db();
}

// ---- 3. 崩溃恢复：新实例 restore 后快照一致 ----
TEST(SqliteStore, RestoreAfterCrash) {
  cleanup_db();
  {
    SqliteStore s;
    ASSERT_TRUE(s.open(kDb));
    OrderBook book(&s);
    book.record_order(make_order("t-restore"), 1000);
    PR res; res.action_id = "a1"; res.status = TA::ST_PRODUCED;
    res.success_qty = 2; res.failed_qty = 0;
    book.apply_result("t-restore", res);
    s.close();  // 模拟进程崩溃：db 已落盘
  }

  // 新进程：新 OrderBook + 新 store，打开同一个 db
  SqliteStore s2;
  ASSERT_TRUE(s2.open(kDb));
  OrderBook book2(&s2);
  ASSERT_TRUE(book2.restore_from_store());
  EXPECT_EQ(book2.size(), 1u);

  const TaskRecord * rec = book2.find("t-restore");
  ASSERT_NE(rec, nullptr);
  EXPECT_EQ(rec->event_version, 2u);
  EXPECT_TRUE(book2.is_task_final("t-restore"));  // PRODUCED 是终态
  ASSERT_EQ(rec->actions.size(), 1u);
  EXPECT_EQ(rec->actions[0].status, TA::ST_PRODUCED);
  EXPECT_EQ(rec->actions[0].success_qty, 2u);

  // 恢复后再写：版本继续递增（不重置）
  PR res2; res2.action_id = "a1"; res2.status = TA::ST_PRODUCED;
  res2.success_qty = 2; res2.failed_qty = 0;
  auto ar = book2.apply_result("t-restore", res2);
  EXPECT_FALSE(ar.changed);  // 幂等重复：版本不递增
  EXPECT_EQ(ar.event_version, 2u);

  s2.close();
  cleanup_db();
}

// ---- 4. 墓碑持久化：重启后迟到订单被拦截 ----
TEST(SqliteStore, TombstoneSurvivesRestart) {
  cleanup_db();
  {
    SqliteStore s;
    ASSERT_TRUE(s.open(kDb));
    OrderBook book(&s);
    // 取消先于订单到达 → 记墓碑
    robot_msgs::msg::OrderCancel cancel;
    cancel.task_id = "t-tomb";
    std::vector<robot_msgs::msg::CancelResult> results;
    book.apply_cancel(cancel, results);
    ASSERT_EQ(results.size(), 1u);
    EXPECT_EQ(results[0].result, robot_msgs::msg::CancelResult::RESULT_TOMBSTONED);
    s.close();
  }

  // 新进程恢复
  SqliteStore s2;
  ASSERT_TRUE(s2.open(kDb));
  OrderBook book2(&s2);
  ASSERT_TRUE(book2.restore_from_store());

  // 迟到的订单应被 TOMBSTONED 拒绝
  auto acc = book2.record_order(make_order("t-tomb"), 2000);
  EXPECT_EQ(acc.outcome, OrderBook::AcceptOutcome::TOMBSTONED);
  EXPECT_EQ(book2.size(), 1u);  // 仍落了一条墓碑记录供对账

  s2.close();
  cleanup_db();
}

// ---- 5. 无 store 时降级：纯内存行为不变（回归保护）----
TEST(SqliteStore, NullStoreFallsBackToMemory) {
  OrderBook book;  // nullptr store
  auto acc = book.record_order(make_order("t-mem"), 1000);
  EXPECT_EQ(acc.outcome, OrderBook::AcceptOutcome::ACCEPTED);
  EXPECT_EQ(book.size(), 1u);
  EXPECT_FALSE(book.restore_from_store());  // 无 store → 返回 false 不抛异常
}

// ---- 6. 授权 RFID 标签持久化：重启恢复后标签级裁决仍然生效（阶段二）----
TEST(SqliteStore, AuthorizedTagsPersistAndRestore) {
  cleanup_db();
  {
    SqliteStore s;
    ASSERT_TRUE(s.open(kDb));
    OrderBook book(&s);

    robot_msgs::msg::OrderCommand c;
    c.task_id = "t-rfid";
    c.order_id = "o-rfid";
    robot_msgs::msg::OrderAction a;
    a.action_id = "a1";
    a.action_type = robot_msgs::msg::OrderAction::ACTION_UNLOCK;
    a.target = robot_msgs::msg::OrderAction::TARGET_MERCHANDISE_CABINET;
    a.cabinet_id = "MERCH-01";
    a.params.qty = 1;
    // 含小写与重复项，验证 record_order 归一化去重后落盘
    a.params.authorized_rfid_list = {"RFID_M_001", "rfid_m_002", "RFID_M_001"};
    c.actions.push_back(a);

    ASSERT_EQ(book.record_order(c, 1000).outcome, OrderBook::AcceptOutcome::ACCEPTED);
    s.close();
  }

  // 模拟进程重启：新 store + 新 OrderBook 从同一 db 恢复
  {
    SqliteStore s;
    ASSERT_TRUE(s.open(kDb));
    OrderBook book2(&s);
    ASSERT_TRUE(book2.restore_from_store());

    const TaskRecord * rec = book2.find("t-rfid");
    ASSERT_NE(rec, nullptr);
    auto it = rec->authorized_tags_by_action.find("a1");
    ASSERT_NE(it, rec->authorized_tags_by_action.end());
    ASSERT_EQ(it->second.size(), 2u);
    EXPECT_EQ(it->second[0], "RFID_M_001");
    EXPECT_EQ(it->second[1], "RFID_M_002");

    // 恢复后标签级归因仍可用：外单 FOREIGN 被拿 → UNKNOWN（而非无清单退化粗裁）
    robot_msgs::msg::RfidInventory inv;
    inv.task_id = "t-rfid";
    inv.action_ids = {"a1"};
    inv.action_id = "a1";
    inv.cabinet_id = "MERCH-01";
    inv.is_final = true;
    inv.verification_result = robot_msgs::msg::RfidInventory::VR_MATCH;
    inv.baseline_tags = {"RFID_M_001", "FOREIGN"};
    inv.current_tags = {"RFID_M_001"};
    robot_msgs::msg::RfidDiff d;
    d.rfid_code = "FOREIGN";
    d.status = robot_msgs::msg::RfidDiff::STATUS_TAKEN;
    inv.diff_tags.push_back(d);

    auto rr = book2.apply_rfid_inventory(inv);
    EXPECT_TRUE(rr.found);
    EXPECT_TRUE(rr.changed);
    EXPECT_EQ(book2.find("t-rfid")->actions[0].status, TA::ST_UNKNOWN);
    ASSERT_EQ(rr.alarms.size(), 1u);
    EXPECT_EQ(rr.alarms[0].code, "RFID_UNSTABLE");

    s.close();
  }
  cleanup_db();
}
