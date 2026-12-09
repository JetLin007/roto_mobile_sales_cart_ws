// =============================================================================
// test_action_executor.cpp — SimulatedExecutor 状态推进单测
// -----------------------------------------------------------------------------
// 验证注入时钟的模拟执行器能按协议动作状态序列产出 PeripheralResult，
// 使 order_task 编排闭环在无硬件下可端到端验证。
// =============================================================================
#include <gtest/gtest.h>

#include <string>
#include <vector>

#include "robot_msgs/msg/order_action.hpp"
#include "robot_msgs/msg/peripheral_result.hpp"
#include "app_order_task/core/action_executor.hpp"

using robot_msgs::msg::OrderAction;
using robot_msgs::msg::PeripheralResult;
using app_order_task::core::SimulatedExecutor;

namespace {
OrderAction make_action(const std::string & id, uint8_t type, uint16_t qty = 2) {
  OrderAction a;
  a.action_id = id;
  a.action_type = type;
  a.module_id = "m1";
  a.params.qty = qty;
  return a;
}
}  // namespace

// 咖啡制作：EXECUTING → PRODUCED(success=qty)
TEST(SimulatedExecutor, CoffeeMakeSequence) {
  SimulatedExecutor exec;
  std::vector<PeripheralResult> got;
  exec.start("t1", make_action("a1", OrderAction::ACTION_MAKE, 2), 1000,
             [&](const std::string &, const PeripheralResult & r) { got.push_back(r); });

  exec.tick(1000);  // 触发 offset 0
  ASSERT_EQ(got.size(), 1u);
  EXPECT_EQ(got[0].status, PeripheralResult::STATUS_EXECUTING);
  EXPECT_EQ(got[0].success_qty, 0u);

  exec.tick(1800);  // offset 800 → 1000+800=1800
  ASSERT_EQ(got.size(), 2u);
  EXPECT_EQ(got[1].status, PeripheralResult::STATUS_PRODUCED);
  EXPECT_EQ(got[1].success_qty, 2u);
}

// 柜体开锁：EXECUTING → UNLOCKED → DOOR_CLOSED → PICKED_UP
TEST(SimulatedExecutor, CabinetUnlockSequence) {
  SimulatedExecutor exec;
  std::vector<uint8_t> statuses;
  exec.start("t1", make_action("a1", OrderAction::ACTION_UNLOCK, 1), 0,
             [&](const std::string &, const PeripheralResult & r) {
               statuses.push_back(r.status);
             });
  exec.tick(0);     // EXECUTING
  exec.tick(300);   // UNLOCKED
  exec.tick(800);   // DOOR_CLOSED
  exec.tick(1200);  // PICKED_UP
  ASSERT_EQ(statuses.size(), 4u);
  EXPECT_EQ(statuses[0], PeripheralResult::STATUS_EXECUTING);
  EXPECT_EQ(statuses[1], PeripheralResult::STATUS_UNLOCKED);
  EXPECT_EQ(statuses[2], PeripheralResult::STATUS_DOOR_CLOSED);
  EXPECT_EQ(statuses[3], PeripheralResult::STATUS_PICKED_UP);
}

// 失败注入：立即 FAILED，failed=qty，无成功量
TEST(SimulatedExecutor, FailureInjection) {
  SimulatedExecutor exec({}, {"a1"});
  std::vector<PeripheralResult> got;
  exec.start("t1", make_action("a1", OrderAction::ACTION_MAKE, 2), 1000,
             [&](const std::string &, const PeripheralResult & r) { got.push_back(r); });
  exec.tick(1000);
  ASSERT_EQ(got.size(), 1u);
  EXPECT_EQ(got[0].status, PeripheralResult::STATUS_FAILED);
  EXPECT_EQ(got[0].failed_qty, 2u);
  EXPECT_EQ(got[0].success_qty, 0u);
}

// 取消：移除尚未触发的步骤，已触发的不回退
TEST(SimulatedExecutor, CancelRemovesPendingSteps) {
  SimulatedExecutor exec;
  int fired = 0;
  exec.start("t1", make_action("a1", OrderAction::ACTION_MAKE, 2), 0,
             [&](const std::string &, const PeripheralResult &) { ++fired; });
  exec.tick(0);    // 第 1 步触发
  EXPECT_EQ(fired, 1);
  exec.cancel("t1", "a1");  // 移除第 2 步
  exec.tick(800);  // 不应再触发
  EXPECT_EQ(fired, 1);
}
