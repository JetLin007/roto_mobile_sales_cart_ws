// =============================================================================
// action_executor.cpp — SimulatedExecutor 实现（注入时钟，无硬件可端到端验证）
// -----------------------------------------------------------------------------
// 真实硬件执行器（PeripheralCmd 服务客户端）待 driver_rs485_dev 就绪后实现：
// 同样实现 IActionExecutor，start() 内调用 PeripheralCmd 服务，把返回的
// PeripheralResult 经 on_result 回调喂回 node → order_book。编排逻辑不变。
// =============================================================================
#include "app_order_task/core/action_executor.hpp"

#include <algorithm>

namespace app_order_task {
namespace core {

using PR = robot_msgs::msg::PeripheralResult;
using OA = robot_msgs::msg::OrderAction;

SimulatedExecutor::SimulatedExecutor() = default;

SimulatedExecutor::SimulatedExecutor(Timing t, std::vector<std::string> fail_action_ids)
    : timing_(t), fail_ids_(std::move(fail_action_ids)) {}

SimulatedExecutor::SimulatedExecutor(Timing t, std::vector<std::string> fail_action_ids,
                                    bool fail_all, double fail_random_prob)
    : timing_(t), fail_ids_(std::move(fail_action_ids)),
      fail_all_(fail_all), fail_random_prob_(std::clamp(fail_random_prob, 0.0, 1.0)) {}

// 构造一个 PeripheralResult 中间态/终态
static PR make_result(const std::string & action_id, const std::string & module_id,
                      uint8_t status, uint32_t success, uint32_t failed,
                      const std::string & stage = "", int32_t progress = -1,
                      const std::string & err = "") {
  PR r;
  r.action_id = action_id;
  r.module_id = module_id;
  r.status = status;
  r.success_qty = success;
  r.failed_qty = failed;
  r.stage = stage;
  r.progress = progress;
  r.error_code = err;
  return r;
}

void SimulatedExecutor::start(const std::string & task_id,
                              const OA & action, int64_t now_ms,
                              ResultCallback on_result) {
  // 三层失败判定（任意一层命中即 FAILED）：
  //   1. fail_all_     —— 整订单所有动作强制失败
  //   2. fail_ids_ 命中 —— 该 action_id 在预指定的失败列表中
  //   3. 概率随机       —— fail_random_prob_∈[0,1) 触发
  const bool by_id = std::find(fail_ids_.begin(), fail_ids_.end(), action.action_id) !=
                     fail_ids_.end();
  std::uniform_real_distribution<double> dist(0.0, 1.0);
  const bool by_prob = fail_random_prob_ > 0.0 && dist(rng_) < fail_random_prob_;
  const bool fail = fail_all_ || by_id || by_prob;
  const uint16_t qty = action.params.qty;

  auto push = [&](int64_t offset, PR res) {
    steps_.push_back(Step{now_ms + offset, task_id, std::move(res), on_result, false});
  };

  if (fail) {
    // 失败注入：立即 FAILED，不产生成功量
    push(0, make_result(action.action_id, action.module_id, PR::STATUS_FAILED, 0, qty,
                        "failed", -1, "SIMULATED_FAILURE"));
    return;
  }

  if (action.action_type == OA::ACTION_MAKE) {
    // 咖啡：执行中 → 制作完成
    push(0, make_result(action.action_id, action.module_id, PR::STATUS_EXECUTING,
                        0, 0, "making", 10));
    push(timing_.make_ms, make_result(action.action_id, action.module_id,
                                      PR::STATUS_PRODUCED, qty, 0, "done", 100));
  } else {
    // 柜体开锁：执行中 → 已开锁(success=0：货未取走) → 已关门(success=0)
    // → 已取货(success=qty：取货核验确认的实际领取数量)。协议 §2.2.12 禁止
    // 在开锁/关门中间态上报领取数量，否则与任务终态字段冲突被云端拒收入库。
    push(0, make_result(action.action_id, action.module_id, PR::STATUS_EXECUTING,
                        0, 0, "unlocking", 10));
    push(timing_.unlock_ms, make_result(action.action_id, action.module_id,
                                        PR::STATUS_UNLOCKED, 0, 0, "unlocked", 60));
    push(timing_.unlock_ms + timing_.close_ms,
         make_result(action.action_id, action.module_id, PR::STATUS_DOOR_CLOSED, 0, 0,
                     "door_closed", 80));
    push(timing_.unlock_ms + timing_.close_ms + timing_.pickup_ms,
         make_result(action.action_id, action.module_id, PR::STATUS_PICKED_UP, qty, 0,
                     "picked_up", 100));
  }
}

void SimulatedExecutor::cancel(const std::string & task_id,
                               const std::string & action_id) {
  // 模拟层尽力取消：移除该动作尚未触发的步骤。已触发的终态不回退（锁存）。
  steps_.erase(std::remove_if(steps_.begin(), steps_.end(),
                              [&](const Step & s) {
                                return !s.fired && s.task_id == task_id &&
                                       s.result.action_id == action_id;
                              }),
               steps_.end());
}

void SimulatedExecutor::tick(int64_t now_ms) {
  for (auto & s : steps_) {
    if (!s.fired && now_ms >= s.due_ms) {
      s.fired = true;
      s.cb(s.task_id, s.result);
    }
  }
  // 清理已全部触发的步骤，避免无限增长（保留未触发的）
  steps_.erase(std::remove_if(steps_.begin(), steps_.end(),
                              [](const Step & s) { return s.fired; }),
               steps_.end());
}

}  // namespace core
}  // namespace app_order_task
