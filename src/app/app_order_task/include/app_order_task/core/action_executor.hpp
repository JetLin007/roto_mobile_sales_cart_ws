#ifndef APP_ORDER_TASK_CORE_ACTION_EXECUTOR_HPP_
#define APP_ORDER_TASK_CORE_ACTION_EXECUTOR_HPP_

#include <cstdint>
#include <functional>
#include <string>
#include <vector>

#include "robot_msgs/msg/order_action.hpp"
#include "robot_msgs/msg/peripheral_result.hpp"

namespace app_order_task {
namespace core {

// =============================================================================
// IActionExecutor：动作执行器抽象（架构 §6.1 "并行执行多个 Action"）
// -----------------------------------------------------------------------------
// 解耦"订单编排"与"硬件执行"：
//   - order_book / node 只关心 PeripheralResult 回流，不关心动作怎么执行。
//   - 真实硬件（咖啡机/冰柜）走 PeripheralCmd 服务 → driver_rs485_dev；
//     在驱动就绪前，用 SimulatedExecutor 跑通整条编排链路并单测。
//   - 切换执行器只需 node 里换一个实例，编排逻辑零改动。
// =============================================================================
class IActionExecutor {
 public:
  // 每来一个执行结果（中间态或终态）回调一次；node 把它喂给 order_book.apply_result
  using ResultCallback = std::function<void(const std::string & task_id,
                                            const robot_msgs::msg::PeripheralResult &)>;
  virtual ~IActionExecutor() = default;

  // 启动一个动作；now_ms 为当前时间（用于调度模拟步骤），由 node 注入墙钟。
  // 同一动作可被 start 多次（幂等由上层查重保证）。
  virtual void start(const std::string & task_id,
                     const robot_msgs::msg::OrderAction & action,
                     int64_t now_ms,
                     ResultCallback on_result) = 0;
  // 取消一个动作（TOO_LATE 的由账本裁决，这里仅通知执行层尽力停止）
  virtual void cancel(const std::string & task_id, const std::string & action_id) = 0;
  // 时间驱动：node 用墙钟 now_ms 周期调用，触发到期的模拟步骤
  virtual void tick(int64_t now_ms) = 0;
};

// =============================================================================
// SimulatedExecutor：注入时钟的模拟执行器（无硬件也能端到端验证编排）
// -----------------------------------------------------------------------------
// 状态推进（与 TaskAction.ST_* / PeripheralResult.STATUS_* 数值一致）：
//   咖啡 MAKE：  0ms→EXECUTING → make_ms→PRODUCED(success=qty)
//   柜体 UNLOCK：0ms→EXECUTING → unlock_ms→UNLOCKED(success=qty)
//                           → +close_ms→DOOR_CLOSED → +pickup_ms→PICKED_UP
// 失败注入：构造时指定 fail_action_ids，这些动作 0ms 即 FAILED(failed=qty)。
// 所有时长可配，默认值偏小，便于单测快速推进。
// =============================================================================
class SimulatedExecutor : public IActionExecutor {
 public:
  struct Timing {
    int64_t make_ms{800};        // 咖啡制作耗时
    int64_t unlock_ms{300};      // 开锁耗时
    int64_t close_ms{500};       // 关门耗时
    int64_t pickup_ms{400};      // 用户取货耗时
  };

  // 注：Timing 含类内默认成员初始化（NSDMI），GCC 不允许其作为在类内声明的
  //     默认实参，故拆成两个构造函数（默认构造 + 带参构造）。
  SimulatedExecutor();
  SimulatedExecutor(Timing t, std::vector<std::string> fail_action_ids);

  void start(const std::string & task_id,
             const robot_msgs::msg::OrderAction & action,
             int64_t now_ms,
             ResultCallback on_result) override;
  void cancel(const std::string & task_id, const std::string & action_id) override;
  void tick(int64_t now_ms) override;

 private:
  struct Step {
    int64_t due_ms;
    std::string task_id;
    robot_msgs::msg::PeripheralResult result;
    ResultCallback cb;
    bool fired{false};
  };
  Timing timing_;
  std::vector<std::string> fail_ids_;
  std::vector<Step> steps_;  // 待触发步骤（tick 时扫描）
};

}  // namespace core
}  // namespace app_order_task

#endif  // APP_ORDER_TASK_CORE_ACTION_EXECUTOR_HPP_
