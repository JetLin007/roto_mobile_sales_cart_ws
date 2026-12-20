#ifndef APP_ORDER_TASK_CORE_ORDER_BOOK_HPP_
#define APP_ORDER_TASK_CORE_ORDER_BOOK_HPP_

#include <cstdint>
#include <mutex>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

// 仅引用 robot_msgs 生成头（不含 ROS 运行时，符合接口裁决 D6）
#include "robot_msgs/msg/cancel_result.hpp"
#include "robot_msgs/msg/order_cancel.hpp"
#include "robot_msgs/msg/order_command.hpp"
#include "robot_msgs/msg/peripheral_result.hpp"
#include "robot_msgs/msg/rfid_inventory.hpp"
#include "robot_msgs/msg/task_action.hpp"
#include "robot_msgs/msg/task_event.hpp"

namespace app_order_task {
namespace core {

class ISqliteStore;  // 前向声明：持久化实现见 sqlite_store.hpp，避免循环 include

// =============================================================================
// TaskRecord：单个任务在本地账本里的全量快照
// -----------------------------------------------------------------------------
// actions[] 是唯一事实源：task/event 每次都从这里序列化全量上报（协议 2.2.7
// "全量动作快照 + 递增版本"），云端/APK 只用更高 event_version 覆盖。
// 数量恒等式（契约清单 74 行）：requested = success + failed + cancelled +
// pending + unknown，由本账本在每次 apply_result / apply_cancel 后校验锁存。
// =============================================================================
// RFID 裁决产生的告警描述（core 不依赖 AlarmEvent.msg；node 层映射为
// robot_msgs/AlarmEvent 发 /cloud/alarm）。level 取值与 AlarmEvent.LEVEL_* 对齐：
// 1=WARN 2=ERROR 3=CRITICAL。
struct RfidAlarmHint {
  std::string action_id;  // 关联动作；空串=任务/帧级
  std::string code;       // 告警/错误码（ErrorCode.msg 字典或 RFID_* 设备码）
  uint8_t level{1};       // AlarmEvent level
  std::string message;    // 云端可读描述（中文）
};

struct TaskRecord {
  std::string task_id;
  std::string order_id;
  std::string pickup_code;
  uint32_t event_version{0};       // 持久递增，每次状态变化 +1
  bool tombstoned{false};          // cancel 先于 order 到达：墓碑标记，拒绝执行
  int64_t expire_at_ms{0};         // 各动作最晚启动时刻；过期未启动不得执行
  std::vector<robot_msgs::msg::TaskAction> actions;
  // 每个动作授权的 RFID 标签（来自下单 actions[].params.authorized_rfid_list，
  // 已归一化去重）。RFID FINAL 裁决据此做标签级归因。
  // 阶段二起随 SQLite 表 action_authorized_tags 持久化，重启恢复后不再丢失。
  std::unordered_map<std::string, std::vector<std::string>> authorized_tags_by_action;
  // 软门控（阶段二）：这些动作的数量与终态由 RFID FINAL 权威结算。
  // 执行器回流的 UNLOCKED/DOOR_CLOSED/PICKED_UP 仅刷新进度/stage，不置终态、
  // 不采纳其 success/failed 数量；FINAL（或超时兜底）才终结。
  // 仅内存态运行时编排策略：重启后由 node 按参数重新使能。
  std::unordered_set<std::string> rfid_gated_actions;

  bool all_final() const;          // 全部动作 is_final
};

// =============================================================================
// OrderBook：订单/任务本地账本（架构 §6.1 查重、§6.7 取消与对账）
// -----------------------------------------------------------------------------
// 纯 C++ 核心，不订阅 ROS topic、不读系统时钟（时间由 node 注入 now_ms）。
// 所有方法线程安全（内部 mutex），返回值携带足够信息让 node 决定发什么 ack。
//
// 设计要点（对应经验 100010415：集中裁决、失败锁存、不自动恢复）：
//   - 状态转移裁决集中在 apply_result / apply_cancel，不分散在 node 回调里。
//   - 动作一旦进入终态（PRODUCED/UNLOCKED/.../FAILED/CANCELLED/EXPIRED）即锁存，
//     后续重复结果不回退（apply_result 对终态动作只采纳更高或相等事实，不翻转）。
//   - 失败不自动恢复；恢复只能靠新订单 / 显式 cancel / 状态机复位。
// =============================================================================
class OrderBook {
 public:
  // 受理订单的裁决结果
  enum class AcceptOutcome {
    ACCEPTED,     // 新任务，已登记，可执行
    DUPLICATE,    // task_id 已存在（幂等重试）：不重复执行，返回当前快照
    TOMBSTONED,   // 该 task_id 已被墓碑标记：拒绝执行
    EXPIRED       // now_ms > expire_at_ms：拒绝执行
  };
  struct AcceptResult {
    AcceptOutcome outcome{AcceptOutcome::ACCEPTED};
    uint32_t event_version{0};   // ACCEPTED/DUPLICATE 时为当前版本号
    std::string error_code;      // TOMBSTONED/EXPIRED 时的错误码（ErrorCode.msg）
  };

  // 构造：store 可为 nullptr（纯内存模式，保持现有单测行为不变）。
  // 传入 store 后，每次账本写操作会同步落盘；启动时调 restore_from_store()
  // 从 SQLite 恢复快照与墓碑（架构 §9.1 / §6.7 崩溃恢复对账）。
  explicit OrderBook(ISqliteStore * store = nullptr) : store_(store) {}

  // 启动时注入持久化实现（仅在多线程访问账本之前调用一次）。
  // 配合 restore_from_store() 完成崩溃恢复；store 生命周期须长于本账本。
  void attach_store(ISqliteStore * s) { store_ = s; }

  // 启动恢复：从 SQLite 加载全部任务快照 + 墓碑集合到内存账本。
  // store 为 nullptr 或加载失败时静默返回 false（降级为内存账本）。
  // 注意：调用方需在多线程访问账本之前调用（此时尚无并发）。
  bool restore_from_store();

  // ---- 订单受理（cmd/order）----
  // cmd.header.msg_id 是云端原请求 id；now_ms 由 node 注入（UTC ms）。
  AcceptResult record_order(const robot_msgs::msg::OrderCommand & cmd, int64_t now_ms);

  // ---- 查询（cmd/query）----
  // 找到 → 填充 out（query_msg_id 由 node 填），返回 true；
  // 找不到 → 返回 false（node 发 cmd/ack QR_NOT_FOUND）。
  bool build_event(const std::string & task_id,
                   const std::string & query_msg_id,
                   robot_msgs::msg::TaskEvent & out) const;

  // ---- 取消（cmd/cancel）----
  // 三态裁决（架构 §6.7）：
  //   - 任务存在且所有目标动作未启动(is_final 之前的 QUEUED) → CANCELLED + unexecuted
  //   - 动作已进入执行/终态 → TOO_LATE
  //   - task_id 不存在 → 记墓碑，返回 TOMBSTONED（后续迟到订单直接拒绝）
  // results 输出每项裁决（action_id 空 = 整任务级）；返回任务是否曾存在。
  bool apply_cancel(const robot_msgs::msg::OrderCancel & cmd,
                    std::vector<robot_msgs::msg::CancelResult> & results);

  // ---- 外设执行结果回流（driver_rs485_dev → order_task）----
  // 更新对应动作的数量/状态，event_version+1，校验数量恒等式；
  // 返回：是否发生变化 + 任务是否全部终态。
  struct ApplyResult {
    bool changed{false};
    bool all_final{false};
    uint32_t event_version{0};
  };
  ApplyResult apply_result(const std::string & task_id,
                           const robot_msgs::msg::PeripheralResult & res);

  // ---- RFID 最终盘点裁决（/cloud/rfid，仅 is_final=true 进入）----
  // 协议 §4.7：RFID 是事后权威核验层，允许覆盖执行器给出的 DOOR_CLOSED/PICKED_UP
  // 等非用户终决；但 ST_CANCELLED/ST_EXPIRED 不翻转。裁决矩阵：
  //   授权标签全部取走且无外单/新增 → ST_PICKED_UP；
  //   无外单/新增、仅授权标签缺失   → ST_FAILED + PICKUP_UNVERIFIED（可信少拿）；
  //   外单被取走 / 出现 ADDED / VR_MISMATCH / baseline-current-diff 自相矛盾
  //                                 → ST_UNKNOWN + RFID_UNSTABLE（转人工/售后）。
  // 中间帧（is_final=false）原样返回 changed=false，不动账本。重复同一 FINAL
  // 幂等：裁决结果与现状一致时不递增 event_version。
  struct ApplyRfidResult {
    bool found{false};          // task_id 是否存在于账本
    bool changed{false};        // 本次是否产生账本变化（event_version 递增）
    bool all_final{false};      // 处理后整任务是否全部动作终态
    size_t target_actions{0};   // action_ids/action_id 中在账本匹配到的动作数
    uint32_t event_version{0};  // 处理后的事件版本号
    // 本次裁决新产生的结算告警（仅在对应动作落入 UNKNOWN/FAILED 时填充；
    // FINAL 重放因 changed=false 不会重复产生，node 仍可按确定性 alarm_id 去重）。
    std::vector<RfidAlarmHint> alarms;
  };
  ApplyRfidResult apply_rfid_inventory(const robot_msgs::msg::RfidInventory & inv);

  // ---- RFID 软门控（阶段二）----
  // 把指定动作标记为"RFID FINAL 权威结算"。node 在接单后按配置对柜类 ACTION_UNLOCK
  // 动作调用；未知 task 返回 false。门控仅影响 apply_result 对执行器回流的采纳方式。
  bool enable_rfid_gate(const std::string & task_id,
                        const std::vector<std::string> & action_ids);

  struct RfidTimeoutResult {
    bool found{false};
    bool changed{false};
    bool all_final{false};
    uint32_t event_version{0};
    std::vector<RfidAlarmHint> alarms;
  };
  // FINAL 超时兜底：读写器静默（基线失败/FINAL 全败时驱动不发结算帧）会使门控动作
  // 一直停在非终态。超时后把仍未终态的门控动作统一置 ST_UNKNOWN + RFID_UNSTABLE
  // （残量入 unknown_qty，转售后/人工），保证任务可收尾回 IDLE。
  RfidTimeoutResult apply_rfid_gate_timeout(const std::string & task_id);

  // 查询任务是否全部终态（node 据此决定是否 /state/set(IDLE) 收尾）
  bool is_task_final(const std::string & task_id) const;

  // 读取当前快照（node 发 task/event 用）；不存在返回 nullptr
  const TaskRecord * find(const std::string & task_id) const;

  // 测试/调试：账本任务数
  size_t size() const;

 private:
  // 把 OrderCommand 的 actions 转成 TaskAction 初始快照（全部 QUEUED，pending=qty）
  static robot_msgs::msg::TaskAction to_initial_action(const robot_msgs::msg::OrderAction & a);
  // 数量恒等式校验（契约 74 行）：违反时把未知量归入 unknown_qty 并锁存，保证恒等
  static void enforce_quantity_invariant(robot_msgs::msg::TaskAction & a);
  // 更新单个动作到某终态/中间态并刷新数量
  void update_action_status(robot_msgs::msg::TaskAction & a,
                            const robot_msgs::msg::PeripheralResult & res);

  mutable std::mutex mtx_;
  std::unordered_map<std::string, TaskRecord> tasks_;
  std::unordered_set<std::string> tombstones_;  // cancel 先于 order 的 task_id 集合
  ISqliteStore * store_{nullptr};               // 可选持久化；nullptr = 纯内存
};

}  // namespace core
}  // namespace app_order_task

#endif  // APP_ORDER_TASK_CORE_ORDER_BOOK_HPP_
