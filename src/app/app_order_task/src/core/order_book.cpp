// =============================================================================
// order_book.cpp — 订单/任务账本纯逻辑实现（架构 §6.1 / §6.7）
// -----------------------------------------------------------------------------
// 不含任何 ROS 客户端库头（仅引用 robot_msgs 生成头），满足接口裁决 D6：
// core 层不依赖 ROS 运行时，可脱离框架独立单测。
// =============================================================================
#include "app_order_task/core/order_book.hpp"
#include "app_order_task/core/sqlite_store.hpp"  // 持久化（store_ 非空时生效）

#include <algorithm>

namespace app_order_task {
namespace core {

using TA = robot_msgs::msg::TaskAction;
using PR = robot_msgs::msg::PeripheralResult;
using CR = robot_msgs::msg::CancelResult;
using OC = robot_msgs::msg::OrderCancel;

// 错误码取自 robot_msgs/ErrorCode.msg 字典
namespace err {
constexpr const char * CANCELLED = "CANCELLED";
constexpr const char * EXPIRED = "EXPIRED";
constexpr const char * TASK_NOT_FOUND = "TASK_NOT_FOUND";
}  // namespace err

// ---- TaskRecord ----
bool TaskRecord::all_final() const {
  if (actions.empty()) return false;  // 空动作集不算"完成"，避免误收尾
  for (const auto & a : actions) {
    if (!a.is_final) return false;
  }
  return true;
}

// ---- 工具：动作是否终态（协议 4.1 is_final 语义）----
static bool is_final_status(uint8_t s) {
  return s == TA::ST_PRODUCED || s == TA::ST_UNLOCKED || s == TA::ST_DOOR_CLOSED ||
         s == TA::ST_PICKED_UP || s == TA::ST_FAILED || s == TA::ST_CANCELLED ||
         s == TA::ST_EXPIRED;
}

// ---- 数量恒等式锁存（契约清单 74 行）----
void OrderBook::enforce_quantity_invariant(robot_msgs::msg::TaskAction & a) {
  // 先把已知量夹取到不超过 requested，防止驱动越权上报把恒等式打破。
  // msg 字段的底层整型未必是 uint32_t，显式转一下避免 std::min 模板推导失败。
  uint32_t req = static_cast<uint32_t>(a.requested_qty);
  uint32_t s = std::min(static_cast<uint32_t>(a.success_qty), req);
  uint32_t f = std::min(static_cast<uint32_t>(a.failed_qty), req - s);
  uint32_t c = std::min(static_cast<uint32_t>(a.cancelled_qty), req - s - f);
  a.success_qty = s;
  a.failed_qty = f;
  a.cancelled_qty = c;

  if (a.is_final) {
    // 终态：pending 必须为 0，残余归入 unknown
    a.pending_qty = 0;
    uint32_t known = s + f + c;
    a.unknown_qty = (known > req) ? 0 : (req - known);
  } else {
    // 非终态：pending 承接剩余，unknown 为 0
    uint32_t known = s + f + c;
    a.pending_qty = (known > req) ? 0 : (req - known);
    a.unknown_qty = 0;
  }
}

robot_msgs::msg::TaskAction OrderBook::to_initial_action(const robot_msgs::msg::OrderAction & a) {
  robot_msgs::msg::TaskAction t;
  t.action_id = a.action_id;
  t.order_item_id = a.order_item_id;
  t.sku = a.sku;
  t.status = TA::ST_QUEUED;
  t.requested_qty = a.params.qty;
  t.success_qty = 0;
  t.failed_qty = 0;
  t.cancelled_qty = 0;
  t.pending_qty = a.params.qty;  // 全部待执行
  t.unknown_qty = 0;
  t.is_final = false;
  t.unexecuted = true;  // 尚未启动物理动作
  t.cabinet_id = a.cabinet_id;
  t.transaction_id = a.params.transaction_id;
  // 取餐码优先取动作级 params.pickup_code（协议 actions[].params）；
  // 若云端只在订单顶层给了 pickup_code，由 build_event 用整单码兜底。
  t.pickup_code = a.params.pickup_code;
  t.progress = -1;       // -1 = null（协议 progress 空=null）
  t.estimated_remaining_sec = -1;
  return t;
}

// =============================================================================
// 启动恢复：从 SQLite 加载任务快照 + 墓碑集合到内存账本（架构 §9.1）
// -----------------------------------------------------------------------------
// 仅在启动阶段（无并发）调用一次。store 不可用或加载失败 → 返回 false，
// 账本保持空内存态，不阻塞节点启动（降级，经验：持久化失败不致命）。
// =============================================================================
bool OrderBook::restore_from_store() {
  if (!store_) return false;
  std::vector<TaskRecord> loaded;
  std::unordered_set<std::string> tombs;
  if (!store_->load_all_tasks(loaded, tombs)) return false;
  std::lock_guard<std::mutex> lk(mtx_);
  for (auto & r : loaded) {
    tasks_[r.task_id] = std::move(r);
  }
  tombstones_ = std::move(tombs);
  return true;
}

// =============================================================================
// 订单受理
// =============================================================================
OrderBook::AcceptResult OrderBook::record_order(
    const robot_msgs::msg::OrderCommand & cmd, int64_t now_ms) {
  std::lock_guard<std::mutex> lk(mtx_);
  AcceptResult r;

  // 1) 墓碑：cancel 先于此订单到达 → 直接拒绝，不执行
  if (tombstones_.count(cmd.task_id) > 0) {
    r.outcome = AcceptOutcome::TOMBSTONED;
    r.error_code = err::CANCELLED;
    // 仍落一条墓碑记录，便于后续 query 对账返回
    TaskRecord rec;
    rec.task_id = cmd.task_id;
    rec.order_id = cmd.order_id;
    rec.tombstoned = true;
    rec.event_version = 1;
    tasks_[cmd.task_id] = std::move(rec);
    if (store_) store_->upsert_task(tasks_[cmd.task_id]);  // 落盘：崩溃后 query 仍可查
    return r;
  }

  // 2) 幂等：task_id 已存在 → 不重复执行，返回当前快照版本
  auto it = tasks_.find(cmd.task_id);
  if (it != tasks_.end()) {
    r.outcome = AcceptOutcome::DUPLICATE;
    r.event_version = it->second.event_version;
    return r;
  }

  // 3) 新建账本记录
  TaskRecord rec;
  rec.task_id = cmd.task_id;
  rec.order_id = cmd.order_id;
  rec.pickup_code = cmd.pickup_code;
  rec.expire_at_ms = cmd.expire_at_ms;
  rec.event_version = 1;
  for (const auto & a : cmd.actions) {
    auto ta = to_initial_action(a);
    // 过期：动作未启动即过期 → 直接判 EXPIRED 终态，不进入执行
    if (cmd.expire_at_ms > 0 && now_ms > cmd.expire_at_ms) {
      ta.status = TA::ST_EXPIRED;
      ta.is_final = true;
      ta.unexecuted = true;
      ta.error_code = err::EXPIRED;
      ta.pending_qty = 0;
    }
    enforce_quantity_invariant(ta);
    rec.actions.push_back(std::move(ta));
  }

  const bool expired = cmd.expire_at_ms > 0 && now_ms > cmd.expire_at_ms;
  tasks_[cmd.task_id] = std::move(rec);
  if (store_) store_->upsert_task(tasks_[cmd.task_id]);  // 落盘：崩溃恢复后可对账
  r.outcome = expired ? AcceptOutcome::EXPIRED : AcceptOutcome::ACCEPTED;
  r.event_version = 1;
  if (expired) r.error_code = err::EXPIRED;
  return r;
}

// =============================================================================
// 查询对账（cmd/query）
// =============================================================================
bool OrderBook::build_event(const std::string & task_id,
                            const std::string & query_msg_id,
                            robot_msgs::msg::TaskEvent & out) const {
  std::lock_guard<std::mutex> lk(mtx_);
  auto it = tasks_.find(task_id);
  if (it == tasks_.end()) return false;
  const TaskRecord & rec = it->second;
  out.task_id = rec.task_id;
  out.order_id = rec.order_id;          // 空串由 codec 转 null
  out.event_version = rec.event_version;
  out.query_msg_id = query_msg_id;      // 非查询触发时 node 传空串
  out.actions = rec.actions;            // 全量快照
  // 取餐码兜底：动作级缺省时使用整单 pickup_code（协议顶层与 actions[] 均可携带）
  if (!rec.pickup_code.empty()) {
    for (auto & a : out.actions) {
      if (a.pickup_code.empty()) a.pickup_code = rec.pickup_code;
    }
  }
  return true;
}

const TaskRecord * OrderBook::find(const std::string & task_id) const {
  std::lock_guard<std::mutex> lk(mtx_);
  auto it = tasks_.find(task_id);
  return it == tasks_.end() ? nullptr : &it->second;
}

size_t OrderBook::size() const {
  std::lock_guard<std::mutex> lk(mtx_);
  return tasks_.size();
}

bool OrderBook::is_task_final(const std::string & task_id) const {
  std::lock_guard<std::mutex> lk(mtx_);
  auto it = tasks_.find(task_id);
  if (it == tasks_.end()) return false;
  return it->second.all_final();
}

// =============================================================================
// 取消裁决（cmd/cancel，架构 §6.7）
// =============================================================================
bool OrderBook::apply_cancel(const robot_msgs::msg::OrderCancel & cmd,
                             std::vector<robot_msgs::msg::CancelResult> & results) {
  std::lock_guard<std::mutex> lk(mtx_);
  results.clear();

  auto it = tasks_.find(cmd.task_id);
  // 任务不存在 → 记墓碑（取消先于订单到达），后续迟到订单被拒绝
  if (it == tasks_.end()) {
    tombstones_.insert(cmd.task_id);
    if (store_) store_->add_tombstone(cmd.task_id);  // 落盘：崩溃后迟到订单仍被拦截
    CR cr;
    cr.action_id = "";  // 整任务级 → codec 输出 null
    cr.result = CR::RESULT_TOMBSTONED;
    cr.unexecuted = true;
    results.push_back(cr);
    return false;
  }
  TaskRecord & rec = it->second;

  // 已墓碑 → 幂等返回
  if (rec.tombstoned) {
    CR cr;
    cr.action_id = "";
    cr.result = CR::RESULT_TOMBSTONED;
    cr.unexecuted = true;
    results.push_back(cr);
    return true;
  }

  // 决定目标动作集合：action_ids 空 = 整任务全部动作
  std::vector<std::string> target_ids;
  if (cmd.action_ids.empty()) {
    for (const auto & a : rec.actions) target_ids.push_back(a.action_id);
  } else {
    target_ids = cmd.action_ids;
  }

  bool changed = false;
  for (const auto & aid : target_ids) {
    CR cr;
    cr.action_id = (cmd.action_ids.empty()) ? "" : aid;
    auto a_it = std::find_if(rec.actions.begin(), rec.actions.end(),
                             [&](const auto & a) { return a.action_id == aid; });
    if (a_it == rec.actions.end()) {
      cr.result = CR::RESULT_UNKNOWN;
      cr.unexecuted = true;
      results.push_back(cr);
      continue;
    }
    auto & a = *a_it;
    if (a.status == TA::ST_CANCELLED) {
      cr.result = CR::RESULT_ALREADY_CANCELLED;
      cr.unexecuted = true;
    } else if (a.status == TA::ST_QUEUED) {
      // 未启动：可安全取消，标记 CANCELLED + unexecuted
      a.status = TA::ST_CANCELLED;
      a.cancelled_qty += a.pending_qty;
      a.pending_qty = 0;
      a.is_final = true;
      a.unexecuted = true;
      a.error_code = err::CANCELLED;
      enforce_quantity_invariant(a);
      cr.result = CR::RESULT_CANCELLED;
      cr.unexecuted = true;
      changed = true;
    } else {
      // 执行中或已终态成功：物理动作已发生或正在发生 → 太晚
      cr.result = CR::RESULT_TOO_LATE;
      cr.unexecuted = false;
    }
    results.push_back(cr);
  }

  if (changed) {
    ++rec.event_version;
    if (store_) store_->upsert_task(rec);  // 落盘：取消后快照变化需持久化
  }
  return true;
}

// =============================================================================
// 外设结果回流（driver → order_task）
// =============================================================================
void OrderBook::update_action_status(robot_msgs::msg::TaskAction & a,
                                     const robot_msgs::msg::PeripheralResult & res) {
  // 状态直映：PeripheralResult.STATUS_* 与 TaskAction.ST_* 数值一一对应（0..9）
  a.status = res.status;
  a.success_qty = res.success_qty;
  a.failed_qty = res.failed_qty;
  if (!res.error_code.empty()) a.error_code = res.error_code;
  if (!res.stage.empty()) a.stage = res.stage;
  a.progress = res.progress;  // -1 = null

  const bool final = is_final_status(res.status);
  a.is_final = final;
  if (final) {
    a.unexecuted = false;  // 终态意味着物理动作已发生（FAILED 也视为已启动）
    a.pending_qty = 0;
  }
  enforce_quantity_invariant(a);
}

OrderBook::ApplyResult OrderBook::apply_result(
    const std::string & task_id, const robot_msgs::msg::PeripheralResult & res) {
  ApplyResult r;
  std::lock_guard<std::mutex> lk(mtx_);
  auto it = tasks_.find(task_id);
  if (it == tasks_.end()) return r;          // 未知任务：忽略
  TaskRecord & rec = it->second;

  auto a_it = std::find_if(rec.actions.begin(), rec.actions.end(),
                           [&](const auto & a) { return a.action_id == res.action_id; });
  if (a_it == rec.actions.end()) return r;   // 未知动作：忽略
  auto & a = *a_it;

  // 终态锁存：已终态的动作不接受状态翻转（经验 100010415：失败不自动恢复）。
  // 但若重复上报同一终态，允许刷新数量（幂等），不再次递增版本。
  if (a.is_final && a.status != res.status) {
    return r;  // 翻转请求：拒绝
  }
  const bool was_final = a.is_final;
  const uint8_t prev_status = a.status;

  update_action_status(a, res);

  const bool changed = (!was_final) || (prev_status != a.status) ||
                       (a.success_qty != res.success_qty) || (a.failed_qty != res.failed_qty);
  if (changed) {
    ++rec.event_version;
    if (store_) store_->upsert_task(rec);  // 落盘：外设结果回流后快照变化
  }

  r.changed = changed;
  r.event_version = rec.event_version;
  r.all_final = rec.all_final();
  return r;
}

}  // namespace core
}  // namespace app_order_task
