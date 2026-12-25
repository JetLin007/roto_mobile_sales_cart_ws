// =============================================================================
// order_book.cpp — 订单/任务账本纯逻辑实现（架构 §6.1 / §6.7）
// -----------------------------------------------------------------------------
// 不含任何 ROS 客户端库头（仅引用 robot_msgs 生成头），满足接口裁决 D6：
// core 层不依赖 ROS 运行时，可脱离框架独立单测。
// =============================================================================
#include "app_order_task/core/order_book.hpp"
#include "app_order_task/core/sqlite_store.hpp"  // 持久化（store_ 非空时生效）

#include <algorithm>
#include <cctype>

namespace app_order_task {
namespace core {

using TA = robot_msgs::msg::TaskAction;
using PR = robot_msgs::msg::PeripheralResult;
using CR = robot_msgs::msg::CancelResult;
using OC = robot_msgs::msg::OrderCancel;
using RI = robot_msgs::msg::RfidInventory;
using RD = robot_msgs::msg::RfidDiff;

// 错误码取自 robot_msgs/ErrorCode.msg 字典
namespace err {
constexpr const char * CANCELLED = "CANCELLED";
constexpr const char * EXPIRED = "EXPIRED";
constexpr const char * TASK_NOT_FOUND = "TASK_NOT_FOUND";
// RFID 事后裁决（ErrorCode.msg L13-14）
constexpr const char * PICKUP_UNVERIFIED = "PICKUP_UNVERIFIED";  // 可信少拿
constexpr const char * RFID_UNSTABLE = "RFID_UNSTABLE";          // 错拿/多拿/证据矛盾
}  // namespace err

using TagSet = std::unordered_set<std::string>;

// RFID 码归一化：与 driver_rfid 的 normalize_epc 同口径（去空白/冒号/连字符/
// 0x 前缀并转大写），保证订单侧小写或带分隔符的授权码能与盘存 EPC 对齐。
static std::string normalize_rfid_tag(std::string raw) {
  std::string out;
  out.reserve(raw.size());
  for (char ch : raw) {
    const unsigned char uc = static_cast<unsigned char>(ch);
    if (std::isspace(uc) || ch == ':' || ch == '-') continue;
    out.push_back(static_cast<char>(std::toupper(uc)));
  }
  // 去分隔符后形如 "0XE200..."，剥掉常见 0X 前缀
  if (out.size() >= 2 && out[0] == '0' && out[1] == 'X') out.erase(0, 2);
  return out;
}

static TagSet to_tag_set(const std::vector<std::string> & tags) {
  TagSet s;
  s.reserve(tags.size());
  for (const auto & t : tags) {
    std::string n = normalize_rfid_tag(t);
    if (!n.empty()) s.insert(std::move(n));
  }
  return s;
}

// ---- TaskRecord ----
bool TaskRecord::all_final() const {
  if (actions.empty()) return false;  // 空动作集不算"完成"，避免误收尾
  for (const auto & a : actions) {
    if (!a.is_final) return false;
  }
  return true;
}

// ---- 工具：动作是否终态（协议 4.1 is_final 语义）----
// UNLOCKED/DOOR_CLOSED 不是终态：开锁/关门只代表物理开门，商品尚未经取货核验
// 确认；柜体动作终态为 PICKED_UP（或 FAILED/CANCELLED/EXPIRED/UNKNOWN）。
// 若把 UNLOCKED 置 is_final，任务会在"门已开、货未取"时提前 DONE/SUCCESS，
// 与 success_qty>0 冲突被云端拒收入库（2026-12-24 ICE-01 联调事故）。
static bool is_final_status(uint8_t s) {
  return s == TA::ST_PRODUCED || s == TA::ST_PICKED_UP || s == TA::ST_FAILED ||
         s == TA::ST_CANCELLED || s == TA::ST_EXPIRED || s == TA::ST_UNKNOWN;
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
    // 缓存该动作的授权 RFID 清单（归一化去重），供 RFID FINAL 标签级裁决。
    // 仅内存态：不随 TaskAction 落 SQLite，重启恢复后为空并退化为 verdict 粗裁。
    std::vector<std::string> auth_tags;
    TagSet auth_seen;
    auth_tags.reserve(a.params.authorized_rfid_list.size());
    for (const auto & tag : a.params.authorized_rfid_list) {
      std::string n = normalize_rfid_tag(tag);
      if (!n.empty() && auth_seen.insert(n).second) auth_tags.push_back(std::move(n));
    }
    rec.authorized_tags_by_action[ta.action_id] = std::move(auth_tags);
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
  // 协议 §2.2.12：UNLOCKED/DOOR_CLOSED 为开锁/关门中间态，商品尚未被取走，
  // 领取数量只能由 PICKED_UP（取货核验）结算上报；执行器/驱动在此两态带的
  // success_qty 一律夹为 0，防止"开锁即 success>0"与终态字段冲突被云端拒收。
  if (a.status == TA::ST_UNLOCKED || a.status == TA::ST_DOOR_CLOSED) {
    a.success_qty = 0;
  }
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

  // 软门控（阶段二）：RFID 托管动作在 FINAL 权威裁决前，执行器回流的"乐观终态"
  // （UNLOCKED/DOOR_CLOSED/PICKED_UP）只刷新 status/stage/progress 展示，
  // 不采纳其 success/failed 数量、不置 is_final。数量结算权交给 RFID FINAL 或
  // 超时兜底，避免"解锁即 success=qty 且 all_final"导致 task/event 提前谎报完成。
  // 真实失败终态（FAILED 等）不走门控，仍按常规路径立即结算。
  if (rec.rfid_gated_actions.count(a.action_id) > 0 && !a.is_final &&
      (res.status == TA::ST_UNLOCKED || res.status == TA::ST_DOOR_CLOSED ||
       res.status == TA::ST_PICKED_UP)) {
    const uint8_t prev_status = a.status;
    const int16_t prev_progress = a.progress;
    const std::string prev_stage = a.stage;
    a.status = res.status;
    if (!res.stage.empty()) a.stage = res.stage;
    a.progress = res.progress;
    a.is_final = false;  // 显式保持非终态
    enforce_quantity_invariant(a);
    const bool changed = (prev_status != a.status) || (prev_progress != a.progress) ||
                         (prev_stage != a.stage);
    if (changed) {
      ++rec.event_version;
      if (store_) store_->upsert_task(rec);
    }
    r.changed = changed;
    r.event_version = rec.event_version;
    r.all_final = rec.all_final();
    return r;
  }

  const bool was_final = a.is_final;
  const uint8_t prev_status = a.status;
  const int16_t prev_progress = a.progress;
  const std::string prev_stage = a.stage;

  update_action_status(a, res);

  // progress/stage 属于展示字段：即使状态与数量未变（如 RFID 已先裁决终态，
  // 执行器随后补来 100%/picked_up 同态帧），也必须判定为变化并发新版本事件，
  // 否则 Kiosk/云端会一直停留在旧进度（如“已取餐 60%”）。
  const bool changed = (!was_final) || (prev_status != a.status) ||
                       (prev_progress != a.progress) || (prev_stage != a.stage) ||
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

// =============================================================================
// RFID 最终盘点裁决（/cloud/rfid is_final=true，协议 §2.2.14 / §4.7）
// -----------------------------------------------------------------------------
// 这是"事后权威核验层"：真实取货窗口约 30s，晚于模拟执行器的秒级终态，因此
// 允许覆盖 DOOR_CLOSED/PICKED_UP 等非用户终决；但 CANCELLED/EXPIRED 属于用户/
// 系统终决，RFID 帧不得翻转。所有判定只依赖本帧 + 账本授权清单，不依赖节点上
// 的临时 RFID 会话上下文（节点可能重启、上下文可能已被清理）。
// =============================================================================
OrderBook::ApplyRfidResult OrderBook::apply_rfid_inventory(const RI & inv) {
  ApplyRfidResult r;
  // 闸 1：中间扫描帧差异不稳定，绝不进账本（node 层同样挡一次）
  if (!inv.is_final) return r;

  std::lock_guard<std::mutex> lk(mtx_);
  auto it = tasks_.find(inv.task_id);
  if (it == tasks_.end()) return r;  // 未知任务：安全忽略（found=false）
  r.found = true;
  TaskRecord & rec = it->second;

  // 目标动作：action_ids 承载同柜一次盘点对应的多个动作；为空时降级到 action_id
  std::vector<std::string> target_ids = inv.action_ids;
  if (target_ids.empty() && !inv.action_id.empty()) target_ids.push_back(inv.action_id);

  // ---- 帧级事实集合（全部归一化）----
  const TagSet baseline = to_tag_set(inv.baseline_tags);
  const TagSet current = to_tag_set(inv.current_tags);
  TagSet diff_taken, diff_added;
  bool diff_status_invalid = false;
  for (const auto & d : inv.diff_tags) {
    std::string code = normalize_rfid_tag(d.rfid_code);
    if (code.empty()) {
      diff_status_invalid = true;
      continue;
    }
    if (d.status == RD::STATUS_TAKEN) {
      diff_taken.insert(std::move(code));
    } else if (d.status == RD::STATUS_ADDED) {
      diff_added.insert(std::move(code));
    } else {
      diff_status_invalid = true;  // 未知 diff.status 枚举值
    }
  }

  // 由 baseline/current 客观推导集合差，作为自洽性基准
  TagSet gone;      // baseline - current（客观消失）
  TagSet appeared;  // current - baseline（客观新增）
  for (const auto & t : baseline) {
    if (current.find(t) == current.end()) gone.insert(t);
  }
  for (const auto & t : current) {
    if (baseline.find(t) == baseline.end()) appeared.insert(t);
  }

  // 自洽性：diff_tags 必须与集合差完全一致。真实驱动由同一 diff_sets() 生成，
  // 必然成立；外部模拟器/云端转发若出现矛盾，整帧按不可信处理。
  const bool inconsistent = diff_status_invalid ||
                            diff_taken != gone || diff_added != appeared;

  // ---- 解析目标动作并汇总同柜组授权标签并集 U ----
  struct Target {
    robot_msgs::msg::TaskAction * action;
    const std::vector<std::string> * auth;  // 为空 = 该动作无授权清单
  };
  std::vector<Target> targets;
  TagSet authorized_union;
  for (const auto & aid : target_ids) {
    auto ait = std::find_if(rec.actions.begin(), rec.actions.end(),
                            [&](const TA & a) { return a.action_id == aid; });
    if (ait == rec.actions.end()) continue;  // 未知 action_id：跳过
    ++r.target_actions;
    // 用户/系统终决不被 RFID 事后帧翻转（数量也不改）
    if (ait->status == TA::ST_CANCELLED || ait->status == TA::ST_EXPIRED) continue;

    const std::vector<std::string> * auth = nullptr;
    auto mit = rec.authorized_tags_by_action.find(aid);
    if (mit != rec.authorized_tags_by_action.end()) auth = &mit->second;
    if (auth != nullptr) {
      for (const auto & t : *auth) authorized_union.insert(t);
    }
    targets.push_back(Target{&*ait, auth});
  }

  // 外单标签：客观消失但不属于本柜组任一动作的授权清单（错拿/柜外商品）。
  // 注意：仅当组内至少存在一份授权清单时"外单"概念才成立；若全部目标动作都
  // 没有授权清单（仿真单/云端未下发），U 为空，不能把所有消失标签都判成外单，
  // 此时退化为纯 verdict 粗裁（见下方 n_authorized==0 分支）。
  const bool has_any_manifest = !authorized_union.empty();
  TagSet foreign_taken;
  if (has_any_manifest) {
    for (const auto & t : gone) {
      if (authorized_union.find(t) == authorized_union.end()) foreign_taken.insert(t);
    }
  }

  // 硬性可疑条件：帧矛盾 / 云端判定 MISMATCH / 外单被取走 / 出现新增（多拿或混入）。
  // ADDED 客观异常不依赖授权清单，始终算脏；外单仅在有授权基准时参与裁决。
  const bool hard_dirty = inconsistent ||
                          inv.verification_result == RI::VR_MISMATCH ||
                          !foreign_taken.empty() || !appeared.empty();

  bool changed = false;
  for (const Target & tgt : targets) {
    TA & a = *tgt.action;
    const uint32_t req = static_cast<uint32_t>(a.requested_qty);
    const size_t n_authorized = (tgt.auth != nullptr) ? tgt.auth->size() : 0;

    // 该动作授权标签中客观从 baseline 消失的数量
    size_t n_taken_authorized = 0;
    if (tgt.auth != nullptr) {
      for (const auto & tag : *tgt.auth) {
        if (gone.find(tag) != gone.end()) ++n_taken_authorized;
      }
    }

    uint8_t new_status = a.status;
    uint16_t new_success = a.success_qty;
    uint16_t new_failed = a.failed_qty;
    uint16_t new_cancelled = a.cancelled_qty;
    std::string new_error = a.error_code;

    if (n_authorized == 0) {
      // 退化路径：订单未携带授权 RFID 清单（仿真单/云端未下发）。不做标签归因，
      // 只按整帧 verdict 粗裁：MATCH 确认全量取货；PARTIAL/MISMATCH/矛盾一律
      // UNKNOWN 挂起，宁可转人工也不虚报成功。
      if (hard_dirty || inv.verification_result != RI::VR_MATCH) {
        new_status = TA::ST_UNKNOWN;
        new_success = 0;
        new_failed = 0;
        new_cancelled = 0;
        new_error = err::RFID_UNSTABLE;
      } else {
        new_status = TA::ST_PICKED_UP;
        new_success = static_cast<uint16_t>(req);
        new_failed = 0;
        new_cancelled = 0;
        new_error.clear();
      }
    } else if (hard_dirty) {
      // 错拿/多拿/证据矛盾：整柜证据不可信 → UNKNOWN 转人工/售后；
      // 可归因到本动作的授权已取标签计入 success，残量由恒等式归入 unknown。
      new_status = TA::ST_UNKNOWN;
      new_success = static_cast<uint16_t>(
          std::min(req, static_cast<uint32_t>(n_taken_authorized)));
      new_failed = 0;
      new_cancelled = 0;
      new_error = err::RFID_UNSTABLE;
    } else if (n_taken_authorized >= n_authorized) {
      // 干净帧且授权商品全部取走 → 权威确认 PICKED_UP（覆盖执行器中间终态）
      new_status = TA::ST_PICKED_UP;
      new_success = static_cast<uint16_t>(req);
      new_failed = 0;
      new_cancelled = 0;
      new_error.clear();
    } else {
      // 无外单/新增/矛盾，仅授权标签缺失 → 可信少拿（含一件未取）：
      // FAILED + PICKUP_UNVERIFIED，success=已取授权数，failed=缺失数（恒等式夹取）
      new_status = TA::ST_FAILED;
      new_success = static_cast<uint16_t>(
          std::min(req, static_cast<uint32_t>(n_taken_authorized)));
      const uint32_t missing =
          static_cast<uint32_t>(n_authorized - n_taken_authorized);
      new_failed = static_cast<uint16_t>(std::min(req, missing));
      new_cancelled = 0;
      new_error = err::PICKUP_UNVERIFIED;
    }

    // 写入裁决并锁数量恒等式（is_final=true → pending=0，残量入 unknown_qty）
    const TA before = a;  // 幂等比较基准：同一 FINAL 重放不得产生版本递增
    a.status = new_status;
    a.success_qty = new_success;
    a.failed_qty = new_failed;
    a.cancelled_qty = new_cancelled;
    a.is_final = true;
    a.unexecuted = false;
    a.error_code = std::move(new_error);
    // 权威取货终裁同时收敛展示字段：RFID FINAL 常紧跟 UNLOCKED(progress=60)
    // 到达，若只翻转 status 而保留旧的 progress/stage，task/event 会出现
    // “PICKED_UP 已取餐却仍显示 60%”的矛盾帧（Kiosk 时间线/云端 UI）。
    // stage 口径与 SimulatedExecutor 取货终态（"picked_up",100）保持一致。
    if (a.status == TA::ST_PICKED_UP) {
      a.progress = 100;
      a.stage = "picked_up";
    }
    enforce_quantity_invariant(a);

    bool action_changed = false;
    if (a.status != before.status || a.success_qty != before.success_qty ||
        a.failed_qty != before.failed_qty || a.cancelled_qty != before.cancelled_qty ||
        a.pending_qty != before.pending_qty || a.unknown_qty != before.unknown_qty ||
        a.is_final != before.is_final || a.unexecuted != before.unexecuted ||
        a.progress != before.progress || a.stage != before.stage ||
        a.error_code != before.error_code) {
      action_changed = true;
      changed = true;
    }

    // 仅在动作本次确实落入异常终态时产生告警描述；FINAL 重放（无变化）不重复产生。
    if (action_changed && a.status == TA::ST_UNKNOWN) {
      std::string why = "RFID 核验未通过";
      if (inconsistent) {
        why = "盘点 diff 与基线/当前集合差不一致（证据矛盾）";
      } else if (inv.verification_result == RI::VR_MISMATCH) {
        why = "云端核验结论 MISMATCH";
      } else if (!foreign_taken.empty()) {
        why = "检测到外单/未授权标签被取走（错拿）";
      } else if (!appeared.empty()) {
        why = "检测到未授权新增标签（多拿/混入）";
      }
      r.alarms.push_back(RfidAlarmHint{
          a.action_id, err::RFID_UNSTABLE, 2,
          "RFID 结算异常，动作转人工/售后: task=" + inv.task_id +
              " action=" + a.action_id + " cabinet=" + inv.cabinet_id + "，原因: " + why});
    } else if (action_changed && a.status == TA::ST_FAILED &&
               a.error_code == err::PICKUP_UNVERIFIED) {
      r.alarms.push_back(RfidAlarmHint{
          a.action_id, err::PICKUP_UNVERIFIED, 1,
          "RFID 核验为可信少拿: task=" + inv.task_id + " action=" + a.action_id +
              " cabinet=" + inv.cabinet_id + "，确认成功 " +
              std::to_string(a.success_qty) + "/" + std::to_string(req) +
              "，缺失 " + std::to_string(a.failed_qty)});
    }
  }

  if (changed) {
    ++rec.event_version;
    if (store_) store_->upsert_task(rec);  // 落盘：RFID 裁决后快照变化需持久化
  }
  r.changed = changed;
  r.event_version = rec.event_version;
  r.all_final = rec.all_final();
  return r;
}

// =============================================================================
// RFID 软门控：登记托管动作
// =============================================================================
bool OrderBook::enable_rfid_gate(const std::string & task_id,
                                 const std::vector<std::string> & action_ids) {
  std::lock_guard<std::mutex> lk(mtx_);
  auto it = tasks_.find(task_id);
  if (it == tasks_.end()) return false;
  for (const auto & aid : action_ids) {
    if (!aid.empty()) it->second.rfid_gated_actions.insert(aid);
  }
  return true;
}

// =============================================================================
// RFID FINAL 超时兜底：未终结的门控动作 → UNKNOWN + RFID_UNSTABLE
// =============================================================================
OrderBook::RfidTimeoutResult OrderBook::apply_rfid_gate_timeout(const std::string & task_id) {
  RfidTimeoutResult r;
  std::lock_guard<std::mutex> lk(mtx_);
  auto it = tasks_.find(task_id);
  if (it == tasks_.end()) return r;
  r.found = true;
  TaskRecord & rec = it->second;

  bool changed = false;
  for (auto & a : rec.actions) {
    if (rec.rfid_gated_actions.find(a.action_id) == rec.rfid_gated_actions.end()) continue;
    if (a.is_final) continue;  // 已由 RFID/取消/失败终结，不重复兜底

    const TA before = a;
    a.status = TA::ST_UNKNOWN;
    a.is_final = true;
    a.unexecuted = false;
    a.error_code = err::RFID_UNSTABLE;
    enforce_quantity_invariant(a);

    if (a.status != before.status || a.success_qty != before.success_qty ||
        a.failed_qty != before.failed_qty || a.pending_qty != before.pending_qty ||
        a.unknown_qty != before.unknown_qty || a.is_final != before.is_final ||
        a.error_code != before.error_code) {
      changed = true;
      r.alarms.push_back(RfidAlarmHint{
          a.action_id, err::RFID_UNSTABLE, 2,
          "RFID FINAL 等待超时且未收到有效结算帧，动作转人工/售后: task=" + task_id +
              " action=" + a.action_id + " cabinet=" + a.cabinet_id});
    }
  }

  if (changed) {
    ++rec.event_version;
    if (store_) store_->upsert_task(rec);
  }
  r.changed = changed;
  r.event_version = rec.event_version;
  r.all_final = rec.all_final();
  return r;
}

}  // namespace core
}  // namespace app_order_task
