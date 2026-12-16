// =============================================================================
// state_machine.cpp — 整车状态机纯逻辑实现（架构 v1.2 §6.6）
// -----------------------------------------------------------------------------
// 本文件不含任何 ROS 客户端库头（仅引用 robot_msgs 生成的常量头），
// 满足接口裁决 D6：core 层不得依赖 ROS 运行时，保证可脱离框架独立单测。
// =============================================================================
#include "service_state_mgr/core/state_machine.hpp"

#include <set>
#include <utility>

namespace service_state_mgr {
namespace core {

// 错误码字符串取自 robot_msgs/ErrorCode.msg 字典（核心层不链接该 msg，
// 直接用字面量保持一致，避免引入依赖）。
namespace err {
constexpr const char * BUSY = "BUSY";
constexpr const char * INVALID_PARAMS = "INVALID_PARAMS";
constexpr const char * HARDWARE_FAULT = "HARDWARE_FAULT";
}  // namespace err

StateMachine::StateMachine() = default;

// ---------------------------------------------------------------------------
// 状态查询
// ---------------------------------------------------------------------------
uint8_t StateMachine::current_state() const {
  std::lock_guard<std::mutex> lk(mtx_);
  return state_;
}

std::string StateMachine::current_message() const {
  std::lock_guard<std::mutex> lk(mtx_);
  return message_;
}

const char * StateMachine::state_name(uint8_t s) {
  using C = robot_msgs::msg::CartState;
  switch (s) {
    case C::STATE_INIT:         return "INIT";
    case C::STATE_IDLE:         return "IDLE";
    case C::STATE_ORDERING:     return "ORDERING";
    case C::STATE_MAKING:       return "MAKING";
    case C::STATE_REMOTE_DRIVE: return "REMOTE_DRIVE";
    case C::STATE_OTA:          return "OTA";
    case C::STATE_FAULT:        return "FAULT";
    case C::STATE_OFFLINE:      return "OFFLINE";
    default: return "UNKNOWN";
  }
}

bool StateMachine::is_valid_state(uint8_t s) {
  return s <= robot_msgs::msg::CartState::STATE_OFFLINE;  // 0..7
}

// ---------------------------------------------------------------------------
// 合法业务转移表（架构 §6.6 状态机图）
//   INIT→IDLE          自检通过
//   IDLE→ORDERING      用户开始下单
//   IDLE→MAKING        收到 cmd/order（直跳制作，略过下单态）
//   IDLE→REMOTE_DRIVE  云端接管 ENTER_REMOTE
//   IDLE→OTA           收到 OTA 指令
//   ORDERING→IDLE      用户放弃/超时
//   ORDERING→MAKING    支付成功
//   MAKING→IDLE        制作完成
//   REMOTE_DRIVE→IDLE  云端释放
//   OTA→IDLE           升级成功/回滚完成
//   FAULT→IDLE         人工复位/自愈
// 注：任意态→FAULT 走通用降级 is_panic_to_fault，不在此表。
// ---------------------------------------------------------------------------
bool StateMachine::is_allowed_business(uint8_t from, uint8_t to) const {
  using C = robot_msgs::msg::CartState;
  static const std::set<std::pair<uint8_t, uint8_t>> kTable = {
    {C::STATE_INIT,         C::STATE_IDLE},
    {C::STATE_IDLE,         C::STATE_ORDERING},
    {C::STATE_IDLE,         C::STATE_MAKING},
    {C::STATE_IDLE,         C::STATE_REMOTE_DRIVE},
    {C::STATE_IDLE,         C::STATE_OTA},
    {C::STATE_ORDERING,     C::STATE_IDLE},
    {C::STATE_ORDERING,     C::STATE_MAKING},
    {C::STATE_MAKING,       C::STATE_IDLE},
    {C::STATE_REMOTE_DRIVE, C::STATE_IDLE},
    {C::STATE_OTA,          C::STATE_IDLE},
    {C::STATE_FAULT,        C::STATE_IDLE},
  };
  return kTable.count({from, to}) > 0;
}

bool StateMachine::is_panic_to_fault(uint8_t from, uint8_t to) const {
  using C = robot_msgs::msg::CartState;
  return to == C::STATE_FAULT && from != C::STATE_FAULT && from != C::STATE_OFFLINE;
}

// ---------------------------------------------------------------------------
// 预检：当前状态下能否进入 target（同态 / 业务表 / 通用降级 任一满足即可）
// ---------------------------------------------------------------------------
bool StateMachine::can_transition_to(uint8_t target) const {
  if (!is_valid_state(target)) return false;
  using C = robot_msgs::msg::CartState;
  if (target == C::STATE_OFFLINE) return false;  // OFFLINE 是 LWT 专属，禁止显式进入
  std::lock_guard<std::mutex> lk(mtx_);
  if (target == state_) return true;              // 同态 no-op
  if (is_allowed_business(state_, target)) return true;
  if (is_panic_to_fault(state_, target)) return true;
  return false;
}

void StateMachine::set_state_unlocked(uint8_t s, const std::string & msg) {
  state_ = s;
  message_ = msg;
}

// ---------------------------------------------------------------------------
// /state/set 裁决入口
// ---------------------------------------------------------------------------
StateMachine::TransitionResult StateMachine::request_transition(
    uint8_t target, const std::string & requester, const std::string & reason) {
  using C = robot_msgs::msg::CartState;
  TransitionResult r;

  // 1) 目标状态非法（超出 0..7）
  if (!is_valid_state(target)) {
    r.accepted = false;
    r.error_code = err::INVALID_PARAMS;
    r.message = "target_state 非法：" + std::to_string(target);
    r.current_state = current_state();
    return r;
  }
  // 2) OFFLINE 只能由 MQTT LWT 产生，禁止业务节点显式切入（裁决 D2）
  if (target == C::STATE_OFFLINE) {
    r.accepted = false;
    r.error_code = err::INVALID_PARAMS;
    r.message = "OFFLINE 为 LWT 专属态，禁止通过 /state/set 进入";
    r.current_state = current_state();
    return r;
  }

  std::lock_guard<std::mutex> lk(mtx_);
  r.current_state = state_;

  // 3) 同态请求：幂等放行（业务节点重复 set 不报错）
  if (target == state_) {
    r.accepted = true;
    r.message = "已处于 " + std::string(state_name(state_)) +
                (reason.empty() ? "" : "（" + reason + "）");
    return r;
  }

  // 4) INIT 态限制：未完成自检前，除 IDLE/FAULT 外一律拒绝
  if (state_ == C::STATE_INIT) {
    if (target == C::STATE_IDLE) {
      if (!self_check_passed_unlocked()) {
        r.accepted = false;
        r.error_code = err::BUSY;
        r.message = "自检未完成，关键驱动未就绪";
        r.current_state = state_;
        return r;
      }
      // 放行：INIT→IDLE
    } else if (target == C::STATE_FAULT) {
      // 放行：自检失败/手动判故障
    } else {
      r.accepted = false;
      r.error_code = err::BUSY;
      r.message = "INIT 态下禁止进入 " + std::string(state_name(target)) + "，请先完成自检";
      r.current_state = state_;
      return r;
    }
  }

  // 5) 通用降级 → FAULT：设备异常 / 心跳丢失
  if (is_panic_to_fault(state_, target)) {
    set_state_unlocked(target, "故障：" + (reason.empty() ? "设备异常" : reason));
    r.accepted = true;
    r.current_state = state_;
    r.message = message_;
    return r;
  }

  // 6) 合法业务转移
  if (is_allowed_business(state_, target)) {
    set_state_unlocked(
        target,
        "进入 " + std::string(state_name(target)) +
            (requester.empty() ? "" : "（请求方：" + requester + "）") +
            (reason.empty() ? "" : "，" + reason));
    r.accepted = true;
    r.current_state = state_;
    r.message = message_;
    return r;
  }

  // 7) 其余均为非法转移（如 MAKING→OTA、REMOTE_DRIVE→MAKING 等互斥冲突）
  r.accepted = false;
  r.error_code = err::BUSY;
  r.message = std::string(state_name(state_)) + " → " + state_name(target) +
              " 为非法状态转移";
  r.current_state = state_;
  return r;
}

// ---------------------------------------------------------------------------
// 自检与心跳
// ---------------------------------------------------------------------------
void StateMachine::set_critical_drivers(const std::vector<std::string> & ids) {
  std::lock_guard<std::mutex> lk(mtx_);
  critical_drivers_ = ids;
}

void StateMachine::set_fault_auto_recover(bool enable, int64_t grace_ms) {
  std::lock_guard<std::mutex> lk(mtx_);
  fault_auto_recover_ = enable;
  fault_recover_grace_ms_ = grace_ms > 0 ? grace_ms : 3000;
  fault_recover_since_ms_ = 0;
}

void StateMachine::mark_driver_ready(const std::string & driver_id) {
  std::lock_guard<std::mutex> lk(mtx_);
  ready_drivers_.insert(driver_id);
}

void StateMachine::heartbeat_seen(const std::string & driver_id, int64_t now_ms) {
  std::lock_guard<std::mutex> lk(mtx_);
  ready_drivers_.insert(driver_id);
  last_hb_[driver_id] = now_ms;
}

bool StateMachine::self_check_passed() const {
  std::lock_guard<std::mutex> lk(mtx_);
  return self_check_passed_unlocked();
}

bool StateMachine::self_check_passed_unlocked() const {
  for (const auto & d : critical_drivers_) {
    if (ready_drivers_.find(d) == ready_drivers_.end()) return false;
  }
  return !critical_drivers_.empty();
}

void StateMachine::tick(int64_t now_ms, int64_t timeout_ms,
                        int64_t self_check_deadline_ms) {
  using C = robot_msgs::msg::CartState;
  std::lock_guard<std::mutex> lk(mtx_);

  // (A0) FAULT 自愈（仅 fault_auto_recover_ 开启，模拟联调用）：
  //      进入 FAULT 后，若所有关键驱动心跳持续正常超过 grace_ms，则自动回 IDLE。
  //      心跳再次丢失则重置计时，避免抖动期误自愈。生产环境此开关关闭。
  if (state_ == C::STATE_FAULT && fault_auto_recover_) {
    bool all_ok = !critical_drivers_.empty();
    for (const auto & d : critical_drivers_) {
      auto it = last_hb_.find(d);
      if (it == last_hb_.end() || (now_ms - it->second) > timeout_ms) {
        all_ok = false;
        break;
      }
    }
    if (all_ok) {
      if (fault_recover_since_ms_ == 0) {
        fault_recover_since_ms_ = now_ms;
      } else if (now_ms - fault_recover_since_ms_ >= fault_recover_grace_ms_) {
        fault_recover_since_ms_ = 0;
        set_state_unlocked(C::STATE_IDLE, "心跳恢复正常，故障自愈（模拟模式）");
        return;
      }
    } else {
      fault_recover_since_ms_ = 0;  // 心跳又丢了，重置连续正常计时
    }
  }

  // (A) 心跳看门狗：任意关键驱动超过 timeout_ms 未刷新 → 强制 FAULT
  //     注意：INIT 态是驱动启动预热期，不在这里判丢心跳（否则驱动尚未起帧就误报故障），
  //     INIT 阶段的"驱动缺失"统一由 (B) 的自检截止时间判定。
  if (state_ != C::STATE_INIT && state_ != C::STATE_OFFLINE) {
    for (const auto & d : critical_drivers_) {
      auto it = last_hb_.find(d);
      bool lost = (it == last_hb_.end()) || ((now_ms - it->second) > timeout_ms);
      if (lost) {
        set_state_unlocked(
            C::STATE_FAULT,
            "关键驱动心跳超时：" + d + "（> " + std::to_string(timeout_ms) + "ms）");
        return;  // 已降级，本轮不再继续判断
      }
    }
  }

  // (B) INIT 自检推进
  if (state_ == C::STATE_INIT) {
    if (self_check_passed_unlocked()) {
      set_state_unlocked(C::STATE_IDLE, "自检通过，进入待机");
    } else if (self_check_deadline_ms > 0 && now_ms > self_check_deadline_ms) {
      // 列出未就绪驱动，便于排查
      std::string missing;
      for (const auto & d : critical_drivers_) {
        if (ready_drivers_.find(d) == ready_drivers_.end()) {
          if (!missing.empty()) missing += ",";
          missing += d;
        }
      }
      set_state_unlocked(C::STATE_FAULT, "自检超时失败，未就绪驱动：" + missing);
    }
  }
}

// ---------------------------------------------------------------------------
// 远控会话与运动仲裁（协议 2.2.4 cmd/motion / 架构 §6.9）
// ---------------------------------------------------------------------------
void StateMachine::remote_enter(const std::string & session_id, int64_t now_ms) {
  std::lock_guard<std::mutex> lk(mtx_);
  active_session_id_ = session_id;
  last_motion_seq_ = 0;      // 新会话重置序号基线（首帧 seq>=1 即可通过）
  last_motion_ms_ = now_ms;  // 以进入时刻作为首帧基准，避免立即被判过期
}

void StateMachine::remote_exit() {
  std::lock_guard<std::mutex> lk(mtx_);
  active_session_id_.clear();
  last_motion_seq_ = 0;
  last_motion_ms_ = 0;
}

std::string StateMachine::active_session_id() const {
  std::lock_guard<std::mutex> lk(mtx_);
  return active_session_id_;
}

bool StateMachine::admit_motion(const std::string & session_id, uint32_t seq,
                                int64_t expire_at_ms, int64_t now_ms) {
  using C = robot_msgs::msg::CartState;
  std::lock_guard<std::mutex> lk(mtx_);
  // 1) 仅 REMOTE_DRIVE 态放行运动帧（互斥兜底：制作/OTA/故障期间一律丢弃）
  if (state_ != C::STATE_REMOTE_DRIVE) return false;
  // 2) 会话必须匹配活动会话
  if (session_id.empty() || session_id != active_session_id_) return false;
  // 3) seq 严格大于上一帧（单调递增；乱序/回退/重复丢弃）
  if (seq <= last_motion_seq_) return false;
  // 4) 未过期
  if (expire_at_ms > 0 && now_ms >= expire_at_ms) return false;
  last_motion_seq_ = seq;
  last_motion_ms_ = now_ms;
  return true;
}

bool StateMachine::motion_stale(int64_t now_ms, int64_t timeout_ms) const {
  using C = robot_msgs::msg::CartState;
  std::lock_guard<std::mutex> lk(mtx_);
  if (state_ != C::STATE_REMOTE_DRIVE) return false;
  if (active_session_id_.empty()) return false;
  if (last_motion_ms_ <= 0) return true;  // 进入后从未收到有效帧 → 视为过期
  return (now_ms - last_motion_ms_) > timeout_ms;
}

}  // namespace core
}  // namespace service_state_mgr
