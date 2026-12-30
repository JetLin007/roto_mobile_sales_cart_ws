#ifndef APP_AUTO_NAV_AUTO_NAV_LOGIC_HPP_
#define APP_AUTO_NAV_AUTO_NAV_LOGIC_HPP_

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string>

// =============================================================================
// AutoNavLogic：自动驾驶编排的纯逻辑核心（不依赖 ROS / rclcpp，可 gtest 直测）
// -----------------------------------------------------------------------------
// 职责：
//   - 维护接管状态机 IDLE / ARMING / ACTIVE / FAULT
//   - 对算法下发的速度做安全限幅（linear_x / angular_z）
//   - 算法心跳看门狗：超过 heartbeat_timeout_ms 无有效心跳 → FAULT 停车
//   - 底盘失能（estop / offline / parked）→ FAULT 停车
//   - 遥控 RC 抢占：active_source==SRC_RC 时暂停转发算法帧（让 RC 接管）
//   - 云端远控抢占：/motion/command 在 takeover_timeout_ms 内有新帧时暂停转发
//     （云端远控与 auto 同属 SRC_CLOUD，须直接检测云端输入才能抢占 auto 的 50Hz 帧）
//
// 明确不做：
//   - 不读时钟（时间由 node 注入 now_ms）、不发布 ROS 消息
//   - 不做 state_mgr 已有的仲裁（RC>云端/auto 的优先级合并在 state_mgr 完成）
// =============================================================================
namespace app_auto_nav {
namespace core {

class AutoNavLogic {
 public:
  // 接管状态
  static constexpr uint8_t ST_IDLE = 0;
  static constexpr uint8_t ST_ARMING = 1;
  static constexpr uint8_t ST_ACTIVE = 2;
  static constexpr uint8_t ST_FAULT = 3;

  // 限速参数（可被 node 用参数覆盖）
  struct Limits {
    float max_linear_x{1.0f};    // m/s，前向最大（默认保守 1.0，实车可调）
    float min_linear_x{-0.5f};   // m/s，后向最大
    float max_angular_z{1.0f};   // rad/s
  };

  // 算法提议的一帧速度（node 从 /auto/cmd_vel 转换而来）
  struct Proposal {
    float linear_x{0.0f};
    float angular_z{0.0f};
    bool enable{true};
    int64_t expire_at_ms{0};     // 算法帧自带过期时刻；<=now 视为过期
  };

  AutoNavLogic() = default;

  void set_limits(const Limits& lim) { lim_ = lim; }
  const Limits& limits() const { return lim_; }

  uint8_t state() const { return state_; }
  const std::string& reason() const { return reason_; }

  // 事件：算法请求接管 / 退出
  void on_arm_request(int64_t now_ms) {
    if (state_ == ST_ACTIVE || state_ == ST_ARMING) return;
    state_ = ST_ARMING;
    reason_ = "arm_requested";
    arm_req_ms_ = now_ms;
  }
  void on_disarm_request() {
    if (state_ == ST_IDLE) return;
    state_ = ST_IDLE;
    reason_ = "disarmed";
  }

  // 事件：收到算法速度提议（每帧都喂，node 决定 ACTIVE 才输出）
  void on_proposal(const Proposal& p) { last_proposal_ = p; }

  // 事件：算法心跳 /auto/heartbeat 到达
  void on_heartbeat(int64_t now_ms) { last_hb_ms_ = now_ms; }

  // 事件：底盘回传就绪快照（由 node 从 /chassis/status 填充）
  void on_chassis_snapshot(bool online, bool estop, bool parked) {
    chassis_online_ = online;
    chassis_estop_ = estop;
    chassis_parked_ = parked;
  }

  // 事件：当前仲裁实际生效的运动来源（state_mgr 透传的 /cmd_vel.source）
  //   用于 RC 抢占判定：SRC_RC=3 时暂停转发算法帧
  void on_active_source(uint8_t src) { active_source_ = src; }

  // 事件：云端远控原始帧到达（node 从 /motion/command 喂入）。
  // 记录到达时刻，用于"云端远控抢占自动驾驶"判定。
  void on_cloud_remote_frame(int64_t now_ms) { last_cloud_remote_ms_ = now_ms; }

  // 判定云端远控是否正在抢占（最近 takeover_timeout_ms 内有云端远控帧）
  bool cloud_remote_active(int64_t now_ms, int64_t takeover_timeout_ms) const {
    return last_cloud_remote_ms_ > 0 &&
           (now_ms - last_cloud_remote_ms_) < takeover_timeout_ms;
  }

  // 判定底盘是否就绪
  bool chassis_ready() const {
    return chassis_online_ && !chassis_estop_ && !chassis_parked_;
  }
  bool heartbeat_alive(int64_t now_ms, int64_t timeout_ms) const {
    return last_hb_ms_ > 0 && (now_ms - last_hb_ms_) < timeout_ms;
  }

  // 每周期 tick：推进状态机，输出一帧最终下发到底盘的速度（限幅后）。
  // 返回 true 表示应当向 /cmd_vel 转发一帧算法帧；false 表示该周期不转发
  //（node 此时不应额外发停车——state_mgr 的 500ms 运动看门狗已兜底停车）。
  bool tick(int64_t now_ms, int64_t heartbeat_timeout_ms,
            int64_t takeover_timeout_ms,
            float& out_linear_x, float& out_angular_z) {
    out_linear_x = 0.0f;
    out_angular_z = 0.0f;

    // ---- 进入/退出 ACTIVE 的判定 ----
    if (state_ == ST_ARMING) {
      if (!heartbeat_alive(now_ms, heartbeat_timeout_ms)) {
        // 接管前算法心跳尚未就绪，保持 ARMING 等待
        reason_ = "arming_wait_heartbeat";
        return false;
      }
      if (!chassis_ready()) {
        enter_fault("chassis_not_ready_on_arm");
        return false;
      }
      state_ = ST_ACTIVE;
      reason_ = "active";
    }

    // ---- ACTIVE 期间的失效检测 ----
    if (state_ == ST_ACTIVE) {
      if (!heartbeat_alive(now_ms, heartbeat_timeout_ms)) {
        enter_fault("algorithm_heartbeat_lost");
        return false;
      }
      if (!chassis_ready()) {
        enter_fault("chassis_not_ready");
        return false;
      }
      // RC 抢占：当前仲裁生效源是遥控时，暂停转发算法帧（让 RC 接管）
      if (active_source_ == 3 /*SRC_RC*/) {
        reason_ = "rc_takeover";
        return false;
      }
      // 云端远控抢占：/motion/command 在 takeover_timeout_ms 内有新帧，暂停转发算法帧。
      // auto 以 50Hz 持续发帧会覆盖低频云端远控，必须主动让位。
      if (cloud_remote_active(now_ms, takeover_timeout_ms)) {
        reason_ = "cloud_remote_takeover";
        return false;
      }
      // 算法帧过期：不转发，state_mgr 看门狗会停车
      if (last_proposal_.expire_at_ms > 0 &&
          now_ms >= last_proposal_.expire_at_ms) {
        reason_ = "proposal_expired";
        return false;
      }
      // 限幅输出
      out_linear_x = clamp(last_proposal_.linear_x,
                           lim_.min_linear_x, lim_.max_linear_x);
      out_angular_z = clamp(last_proposal_.angular_z,
                            -lim_.max_angular_z, lim_.max_angular_z);
      if (!last_proposal_.enable) {
        out_linear_x = 0.0f;
        out_angular_z = 0.0f;
      }
      return true;
    }

    // FAULT / IDLE 不转发
    return false;
  }

 private:
  void enter_fault(const std::string& reason) {
    state_ = ST_FAULT;
    reason_ = reason;
  }
  static float clamp(float v, float lo, float hi) {
    return std::min(std::max(v, lo), hi);
  }

  Limits lim_;
  uint8_t state_{ST_IDLE};
  std::string reason_{"idle"};

  Proposal last_proposal_;
  int64_t last_hb_ms_{0};
  int64_t arm_req_ms_{0};
  bool chassis_online_{false};
  bool chassis_estop_{false};
  bool chassis_parked_{false};
  uint8_t active_source_{0};
  int64_t last_cloud_remote_ms_{0};   // 最近一次 /motion/command 云端远控帧时刻
};

}  // namespace core
}  // namespace app_auto_nav

#endif  // APP_AUTO_NAV_AUTO_NAV_LOGIC_HPP_
