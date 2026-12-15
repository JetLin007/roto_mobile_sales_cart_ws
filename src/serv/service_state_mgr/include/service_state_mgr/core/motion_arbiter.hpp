#ifndef SERVICE_STATE_MGR_CORE_MOTION_ARBITER_HPP_
#define SERVICE_STATE_MGR_CORE_MOTION_ARBITER_HPP_

#include <cstdint>
#include <mutex>
#include <string>

// =============================================================================
// MotionArbiter：多源运动指令仲裁纯逻辑核心（架构 v1.2 §6.2 指令仲裁）
// -----------------------------------------------------------------------------
// 职责（不依赖 ROS / rclcpp，可 gtest 直测，接口裁决 D6）：
//   - 缓存各路来源的最新一帧运动指令（SRC_ALARM / SRC_RC / SRC_CLOUD / SRC_LOCAL）
//   - 按优先级选出当前应下发的一帧：优先级高的来源只要"未过期"就覆盖低优先级
//   - 无任何有效帧（全部过期 / 无来源）→ 返回 false，由 node 壳发停车兜底
//
// 优先级（取自 robot_msgs/CmdVel.msg 注释，数值越大优先级越高）：
//   SRC_ALARM(4) 防撞限速/急停  >  SRC_RC(3) 2.4G 遥控
//   > SRC_CLOUD(2) 云端远控  >  SRC_LOCAL(1) 本地业务  >  SRC_NONE(0)
//
// 有效性：now_ms < expire_at_ms（帧未过期）。过期即视为该来源失效。
// 遥控驱动(driver_remote_24g)在信号丢失时会主动发 enable=false 的帧，
// 因此 RC 源失效时 arbiter 选中的就是停车帧——安全联锁在驱动层已闭环。
//
// 明确不做：不读时钟（时间由 node 注入 now_ms）、不发布 ROS 消息、
//   不做云端会话/seq 门禁（那是 StateMachine::admit_motion 的职责，
//   node 在 feed 给 arbiter 之前先过 admit）。
// =============================================================================
namespace service_state_mgr {
namespace core {

class MotionArbiter {
 public:
  // 与 robot_msgs/CmdVel.source 常量保持一致（core 层不依赖消息头，独立定义）
  static constexpr uint8_t SRC_NONE = 0;
  static constexpr uint8_t SRC_LOCAL = 1;
  static constexpr uint8_t SRC_CLOUD = 2;
  static constexpr uint8_t SRC_RC = 3;
  static constexpr uint8_t SRC_ALARM = 4;

  // 一帧运动指令快照（node 从 CmdVel 转换而来；header 字段用于透传）
  struct Frame {
    uint8_t source{SRC_NONE};
    float linear_x{0.0f};
    float linear_y{0.0f};
    float angular_z{0.0f};
    bool enable{false};
    uint32_t seq{0};
    int64_t expire_at_ms{0};       // 帧过期时刻（UTC ms）；<= now 即失效
    std::string control_session_id;
    // ProtocolHeader 透传字段
    std::string msg_id;
    int64_t timestamp_ms{0};
    std::string protocol_version;
    std::string cart_id;
  };

  MotionArbiter();

  // 缓存某来源的最新帧（同 source 后到覆盖先到）
  void feed(const Frame& f);
  // 清除某来源（如 EXIT_REMOTE 清云端会话时调用）
  void clear_source(uint8_t source);
  // 清除全部来源
  void clear_all();

  // 选出当前应下发的帧：最高优先级且未过期的来源。
  // 有有效帧返回 true 并写入 out；无有效帧返回 false（node 应发停车）。
  bool select(int64_t now_ms, Frame& out) const;

  // 当前缓存的最高优先级来源（用于日志/调试），无有效帧返回 SRC_NONE
  uint8_t active_source(int64_t now_ms) const;

 private:
  static bool is_still_valid(const Frame& f, int64_t now_ms) {
    return f.expire_at_ms > now_ms;
  }

  mutable std::mutex mtx_;
  Frame latest_[5];  // 下标即 source（0..4）；只存 SRC_NONE..SRC_ALARM
};

}  // namespace core
}  // namespace service_state_mgr

#endif  // SERVICE_STATE_MGR_CORE_MOTION_ARBITER_HPP_
