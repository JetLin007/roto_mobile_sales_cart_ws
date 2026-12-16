#ifndef SERVICE_STATE_MGR_CORE_STATE_MACHINE_HPP_
#define SERVICE_STATE_MGR_CORE_STATE_MACHINE_HPP_

#include <cstdint>
#include <mutex>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

// 仅取用 CartState 的 STATE_* 常量（生成头文件不含 rclcpp，符合接口裁决 D6：
// src/core 不得 include rclcpp）。常量是状态集唯一真值，避免在核心里重复定义。
#include "robot_msgs/msg/cart_state.hpp"

namespace service_state_mgr {
namespace core {

// =============================================================================
// StateMachine：整车状态机纯逻辑核心（架构 v1.2 §6.6 唯一权威状态集）
// -----------------------------------------------------------------------------
// 职责（全部不依赖 ROS / rclcpp，可在 amd64 用 gtest 直测，接口裁决 D6）：
//   1. 维护当前 system_state（8 状态：INIT/IDLE/ORDERING/MAKING/
//      REMOTE_DRIVE/OTA/FAULT/OFFLINE），常量取自 CartState。
//   2. 裁决 /state/set 请求的状态转移是否合法（合法业务转移表 + 通用降级规则）。
//   3. 自检：关键驱动心跳全部就位前停留在 INIT，拒绝一切业务态转移。
//   4. 心跳看门狗：关键驱动超时未上报 → 强制降级 FAULT（架构 §9.1）。
//
// 明确不做的事（留给 node 壳 src/node/state_mgr_node.cpp）：
//   - 不订阅 ROS topic、不发布 ROS msg、不读取系统时钟（时间由 node 注入 now_ms）。
//   - 不聚合 CartState 的遥测字段（battery/location/...），node 层组装后发布。
//
// 状态转移的触发来源：
//   - 业务节点（app_order_task / ota_app / cloud_comm / local_comm）通过
//     /state/set 显式请求转移，本核心裁决是否放行。
//   - 本核心自动触发：自检完成(INIT→IDLE)、自检失败/心跳丢失(→FAULT)。
//   - OFFLINE 是 MQTT LWT 专属态（接口裁决 D2），禁止通过 /state/set 进入，
//     正常遥测报文也不允许出现 OFFLINE（由 service_cloud_comm 拦截）。
// =============================================================================
class StateMachine {
 public:
  // 转移裁决结果：字段一一对应 robot_msgs/srv/StateSet.srv 的响应
  struct TransitionResult {
    bool accepted{false};          // 是否放行
    std::string error_code;        // 取自 ErrorCode.msg 字典（BUSY/HARDWARE_FAULT/...）
    std::string message;           // 人类可读说明，同时用作 StateGet.message
    uint8_t current_state{0};      // 裁决后的实际当前状态
  };

  // ---- 关键驱动标识（node 层把 ROS topic 映射到这些 id）----
  static constexpr const char * DRV_CHASSIS = "chassis";  // /chassis/status、/chassis/mode、/chassis/io_status
  static constexpr const char * DRV_BMS = "bms";          // /battery/status
  static constexpr const char * DRV_GPS = "gps";          // /gps/fix（可选，裁决 D3：GNSS 降为可选）

  StateMachine();

  // ---- 状态查询 ----
  uint8_t current_state() const;
  static const char * state_name(uint8_t s);  // 0..7 → "INIT".."OFFLINE"，未知返回 "UNKNOWN"
  static bool is_valid_state(uint8_t s);      // 是否在 0..7 范围内
  std::string current_message() const;        // 当前状态的可读说明

  // ---- 业务转移请求（/state/set 的核心裁决入口）----
  // requester：调用节点名（用于审计日志）；reason：转移原因（记入 message）
  TransitionResult request_transition(uint8_t target,
                                      const std::string & requester,
                                      const std::string & reason);

  // 预检：当前状态下是否允许进入 target（不实际转移），给业务节点做准入判断
  bool can_transition_to(uint8_t target) const;

  // ---- 自检与心跳看门狗 ----
  // node 在某驱动 topic 的首次回调里调用，标记该驱动"已就绪"
  void mark_driver_ready(const std::string & driver_id);
  // node 在每个驱动回调里调用，刷新最后心跳时间（now_ms 由 node 注入，UTC ms）
  void heartbeat_seen(const std::string & driver_id, int64_t now_ms);
  // 自检是否通过：所有关键驱动都已 mark_ready（对外查询，内部加锁）
  bool self_check_passed() const;
  // 周期驱动：
  //   - 仍在 INIT：自检通过 → IDLE；超过 self_check_timeout_ms 仍未通过 → FAULT
  //   - 任意态：关键驱动心跳超过 timeout_ms 未刷新 → 强制 FAULT
  // now_ms：当前时间（UTC ms）；timeout_ms：心跳超时阈值；
  // self_check_deadline_ms：自检截止时间（node 记录的启动时刻 + 超时），<=0 表示不启用截止
  void tick(int64_t now_ms, int64_t timeout_ms, int64_t self_check_deadline_ms);

  // 配置自检/心跳的关键驱动集合（默认 chassis + bms；gps 可选）
  void set_critical_drivers(const std::vector<std::string> & ids);

  // FAULT 自愈配置（模拟模式专用）：
  //   enable=false（生产默认）→ 进入 FAULT 后不自动恢复，需人工 /state/set 复位（安全）
  //   enable=true（模拟联调） → 所有关键驱动心跳持续正常超过 grace_ms 后，自动 FAULT→IDLE，
  //                              避免 DDS 偶发抖动误判后卡死，影响云端联调体验
  void set_fault_auto_recover(bool enable, int64_t grace_ms);

  // ---- 远控运动仲裁（协议 2.2.4 cmd/motion / 架构 §6.9）----
  // ENTER_REMOTE 成功进入 REMOTE_DRIVE 后登记活动会话；EXIT_REMOTE 或
  // 状态离开 REMOTE_DRIVE 时清除。纯逻辑，时间由 node 注入。
  void remote_enter(const std::string & session_id, int64_t now_ms);
  void remote_exit();
  std::string active_session_id() const;
  // 校验一帧 cmd/motion 是否放行，全部满足才返回 true 并刷新 last_seq_/last_motion_ms_：
  //   1) 当前状态必须是 REMOTE_DRIVE（状态外一律丢弃，互斥兜底）
  //   2) session_id 必须等于活动会话（非授权会话的帧丢弃）
  //   3) seq 必须严格大于上一帧（会话内单调递增，乱序/回退丢弃）
  //   4) now_ms < expire_at_ms（过期帧丢弃）
  bool admit_motion(const std::string & session_id, uint32_t seq,
                    int64_t expire_at_ms, int64_t now_ms);
  // 运动帧是否过期：处于 REMOTE_DRIVE 且距最后有效帧超过 timeout_ms，
  // 供 node 看门狗触发 500ms 强制停车（协议 2.2.4 注释要求）。
  bool motion_stale(int64_t now_ms, int64_t timeout_ms) const;

 private:
  // 通用降级规则：任意非 FAULT / 非 OFFLINE 态都允许进入 FAULT
  // （设备异常、心跳丢失、自检失败都走这条）
  bool is_panic_to_fault(uint8_t from, uint8_t to) const;
  // 合法业务转移表（不含通用降级、不含同态 no-op）
  bool is_allowed_business(uint8_t from, uint8_t to) const;
  // 加锁内部状态切换
  void set_state_unlocked(uint8_t s, const std::string & msg);
  // 已持锁时调用的自检判断（避免重复加锁导致死锁）
  bool self_check_passed_unlocked() const;

  mutable std::mutex mtx_;
  uint8_t state_{robot_msgs::msg::CartState::STATE_INIT};
  std::string message_{"初始化中，等待关键驱动就绪"};

  std::vector<std::string> critical_drivers_{DRV_CHASSIS, DRV_BMS};
  std::unordered_set<std::string> ready_drivers_;      // 已收到过至少一帧数据
  std::unordered_map<std::string, int64_t> last_hb_;   // 各驱动最后心跳时间（UTC ms）

  // FAULT 自愈（模拟模式）：fault_recover_since_ms_ 记录 FAULT 下心跳连续正常的起始时刻，
  // 0 表示尚未连续正常；心跳再次丢失则重置为 0。持续正常超过 grace 才自愈。
  bool fault_auto_recover_{false};
  int64_t fault_recover_grace_ms_{3000};
  int64_t fault_recover_since_ms_{0};

  // 远控会话与运动仲裁状态（协议 2.2.4）
  std::string active_session_id_;    // ENTER_REMOTE 登记的活动会话；空=无活动远控
  uint32_t last_motion_seq_{0};      // 会话内最后一帧有效 seq（严格递增校验基线）
  int64_t last_motion_ms_{0};        // 最后一帧有效运动帧到达时间（UTC ms）
};

}  // namespace core
}  // namespace service_state_mgr

#endif  // SERVICE_STATE_MGR_CORE_STATE_MACHINE_HPP_
