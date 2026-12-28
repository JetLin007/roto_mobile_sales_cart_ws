// =============================================================================
// order_task_node.cpp — 订单/任务编排 ROS 壳（架构 v1.2 §6.1 / §6.7，协议 v1.3）
// -----------------------------------------------------------------------------
// 分层（接口裁决 D6）：本文件只做 ROS 适配——
//   - 订阅 /order/command、/order/cancel、/task/query（来自 cloud/local 桥）
//   - 客户端调用 /state/get、/state/set（Phase 2 service_state_mgr）
//   - 发布 /cmd/ack、/task/event（单一事实源，cloud/local 两桥各订阅一份）
//   - 驱动 IActionExecutor（当前注入 SimulatedExecutor，硬件就绪后换真实执行器）
//   所有业务裁决（查重/墓碑/过期/取消三态/数量恒等）都在 core/order_book 里，
//   本文件不写状态分支。
//
// 订单主流程（§6.1）：
//   cmd/order → 查重/墓碑/过期 → cmd/ack(RECEIVED) → /state/get(仅 IDLE 接单)
//             → /state/set(MAKING) → 并行执行 actions → task/event(递增版本)
//             → 全部终态 → /state/set(IDLE)
// 状态非 IDLE 时接单 → cmd/ack(FAILED, BUSY, retryable=true)，云端可重试。
// =============================================================================
#include "rclcpp/rclcpp.hpp"
#include "app_order_task/core/action_executor.hpp"
#include "app_order_task/core/order_book.hpp"
#include "app_order_task/core/sqlite_store.hpp"

#include "robot_msgs/msg/alarm_event.hpp"
#include "robot_msgs/msg/cancel_result.hpp"
#include "robot_msgs/msg/cart_state.hpp"
#include "robot_msgs/msg/command_ack.hpp"
#include "robot_msgs/msg/order_action.hpp"
#include "robot_msgs/msg/device_command.hpp"
#include "robot_msgs/msg/rfid_diff.hpp"
#include "robot_msgs/msg/rfid_inventory.hpp"
#include "robot_msgs/msg/rfid_session.hpp"
#include "robot_msgs/msg/local_order_cancel.hpp"
#include "robot_msgs/msg/local_order_start.hpp"
#include "robot_msgs/msg/order_cancel.hpp"
#include "robot_msgs/msg/order_command.hpp"
#include "robot_msgs/msg/task_event.hpp"
#include "robot_msgs/msg/task_query.hpp"
#include "robot_msgs/srv/state_get.hpp"
#include "robot_msgs/srv/state_set.hpp"
#include "robot_msgs/srv/gpio_lock.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <set>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

using robot_msgs::msg::CommandAck;
using robot_msgs::msg::DeviceCommand;
using robot_msgs::msg::LocalOrderCancel;
using robot_msgs::msg::RfidDiff;
using robot_msgs::msg::RfidInventory;
using robot_msgs::msg::RfidSession;
using robot_msgs::msg::LocalOrderStart;
using robot_msgs::msg::OrderCancel;
using robot_msgs::msg::OrderCommand;
using robot_msgs::msg::TaskEvent;
using robot_msgs::msg::TaskQuery;
using robot_msgs::srv::GpioLock;
using robot_msgs::srv::StateGet;
using robot_msgs::srv::StateSet;
namespace core = app_order_task::core;

class OrderTaskNode : public rclcpp::Node {
 public:
  OrderTaskNode() : Node("order_task") {
    // ---- 参数 ----
    this->declare_parameter("cart_id", "cart-0000001");
    this->declare_parameter("executor_tick_ms", 100);  // 模拟执行器推进步长
    cart_id_ = this->get_parameter("cart_id").as_string();
    const int tick_ms = this->get_parameter("executor_tick_ms").as_int();

    // ---- 订单异常模拟（联调用，默认关闭）----
    // sim_fail_all_actions=true：整订单所有动作必定 FAILED（外设坏了全部不出货）
    // sim_fail_random_prob∈[0,1]：每个动作独立概率 FAILED（偶发故障联调）
    // sim_fail_action_ids：指定 action_id 列表强制 FAILED（细粒度）
    this->declare_parameter<bool>("sim_fail_all_actions", false);
    this->declare_parameter<double>("sim_fail_random_prob", 0.0);
    // 注意：必须显式 std::vector<std::string>{}，不能用裸 {}——
    // 否则 rclcpp 把 {} 当 initializer_list，参数类型不注册，节点启动即抛
    // UninitializedStaticallyTypedParameterException 崩溃。
    this->declare_parameter<std::vector<std::string>>("sim_fail_action_ids",
                                                       std::vector<std::string>{});
    const bool fail_all = this->get_parameter("sim_fail_all_actions").as_bool();
    const double fail_prob = this->get_parameter("sim_fail_random_prob").as_double();
    const auto fail_ids = this->get_parameter("sim_fail_action_ids").as_string_array();

    // ---- 模拟咖啡制作时长（联调演示时序）----
    // 收到咖啡订单后立即上报 EXECUTING(progress=10, stage=making)，
    // 经过 sim_make_ms 再上报 PRODUCED(progress=100, stage=done, 带取餐码)。
    // 默认 10000ms = 10 秒；设为 0 可恢复亚秒级快速自动化测试节奏。
    this->declare_parameter("sim_make_ms", 10000);
    const int64_t sim_make_ms = this->get_parameter("sim_make_ms").as_int();

    // ---- 动态配置（config/update 热更新，无需重启）----
    // allowed_skus：SKU 售卖白名单，空数组=不限制；非空时非白名单 SKU 订单直接拒单。
    this->declare_parameter<std::vector<std::string>>("allowed_skus",
                                                       std::vector<std::string>{});

    // ---- RFID 真实驱动开关 ----
    // false（默认，仿真/无 RFID 环境）：解锁后发内置 mock RfidInventory 到 /cloud/rfid；
    // true（板端 launch_board）：解锁后发 RfidSession 到 /rfid/session/start，
    //   由 driver_rfid 节点完成真实盘存、差异计算并发布 /cloud/rfid 最终帧。
    this->declare_parameter<bool>("rfid_external_enabled", false);
    rfid_external_enabled_ = this->get_parameter("rfid_external_enabled").as_bool();

    // ---- RFID 软门控（阶段二）----
    // rfid_settlement_gate_enabled=true（默认）：柜类 ACTION_UNLOCK 动作的数量与终态
    // 以 RFID FINAL 权威裁决为准；执行器回流的 UNLOCKED/DOOR_CLOSED/PICKED_UP 仅刷新
    // 进度，不提前结算 success/is_final。false=回退阶段一行为（执行器回流即可终态，
    // RFID FINAL 仍做权威覆盖）。
    this->declare_parameter<bool>("rfid_settlement_gate_enabled", true);
    rfid_gate_enabled_ = this->get_parameter("rfid_settlement_gate_enabled").as_bool();
    // FINAL 兜底超时：从接单起计时，超时仍未终结的门控动作置 UNKNOWN+RFID_UNSTABLE
    // 并告警，避免读写器静默（基线失败/FINAL 五轮全败时驱动不发结算帧）导致任务挂死。
    // 真实驱动会话默认 30s 窗口 + 5 轮确认（单轮约 3s），故默认 60s。
    this->declare_parameter<double>("rfid_final_timeout_sec", 60.0);
    rfid_final_timeout_ms_ = static_cast<int64_t>(
        this->get_parameter("rfid_final_timeout_sec").as_double() * 1000.0);

    // ---- 门锁驱动开关（driver_gpio /gpio/lock）----
    // true（板端 launch_board 默认）：FORCE_UNLOCK（维护开柜）与柜类 ACTION_UNLOCK
    //   履约都调用 driver_gpio 真实开锁；false（纯 sim/单测）：保持原模拟 ACK/时序。
    this->declare_parameter<bool>("gpio_lock_enabled", false);
    gpio_lock_enabled_ = this->get_parameter("gpio_lock_enabled").as_bool();
    this->declare_parameter<std::string>("gpio_lock_service", "/gpio/lock");
    const std::string gpio_service = this->get_parameter("gpio_lock_service").as_string();

    // ---- 发布者 ----
    pub_ack_ = this->create_publisher<CommandAck>("/cmd/ack", 10);
    pub_event_ = this->create_publisher<TaskEvent>("/task/event", 10);
    // /cloud/rfid：解锁完成后的模拟盘点 → service_cloud_comm 转 rfid/inventory
    pub_rfid_ = this->create_publisher<RfidInventory>("/cloud/rfid", 10);
    // /rfid/session/start：真实 RFID 驱动的盘点会话触发（仅 rfid_external_enabled=true 时发）
    pub_rfid_session_ = this->create_publisher<RfidSession>("/rfid/session/start", 10);
    // /cloud/alarm：RFID 结算类异常告警（协议 2.2.15 alarm/notify，cloud bridge 订阅
    // /cloud/alarm 与兼容旧 /alarm；确定性 alarm_id 供云端去重）。
    pub_alarm_ = this->create_publisher<robot_msgs::msg::AlarmEvent>("/cloud/alarm", 10);

    // ---- 订阅者 ----
    sub_order_ = this->create_subscription<OrderCommand>(
        "/order/command", 10,
        std::bind(&OrderTaskNode::on_order, this, std::placeholders::_1));
    sub_cancel_ = this->create_subscription<OrderCancel>(
        "/order/cancel", 10,
        std::bind(&OrderTaskNode::on_cancel, this, std::placeholders::_1));
    sub_query_ = this->create_subscription<TaskQuery>(
        "/task/query", 10,
        std::bind(&OrderTaskNode::on_query, this, std::placeholders::_1));
    // 本地 Kiosk UI 意图（协议 v1.3 §3.2.3/§3.2.4，来自 service_local_comm 内网桥）：
    //   local/order/start  = 用户进入点单界面 → 切 ORDERING（互斥拦截云端单/运动/OTA）
    //   local/order/cancel = 用户退出/取消 UI → 若无活动任务则回 IDLE
    // 注意：已支付的本地订单由 APK 调云端，再由云端 cmd/order 下发（同一条主链路），
    //       这两个 topic 只是"意图信号"，不携带 actions。
    sub_local_start_ = this->create_subscription<LocalOrderStart>(
        "/local/order/start", 10,
        std::bind(&OrderTaskNode::on_local_start, this, std::placeholders::_1));
    sub_local_cancel_ = this->create_subscription<LocalOrderCancel>(
        "/local/order/cancel", 10,
        std::bind(&OrderTaskNode::on_local_cancel, this, std::placeholders::_1));
    // 设备命令（协议 2.2.5 cmd/device）：处理 SET_TEMPERATURE / FORCE_UNLOCK / STOP，
    // 模拟执行后回 cmd/device ACK；ENTER/EXIT_REMOTE 由 state_mgr 处理并回 ACK。
    sub_device_ = this->create_subscription<DeviceCommand>(
        "/device/command", 10,
        std::bind(&OrderTaskNode::on_device, this, std::placeholders::_1));
    // RFID 最终盘点帧（driver_rfid 真实盘存或本节点 mock 回环均发布到 /cloud/rfid）：
    // 仅 is_final=true 进入账本权威裁决，中间帧在此直接丢弃。
    sub_rfid_inventory_ = this->create_subscription<RfidInventory>(
        "/cloud/rfid", 10,
        std::bind(&OrderTaskNode::on_rfid_inventory, this, std::placeholders::_1));

    // ---- 服务客户端 ----
    // 独立节点 svc_node_ 仅用于同步调用 /state/get|set：回调里不能对主节点
    // 调 spin_until_future_complete（主节点已被 MultiThreadedExecutor 持有，
    // 再临时 add 同一节点会抛 "already been added to an executor"，cyclonedds
    // 下必现崩溃）。用独立节点做临时 executor 的 add 对象即可规避。
    svc_node_ = std::make_shared<rclcpp::Node>("order_task_svc_client");
    cli_get_ = svc_node_->create_client<StateGet>("/state/get");
    cli_set_ = svc_node_->create_client<StateSet>("/state/set");
    gpio_lock_client_ = this->create_client<GpioLock>(gpio_service);

    // ---- 执行器（模拟；硬件就绪后换 PeripheralCmd 客户端实现）----
    // 注入订单异常模拟参数，联调时可按需开启；生产 launch_board 不传即默认全成功。
    core::SimulatedExecutor::Timing t;
    t.make_ms = sim_make_ms;  // 咖啡制作耗时（默认 10s，见 sim_make_ms 参数）
    executor_ = std::make_shared<core::SimulatedExecutor>(
        t, fail_ids, fail_all, fail_prob);
    RCLCPP_INFO(this->get_logger(),
                "[SIM MODE] executor timings: make=%lldms unlock=%lldms close=%lldms pickup=%lldms",
                static_cast<long long>(t.make_ms),
                static_cast<long long>(t.unlock_ms),
                static_cast<long long>(t.close_ms),
                static_cast<long long>(t.pickup_ms));
    if (fail_all || fail_prob > 0.0 || !fail_ids.empty()) {
      RCLCPP_WARN(this->get_logger(),
                  "[SIM MODE] order_task anomaly simulation ENABLED: "
                  "fail_all=%d fail_prob=%.2f fail_ids=%zu",
                  fail_all, fail_prob, fail_ids.size());
    }
    exec_timer_ = this->create_wall_timer(
        std::chrono::milliseconds(tick_ms),
        std::bind(&OrderTaskNode::executor_tick, this));

    // ---- SQLite 持久化（架构 §9.1：崩溃恢复 + cmd/query 对账）----
    // 路径可由 ROS 参数覆盖；默认 /var/lib/roto 需在运行镜像里保证可写。
    const std::string db_path =
        this->declare_parameter<std::string>("sqlite_db_path", "/var/lib/roto/book.db");
    if (sqlite_store_.open(db_path)) {
      book_.attach_store(&sqlite_store_);
      if (book_.restore_from_store()) {
        RCLCPP_INFO(this->get_logger(),
                    "账本已从 SQLite 恢复（task_count=%zu, db=%s）",
                    book_.size(), db_path.c_str());
      } else {
        RCLCPP_WARN(this->get_logger(),
                    "账本恢复失败（空库或无快照），以空内存账本启动: %s",
                    db_path.c_str());
      }
    } else {
      RCLCPP_ERROR(this->get_logger(),
                   "SQLite 打开失败，降级为纯内存账本（崩溃后丢失对账）: %s",
                   db_path.c_str());
    }

    RCLCPP_INFO(this->get_logger(), "order_task started: cart_id=%s", cart_id_.c_str());
  }

 private:
  int64_t now_ms() const { return this->now().nanoseconds() / 1'000'000; }
  std::string gen_msg_id() { return cart_id_ + "-order-" + std::to_string(++seq_); }

  // -------------------------------------------------------------------------
  // 发布 cmd/ack（统一封装，字段对齐协议 2.2.4）
  // -------------------------------------------------------------------------
  void publish_ack(const std::string & ack_msg_id, const std::string & ack_topic,
                   uint8_t status, const std::vector<robot_msgs::msg::CancelResult> & cancels,
                   uint8_t query_result, bool retryable,
                   const std::string & task_id = "", const std::string & error_code = "") {
    CommandAck a;
    a.header.msg_id = gen_msg_id();
    a.header.timestamp_ms = now_ms();
    a.header.protocol_version = "1.3";
    a.header.cart_id = cart_id_;
    a.ack_msg_id = ack_msg_id;
    a.ack_topic = ack_topic;
    a.status = status;
    a.task_id = task_id;
    a.query_result = query_result;
    a.cancel_results = cancels;
    a.error_code = error_code;
    a.retryable = retryable;
    // unexecuted：整 ack 的 unexecuted 语义对 ack 本身无意义，置 false；
    // 具体动作的 unexecuted 在 cancel_results 内表达。
    a.unexecuted = false;
    pub_ack_->publish(a);
  }

  // 发布 task/event 全量快照（协议 2.2.7：每次全量 + 递增版本）
  void publish_event(const std::string & task_id, const std::string & query_msg_id) {
    TaskEvent ev;
    if (!book_.build_event(task_id, query_msg_id, ev)) return;
    ev.header.msg_id = gen_msg_id();
    ev.header.timestamp_ms = now_ms();
    ev.header.protocol_version = "1.3";
    ev.header.cart_id = cart_id_;
    pub_event_->publish(ev);
  }

  // -------------------------------------------------------------------------
  // /state/get 同步调用（MultiThreadedExecutor 下不阻塞执行器线程）
  // -------------------------------------------------------------------------
  bool get_state(uint8_t & out_state) {
    auto req = std::make_shared<StateGet::Request>();
    auto fut = cli_get_->async_send_request(req);
    if (rclcpp::spin_until_future_complete(svc_node_, fut,
                                           std::chrono::seconds(2)) !=
        rclcpp::FutureReturnCode::SUCCESS) {
      RCLCPP_ERROR(this->get_logger(), "/state/get 调用超时/失败");
      return false;
    }
    out_state = fut.get()->system_state;
    return true;
  }

  // /state/set 同步调用，返回是否接受
  bool set_state(uint8_t target, const std::string & reason) {
    auto req = std::make_shared<StateSet::Request>();
    req->target_state = target;
    req->requester = "order_task";
    req->reason = reason;
    auto fut = cli_set_->async_send_request(req);
    if (rclcpp::spin_until_future_complete(svc_node_, fut,
                                           std::chrono::seconds(2)) !=
        rclcpp::FutureReturnCode::SUCCESS) {
      RCLCPP_ERROR(this->get_logger(), "/state/set 调用超时/失败");
      return false;
    }
    return fut.get()->accepted;
  }

  // -------------------------------------------------------------------------
  // 订单受理（cmd/order → /order/command）
  // -------------------------------------------------------------------------
  void on_order(const OrderCommand::SharedPtr cmd) {
    const int64_t now = now_ms();
    const std::string & ack_id = cmd->header.msg_id;

    // 动态配置：allowed_skus 白名单（空=不限制）。非白名单 SKU 直接拒单，不进账本。
    // 热更新：config_node 远程 set allowed_skus，下一笔订单即生效，无需重启。
    std::vector<std::string> allowed_skus;
    this->get_parameter("allowed_skus", allowed_skus);
    if (!allowed_skus.empty()) {
      for (const auto & act : cmd->actions) {
        if (std::find(allowed_skus.begin(), allowed_skus.end(), act.sku) ==
            allowed_skus.end()) {
          RCLCPP_WARN(this->get_logger(),
                      "order rejected: sku '%s' not in allowed_skus whitelist (task=%s)",
                      act.sku.c_str(), cmd->task_id.c_str());
          publish_ack(ack_id, "cmd/order", CommandAck::ACK_FAILED, {},
                      CommandAck::QR_NONE, false, cmd->task_id, "SKU_NOT_ALLOWED");
          return;
        }
      }
    }

    auto acc = book_.record_order(*cmd, now);

    switch (acc.outcome) {
      case core::OrderBook::AcceptOutcome::TOMBSTONED:
        // 取消先于订单到达：拒绝执行
        publish_ack(ack_id, "cmd/order", CommandAck::ACK_FAILED, {},
                    CommandAck::QR_NONE, false, cmd->task_id, acc.error_code);
        publish_event(cmd->task_id, "");
        return;
      case core::OrderBook::AcceptOutcome::EXPIRED:
        // 已过最晚启动时刻：拒绝执行
        publish_ack(ack_id, "cmd/order", CommandAck::ACK_FAILED, {},
                    CommandAck::QR_NONE, false, cmd->task_id, acc.error_code);
        publish_event(cmd->task_id, "");
        return;
      case core::OrderBook::AcceptOutcome::DUPLICATE:
        // 幂等重试：不重复执行，重发当前全量快照供云端对账
        publish_event(cmd->task_id, "");
        publish_ack(ack_id, "cmd/order", CommandAck::ACK_SUCCESS, {},
                    CommandAck::QR_NONE, false, cmd->task_id);
        return;
      case core::OrderBook::AcceptOutcome::ACCEPTED:
        break;
    }

    // 1) 立即回 RECEIVED（协议 2.2.4：收到即回执，异步处理后续）
    publish_ack(ack_id, "cmd/order", CommandAck::ACK_RECEIVED, {},
                CommandAck::QR_NONE, true, cmd->task_id);

    // 2) 状态门禁：IDLE 或 ORDERING 允许接单 → MAKING（架构 §6.6）
    //    - IDLE：云端直接下单（无本地会话）
    //    - ORDERING：本地用户已进入点单界面（local/order/start 触发），
    //      其支付成功后的 cmd/order 在此被接受并切 MAKING，即"支付成功→MAKING"。
    //    其余态（INIT/MAKING/REMOTE_DRIVE/OTA/FAULT）禁止接单 → BUSY 可重试。
    //    "ORDERING 禁止接新单"由 state_mgr 保证：ORDERING 只能从 IDLE 进入，
    //    无法并行开启第二个本地会话；这里放行的是当前会话的支付订单。
    uint8_t st = 0;
    if (!get_state(st) ||
        (st != robot_msgs::msg::CartState::STATE_IDLE &&
         st != robot_msgs::msg::CartState::STATE_ORDERING)) {
      publish_ack(ack_id, "cmd/order", CommandAck::ACK_FAILED, {},
                  CommandAck::QR_NONE, true, cmd->task_id, "BUSY");
      publish_event(cmd->task_id, "");  // 账本仍为 QUEUED，云端可重试
      RCLCPP_WARN(this->get_logger(),
                  "task %s rejected: not IDLE/ORDERING (state=%d), BUSY retryable",
                  cmd->task_id.c_str(), st);
      return;
    }

    // 3) /state/set(MAKING)：进入制作态（互斥：制作中禁止接单/运动/OTA）
    if (!set_state(robot_msgs::msg::CartState::STATE_MAKING,
                   "订单 " + cmd->task_id + " 开始制作")) {
      publish_ack(ack_id, "cmd/order", CommandAck::ACK_FAILED, {},
                  CommandAck::QR_NONE, true, cmd->task_id, "BUSY");
      publish_event(cmd->task_id, "");
      return;
    }

    // 4) 发布初始全量快照（全部 QUEUED，event_version=1）
    publish_event(cmd->task_id, "");

    // 5) 缓存 RFID 会话所需的动作上下文（授权 EPC / 同柜交易键 / 开门时长），
    //    供 UNLOCKED 回流时聚合 /rfid/session/start；与 executor 并行启动互不影响。
    {
      std::lock_guard<std::mutex> lk(rfid_ctx_mu_);
      auto & ctxs = rfid_actions_[cmd->task_id];
      ctxs.clear();
      ctxs.reserve(cmd->actions.size());
      for (const auto & a : cmd->actions) {
        RfidActionCtx ctx;
        ctx.action_id = a.action_id;
        ctx.cabinet_id = a.cabinet_id;
        ctx.module_id = a.module_id;
        ctx.transaction_id = a.params.transaction_id;
        ctx.authorized_tags = a.params.authorized_rfid_list;
        ctx.duration_sec = a.params.duration_sec;
        ctxs.push_back(std::move(ctx));
      }
    }

    // 5.5) RFID 软门控：柜类解锁动作（ACTION_UNLOCK）的终态/数量改由 RFID FINAL
    //      权威结算；同时挂 FINAL 兜底超时，防止读写器静默导致任务永不收尾。
    if (rfid_gate_enabled_) {
      std::vector<std::string> gated_ids;
      gated_ids.reserve(cmd->actions.size());
      for (const auto & a : cmd->actions) {
        if (a.action_type == robot_msgs::msg::OrderAction::ACTION_UNLOCK) {
          gated_ids.push_back(a.action_id);
        }
      }
      if (!gated_ids.empty()) {
        book_.enable_rfid_gate(cmd->task_id, gated_ids);
        arm_rfid_final_timeout(cmd->task_id, rfid_final_timeout_ms_);
        RCLCPP_INFO(this->get_logger(),
                    "rfid settlement gate ARMED: task=%s actions=%zu final_timeout_ms=%lld",
                    cmd->task_id.c_str(), gated_ids.size(),
                    static_cast<long long>(rfid_final_timeout_ms_));
      }
    }

    // 6) 并行启动所有动作（模拟执行器；结果经 on_action_result 回流）
    //    柜类 ACTION_UNLOCK 且 gpio_lock_enabled_ 时先真实开锁再启动时序
    for (const auto & a : cmd->actions) {
      start_action(cmd->task_id, a);
    }
    RCLCPP_INFO(this->get_logger(), "task %s accepted, %zu actions dispatched",
                cmd->task_id.c_str(), cmd->actions.size());
  }

  // -------------------------------------------------------------------------
  // 门锁开锁调用（/gpio/lock，driver_gpio 统一做 module_id→通道映射 + 软件脉冲）
  // -------------------------------------------------------------------------
  using UnlockCallback = std::function<void(bool ok, uint8_t channel,
                                            const std::string & error_code,
                                            const std::string & message)>;

  void call_gpio_unlock(const std::string & module_id, uint8_t channel,
                        int32_t hold_ms, const std::string & source,
                        UnlockCallback cb) {
    if (!gpio_lock_client_ || !gpio_lock_client_->service_is_ready()) {
      RCLCPP_WARN(this->get_logger(),
                  "gpio unlock unavailable (module='%s' ch=%u src=%s)",
                  module_id.c_str(), channel, source.c_str());
      cb(false, 0, "E_IO", "gpio lock service unavailable");
      return;
    }
    auto req = std::make_shared<GpioLock::Request>();
    req->module_id = module_id;
    req->channel = channel;
    req->hold_ms = hold_ms;
    req->source = source;
    gpio_lock_client_->async_send_request(
        req, [cb = std::move(cb)](rclcpp::Client<GpioLock>::SharedFuture future) {
          auto resp = future.get();
          cb(resp->accepted, resp->channel, resp->error_code, resp->message);
        });
  }

  // 启动单个动作：ACTION_UNLOCK 先真实开锁（成功才启动模拟时序，失败直接回流
  // FAILED 终态，避免"门没开却报已开锁/已取货"）。其他动作直接交给执行器。
  void start_action(const std::string & task_id,
                    const robot_msgs::msg::OrderAction & a) {
    const bool is_unlock =
        (a.action_type == robot_msgs::msg::OrderAction::ACTION_UNLOCK);
    if (!gpio_lock_enabled_ || !is_unlock) {
      executor_->start(task_id, a, now_ms(),
                       std::bind(&OrderTaskNode::on_action_result, this,
                                 std::placeholders::_1, std::placeholders::_2));
      return;
    }
    const std::string module = a.module_id.empty() ? a.cabinet_id : a.module_id;
    // 开锁保持时长：订单 params.duration_sec 优先（取货窗口）；0=驱动默认 pulse_ms
    const int32_t hold_ms =
        a.params.duration_sec > 0
            ? static_cast<int32_t>(a.params.duration_sec) * 1000
            : 0;
    RCLCPP_INFO(this->get_logger(),
                "order ACTION_UNLOCK action=%s module='%s' -> /gpio/lock hold=%dms",
                a.action_id.c_str(), module.c_str(), hold_ms);
    call_gpio_unlock(
        module, 0, hold_ms, "ORDER",
        [this, task_id, a](bool ok, uint8_t ch, const std::string & ec,
                           const std::string & emsg) {
          if (ok) {
            RCLCPP_INFO(this->get_logger(),
                        "order ACTION_UNLOCK action=%s OK: channel=%u; start timing",
                        a.action_id.c_str(), ch);
            executor_->start(task_id, a, now_ms(),
                             std::bind(&OrderTaskNode::on_action_result, this,
                                       std::placeholders::_1, std::placeholders::_2));
            return;
          }
          RCLCPP_ERROR(this->get_logger(),
                       "order ACTION_UNLOCK action=%s FAILED: %s %s",
                       a.action_id.c_str(), ec.c_str(), emsg.c_str());
          robot_msgs::msg::PeripheralResult res;
          res.action_id = a.action_id;
          res.module_id = a.module_id.empty() ? a.cabinet_id : a.module_id;
          res.status = robot_msgs::msg::PeripheralResult::STATUS_FAILED;
          res.success_qty = 0;
          res.failed_qty = a.params.qty;
          res.error_code = (ec == "E_MAP" || ec == "E_ARGS") ? "INVALID_PARAMS"
                                                              : "HARDWARE_FAULT";
          res.message = emsg;
          res.stage = "failed";
          res.progress = -1;
          on_action_result(task_id, res);
        });
  }

  // -------------------------------------------------------------------------
  // 外设结果回流：更新账本 → 推快照 → 全部终态则回 IDLE
  // -------------------------------------------------------------------------
  // 任务全部动作终态后的统一收尾（执行器终态 / RFID 权威终态共用）：回 IDLE 并
  // 清理该任务的 RFID 会话上下文与同柜去重标记。RFID FINAL 在 mock/快流程下可能
  // 先于执行器的 DOOR_CLOSED 到达并锁存终态，因此两条回流路径都必须能收尾；
  // state_mgr 对 IDLE→IDLE 同态请求幂等放行，真实硬件约 30s 后晚到的 RFID 帧
  // 再次调用本函数也安全（上下文 erase 同样幂等）。
  void finalize_task_to_idle(const std::string & task_id, uint32_t event_version,
                             const char * via) {
    RCLCPP_INFO(this->get_logger(),
                "task %s all actions final via %s (v%u), back to IDLE",
                task_id.c_str(), via, event_version);
    set_state(robot_msgs::msg::CartState::STATE_IDLE, "任务 " + task_id + " 完成");
    std::lock_guard<std::mutex> lk(rfid_ctx_mu_);
    rfid_actions_.erase(task_id);
    const std::string prefix = task_id + "|";
    for (auto it = rfid_triggered_groups_.begin(); it != rfid_triggered_groups_.end();) {
      if (it->compare(0, prefix.size(), prefix) == 0) {
        it = rfid_triggered_groups_.erase(it);
      } else {
        ++it;
      }
    }
    // 撤销 FINAL 兜底超时（若已触发，map 中已自行 erase，此处为 no-op）
    auto tit = rfid_timeout_timers_.find(task_id);
    if (tit != rfid_timeout_timers_.end()) {
      tit->second->cancel();
      rfid_timeout_timers_.erase(tit);
    }
  }

  // -------------------------------------------------------------------------
  // RFID 软门控：FINAL 兜底超时定时器（每任务一次性 wall_timer）
  // -------------------------------------------------------------------------
  void arm_rfid_final_timeout(const std::string & task_id, int64_t delay_ms) {
    if (delay_ms <= 0) return;
    auto timer = this->create_wall_timer(
        std::chrono::milliseconds(delay_ms),
        [this, task_id]() { this->on_rfid_final_timeout(task_id); });
    std::lock_guard<std::mutex> lk(rfid_ctx_mu_);
    // 正常路径下每任务只 arm 一次；若重复（幂等重试接单不会走到这里，重复单提前返回），
    // 取消旧定时器避免双触发。
    auto old = rfid_timeout_timers_.find(task_id);
    if (old != rfid_timeout_timers_.end()) old->second->cancel();
    rfid_timeout_timers_[task_id] = timer;
  }

  void on_rfid_final_timeout(const std::string & task_id) {
    // 先摘除并取消自身（wall_timer 默认重复，必须 cancel）
    rclcpp::TimerBase::SharedPtr self;
    {
      std::lock_guard<std::mutex> lk(rfid_ctx_mu_);
      auto it = rfid_timeout_timers_.find(task_id);
      if (it != rfid_timeout_timers_.end()) {
        self = it->second;
        rfid_timeout_timers_.erase(it);
      }
    }
    if (self) self->cancel();

    auto tr = book_.apply_rfid_gate_timeout(task_id);
    if (!tr.found) return;
    if (tr.changed) {
      publish_event(task_id, "");
      for (const auto & h : tr.alarms) publish_rfid_alarm(task_id, h);
      RCLCPP_ERROR(this->get_logger(),
                   "rfid FINAL TIMEOUT settled to UNKNOWN: task=%s alarms=%zu",
                   task_id.c_str(), tr.alarms.size());
    }
    if (tr.all_final) finalize_task_to_idle(task_id, tr.event_version, "rfid-timeout");
  }

  // -------------------------------------------------------------------------
  // RFID 结算告警 → /cloud/alarm（确定性 alarm_id：同 task/action/code 云端去重）
  // -------------------------------------------------------------------------
  void publish_rfid_alarm(const std::string & task_id, const core::RfidAlarmHint & h) {
    robot_msgs::msg::AlarmEvent a;
    a.header.msg_id = gen_msg_id();
    a.header.timestamp_ms = now_ms();
    a.header.protocol_version = "1.3";
    a.header.cart_id = cart_id_;
    a.alarm_id = "rfid-" + h.code + "-" + task_id + "-" +
                 (h.action_id.empty() ? std::string("task") : h.action_id);
    a.module_id = "app_order_task";
    a.level = h.level;
    a.code = h.code;
    a.status = robot_msgs::msg::AlarmEvent::STATUS_ACTIVE;
    a.message = h.message;
    pub_alarm_->publish(a);
    RCLCPP_WARN(this->get_logger(),
                "rfid alarm published: alarm_id=%s level=%u code=%s action=%s",
                a.alarm_id.c_str(), static_cast<unsigned>(a.level), h.code.c_str(),
                h.action_id.c_str());
  }

  void on_action_result(const std::string & task_id,
                        const robot_msgs::msg::PeripheralResult & res) {
    auto ar = book_.apply_result(task_id, res);
    if (ar.changed) publish_event(task_id, "");
    // 解锁完成：立即触发 RFID 盘点。
    //  - rfid_external_enabled=false：内置 mock 结果发 /cloud/rfid（仿真/链路联调）
    //  - true：发 /rfid/session/start 给 driver_rfid，真实盘存后由驱动发 /cloud/rfid
    if (res.status == robot_msgs::msg::PeripheralResult::STATUS_UNLOCKED) {
      maybe_trigger_rfid(task_id, res);
    }
    if (ar.all_final) finalize_task_to_idle(task_id, ar.event_version, "executor");
  }

  // -------------------------------------------------------------------------
  // RFID 最终盘点回流（/cloud/rfid）：msg_id 去重 → 账本权威裁决 → 推全量事件
  // -------------------------------------------------------------------------
  // 与 on_action_result 可能在 MultiThreadedExecutor 的不同线程并发：OrderBook
  // 内部有 mutex，去重容器用 rfid_dedup_mu_ 保护。本回调只发 /task/event，绝不
  // 再发 /cloud/rfid，避免订阅-发布回环无限循环。
  // -------------------------------------------------------------------------
  void on_rfid_inventory(const RfidInventory::SharedPtr msg) {
    // 中间帧（is_final=false）差异不稳定，仅用于实时展示，不做结算
    if (!msg->is_final) return;

    // msg_id LRU 去重（上限 2048）：云端重发 / DDS 重复投递 / 本节点 mock 回环
    // 都可能让同一 FINAL 多次到达。无 msg_id 的帧不去重，交由 core 幂等比较兜底。
    if (!msg->header.msg_id.empty()) {
      std::lock_guard<std::mutex> lk(rfid_dedup_mu_);
      if (rfid_seen_set_.find(msg->header.msg_id) != rfid_seen_set_.end()) {
        RCLCPP_INFO(this->get_logger(),
                    "rfid FINAL duplicate ignored: msg_id=%s task=%s txn=%s",
                    msg->header.msg_id.c_str(), msg->task_id.c_str(),
                    msg->transaction_id.c_str());
        return;
      }
      rfid_seen_set_.insert(msg->header.msg_id);
      rfid_seen_ids_.push_back(msg->header.msg_id);
      if (rfid_seen_ids_.size() > 2048) {
        rfid_seen_set_.erase(rfid_seen_ids_.front());
        rfid_seen_ids_.pop_front();
      }
    }

    // 未知任务：账本重启/订单未受理（如帧来自其他车或过期任务），只告警不创建
    if (!book_.find(msg->task_id)) {
      RCLCPP_WARN(this->get_logger(),
                  "rfid FINAL for unknown task ignored: task=%s txn=%s actions=%zu",
                  msg->task_id.c_str(), msg->transaction_id.c_str(),
                  msg->action_ids.size());
      return;
    }

    auto rr = book_.apply_rfid_inventory(*msg);
    if (rr.changed) {
      publish_event(msg->task_id, "");
      // 结算异常告警仅在账本本次实际变化（动作落入 UNKNOWN/FAILED）时产生；
      // 重复 FINAL 被 core 幂等比较拦为 changed=false，不会重复发 alarm。
      for (const auto & h : rr.alarms) publish_rfid_alarm(msg->task_id, h);
    }
    RCLCPP_INFO(this->get_logger(),
                "rfid FINAL applied: task=%s txn=%s cabinet=%s verdict=%d "
                "targets=%zu changed=%d all_final=%d event_version=%u alarms=%zu",
                msg->task_id.c_str(), msg->transaction_id.c_str(),
                msg->cabinet_id.c_str(),
                static_cast<int>(msg->verification_result), rr.target_actions,
                rr.changed ? 1 : 0, rr.all_final ? 1 : 0, rr.event_version,
                rr.alarms.size());
    // RFID 权威终态可能先于执行器终态锁存动作（mock/快流程），由本路径负责收尾；
    // 真实硬件晚到帧时节点通常已 IDLE，finalize 内的同态 set 与 erase 均幂等。
    if (rr.all_final) finalize_task_to_idle(msg->task_id, rr.event_version, "rfid-final");
  }

  // -------------------------------------------------------------------------
  // 解锁后的 RFID 触发分流（真实驱动会话 vs 内置 mock）
  // -------------------------------------------------------------------------
  void maybe_trigger_rfid(const std::string & task_id,
                          const robot_msgs::msg::PeripheralResult & res) {
    if (!rfid_external_enabled_) {
      publish_mock_rfid(task_id, res);
      return;
    }

    // 聚合同柜（共享 transaction_id，否则共享 cabinet_id）的全部 action：
    // 协议 §4.2 "一次开门、一次盘点，多条商品各自反馈"。
    RfidSession msg;
    bool duplicated = false;
    {
      std::lock_guard<std::mutex> lk(rfid_ctx_mu_);
      auto task_it = rfid_actions_.find(task_id);
      const RfidActionCtx * cur = nullptr;
      if (task_it != rfid_actions_.end()) {
        for (const auto & ctx : task_it->second) {
          if (ctx.action_id == res.action_id) {
            cur = &ctx;
            break;
          }
        }
      } else {
        RCLCPP_WARN(this->get_logger(),
                    "rfid session: no cached action context for task=%s action=%s "
                    "(node restarted?), sending minimal trigger",
                    task_id.c_str(), res.action_id.c_str());
      }

      // 当前柜号/交易键：动作上下文优先，PeripheralResult.module_id 兜底
      std::string cabinet = cur ? cur->cabinet_id : std::string();
      if (cabinet.empty()) cabinet = res.module_id;
      if (cabinet.empty()) cabinet = "MERCH-01";
      std::string transaction = cur ? cur->transaction_id : std::string();
      if (transaction.empty()) transaction = task_id + "-tx-" + res.action_id;
      const std::string group_key =
          cur && !cur->transaction_id.empty() ? ("tx:" + cur->transaction_id)
                                              : ("cab:" + cabinet);
      const std::string dedup_key = task_id + "|" + group_key;
      if (!rfid_triggered_groups_.insert(dedup_key).second) {
        duplicated = true;
      } else {
        msg.header.msg_id = gen_msg_id();
        msg.header.timestamp_ms = now_ms();
        msg.header.protocol_version = "1.3";
        msg.header.cart_id = cart_id_;
        msg.task_id = task_id;
        msg.action_id = res.action_id;
        msg.transaction_id = transaction;
        msg.cabinet_id = cabinet;

        uint16_t max_duration_sec = 0;
        if (task_it != rfid_actions_.end()) {
          for (const auto & ctx : task_it->second) {
            const bool same_group =
                (!transaction.empty() && !ctx.transaction_id.empty() &&
                 ctx.transaction_id == transaction) ||
                (ctx.cabinet_id == cabinet) ||
                (ctx.cabinet_id.empty() && ctx.module_id == res.module_id);
            if (!same_group) continue;
            msg.action_ids.push_back(ctx.action_id);
            for (const auto & tag : ctx.authorized_tags) {
              if (std::find(msg.authorized_tags.begin(), msg.authorized_tags.end(), tag) ==
                  msg.authorized_tags.end()) {
                msg.authorized_tags.push_back(tag);
              }
            }
            max_duration_sec = std::max(max_duration_sec, ctx.duration_sec);
          }
        }
        if (msg.action_ids.empty()) msg.action_ids.push_back(res.action_id);
        // 开门取货窗口：订单参数 duration_sec 优先；为 0 时 driver 使用自身默认值
        msg.duration_ms = static_cast<uint32_t>(max_duration_sec) * 1000u;
      }
    }

    if (duplicated) {
      RCLCPP_INFO(this->get_logger(),
                  "rfid session for task=%s action=%s suppressed: same cabinet "
                  "group already triggered (one door-open, one inventory)",
                  task_id.c_str(), res.action_id.c_str());
      return;
    }

    pub_rfid_session_->publish(msg);
    RCLCPP_INFO(this->get_logger(),
                "rfid session START requested: task=%s action=%s cabinet=%s txn=%s "
                "actions=%zu authorized=%zu window=%ums",
                task_id.c_str(), res.action_id.c_str(), msg.cabinet_id.c_str(),
                msg.transaction_id.c_str(), msg.action_ids.size(),
                msg.authorized_tags.size(), msg.duration_ms);
  }

  // 模拟 RFID 盘点（协议 2.2.14 rfid/inventory）：解锁后商品被取走，
  // 上报一次最终盘点差异（baseline→current 少一个标签，verification=VR_MATCH）。
  // 真实硬件由 RFID 读写器驱动提供，此处仅模拟链路与数据结构。
  void publish_mock_rfid(const std::string & task_id,
                         const robot_msgs::msg::PeripheralResult & res) {
    RfidInventory m;
    m.header.msg_id = cart_id_ + "-rfid-" + std::to_string(now_ms());
    m.header.timestamp_ms = now_ms();
    m.header.protocol_version = "1.3";
    m.header.cart_id = cart_id_;
    m.task_id = task_id;
    m.action_id = res.action_id;
    m.transaction_id = task_id + "-tx-" + res.action_id;
    m.cabinet_id = res.module_id.empty() ? "MERCH-01" : res.module_id;
    m.baseline_tags = {"E2000017000", "E2000017001"};   // 柜内原有标签
    m.current_tags = {"E2000017000"};                    // 取走一件后
    RfidDiff d;
    d.rfid_code = "E2000017001";
    d.status = RfidDiff::STATUS_TAKEN;
    m.diff_tags = {d};
    m.verification_result = RfidInventory::VR_MATCH;
    m.action_ids = {res.action_id};
    m.is_final = true;
    pub_rfid_->publish(m);
    RCLCPP_INFO(this->get_logger(),
                "rfid/inventory published: task=%s action=%s cabinet=%s (TAKEN 1 item)",
                task_id.c_str(), res.action_id.c_str(), m.cabinet_id.c_str());
  }

  // -------------------------------------------------------------------------
  // 取消（cmd/cancel → /order/cancel，架构 §6.7）
  // -------------------------------------------------------------------------
  void on_cancel(const OrderCancel::SharedPtr cmd) {
    std::vector<robot_msgs::msg::CancelResult> results;
    const bool existed = book_.apply_cancel(*cmd, results);

    // 取消已受理：回 SUCCESS + cancel_results（未知任务也已记墓碑，同样回执）
    publish_ack(cmd->header.msg_id, "cmd/cancel", CommandAck::ACK_SUCCESS, results,
                CommandAck::QR_NONE, false, cmd->task_id);
    if (existed) {
      publish_event(cmd->task_id, "");  // 推送更新后的动作状态
      // 若取消后任务全部终态 → 收尾回 IDLE
      if (book_.is_task_final(cmd->task_id)) {
        set_state(robot_msgs::msg::CartState::STATE_IDLE,
                  "任务 " + cmd->task_id + " 已取消");
      }
    }
    RCLCPP_INFO(this->get_logger(), "cancel task %s processed (existed=%d, results=%zu)",
                cmd->task_id.c_str(), existed, results.size());
  }

  // -------------------------------------------------------------------------
  // 查询对账（cmd/query → /task/query，架构 §6.7）
  // -------------------------------------------------------------------------
  void on_query(const TaskQuery::SharedPtr cmd) {
    TaskEvent ev;
    if (book_.build_event(cmd->task_id, cmd->header.msg_id, ev)) {
      // 命中：返回 task/event 全量结果（query_msg_id 已由账本填入）
      ev.header.msg_id = gen_msg_id();
      ev.header.timestamp_ms = now_ms();
      ev.header.protocol_version = "1.3";
      ev.header.cart_id = cart_id_;
      pub_event_->publish(ev);
    } else {
      // 未命中：回 cmd/ack FAILED + QR_NOT_FOUND
      publish_ack(cmd->header.msg_id, "cmd/query", CommandAck::ACK_FAILED, {},
                  CommandAck::QR_NOT_FOUND, false, cmd->task_id, "TASK_NOT_FOUND");
    }
  }

  // -------------------------------------------------------------------------
  // 本地 UI 意图：开始点单（local/order/start → 架构 §6.6 "用户开始下单"）
  //   仅 IDLE 可进入 ORDERING；state_mgr 裁决互斥（非 IDLE 会被拒绝）。
  //   进入 ORDERING 后，§6.6 禁止操作表会拦截云端接单/运动/OTA，直到
  //   支付成功（cmd/order → MAKING）或用户退出（local/order/cancel → IDLE）。
  // -------------------------------------------------------------------------
  void on_local_start(const LocalOrderStart::SharedPtr msg) {
    if (!set_state(robot_msgs::msg::CartState::STATE_ORDERING,
                   "本地点单会话 " + msg->session_id)) {
      RCLCPP_WARN(this->get_logger(),
                  "local/order/start (session=%s) rejected: 当前状态不允许进入点单",
                  msg->session_id.c_str());
    } else {
      RCLCPP_INFO(this->get_logger(), "local ordering session %s started -> ORDERING",
                  msg->session_id.c_str());
    }
  }

  // -------------------------------------------------------------------------
  // 本地 UI 意图：取消/退出点单（local/order/cancel → 架构 §6.6 "用户放弃/超时"）
  //   协议 §3.2.4：已支付订单的取消走云端 cmd/cancel，这里只处理"纯 UI 退出"：
  //   仅当当前是 ORDERING 时回 IDLE。ORDERING 态下账本必为空（cmd/order 一旦被
  //   受理就立即切 MAKING），故无需查账本；若已在 MAKING 等态，忽略此意图，
  //   任务生命周期继续，真实取消等云端 cmd/cancel。
  // -------------------------------------------------------------------------
  void on_local_cancel(const LocalOrderCancel::SharedPtr msg) {
    uint8_t st = 0;
    if (!get_state(st)) return;
    if (st != robot_msgs::msg::CartState::STATE_ORDERING) {
      // 非 ORDERING（如 MAKING/IDLE）：UI 退出意图不改变业务状态
      RCLCPP_INFO(this->get_logger(),
                  "local/order/cancel (session=%s) ignored: state=%d (not ORDERING)",
                  msg->session_id.c_str(), st);
      return;
    }
    if (!set_state(robot_msgs::msg::CartState::STATE_IDLE,
                   "退出本地点单会话 " + msg->session_id)) {
      RCLCPP_WARN(this->get_logger(),
                  "local/order/cancel (session=%s): /state/set(IDLE) 被拒绝",
                  msg->session_id.c_str());
    } else {
      RCLCPP_INFO(this->get_logger(), "local ordering session %s cancelled -> IDLE",
                  msg->session_id.c_str());
    }
  }

  // -------------------------------------------------------------------------
  // 设备命令（协议 2.2.5 cmd/device）：业务/外设类命令的模拟执行 + ACK
  //   SET_TEMPERATURE / FORCE_UNLOCK / STOP 在此处理（真实硬件由 driver_rs485_dev
  //   / 锁控 / 温控驱动执行）；ENTER_REMOTE / EXIT_REMOTE 由 state_mgr 处理并回 ACK。
  //   ACK 走 /cmd/ack，service_cloud_comm 双订阅 /cmd/ack + /cloud/ack 统一接收。
  // -------------------------------------------------------------------------
  void on_device(const DeviceCommand::SharedPtr msg) {
    using D = DeviceCommand;
    const std::string & ack_id = msg->header.msg_id;
    if (msg->command == D::CMD_SET_TEMPERATURE) {
      RCLCPP_INFO(this->get_logger(),
                  "device SET_TEMPERATURE target=%s module=%s temp=%.1f unit=%u (simulated OK)",
                  msg->target.c_str(), msg->module_id.c_str(),
                  msg->target_temp, msg->unit);
      publish_ack(ack_id, "cmd/device", CommandAck::ACK_SUCCESS, {},
                  CommandAck::QR_NONE, false);
    } else if (msg->command == D::CMD_FORCE_UNLOCK) {
      if (!gpio_lock_enabled_) {
        RCLCPP_INFO(this->get_logger(),
                    "device FORCE_UNLOCK target=%s module=%s (simulated OK)",
                    msg->target.c_str(), msg->module_id.c_str());
        publish_ack(ack_id, "cmd/device", CommandAck::ACK_SUCCESS, {},
                    CommandAck::QR_NONE, false);
        return;
      }
      const std::string module = msg->module_id;
      RCLCPP_INFO(this->get_logger(),
                  "device FORCE_UNLOCK target=%s module=%s -> /gpio/lock",
                  msg->target.c_str(), module.c_str());
      call_gpio_unlock(
          module, 0, 0, "CLOUD",
          [this, ack_id, module](bool ok, uint8_t ch, const std::string & ec,
                                 const std::string & emsg) {
            if (ok) {
              RCLCPP_INFO(this->get_logger(),
                          "device FORCE_UNLOCK module=%s OK (channel=%u)",
                          module.c_str(), ch);
              publish_ack(ack_id, "cmd/device", CommandAck::ACK_SUCCESS, {},
                          CommandAck::QR_NONE, false);
            } else {
              RCLCPP_WARN(this->get_logger(),
                          "device FORCE_UNLOCK module=%s FAILED: %s %s",
                          module.c_str(), ec.c_str(), emsg.c_str());
              publish_ack(ack_id, "cmd/device", CommandAck::ACK_FAILED, {},
                          CommandAck::QR_NONE, false, "", "HARDWARE_FAULT");
            }
          });
    } else if (msg->command == D::CMD_STOP) {
      // 停止当前制作：模拟环境记日志并回执；真实环境由驱动停止外设 + 账本收尾。
      RCLCPP_INFO(this->get_logger(), "device STOP (simulated OK): ack current production stop");
      publish_ack(ack_id, "cmd/device", CommandAck::ACK_SUCCESS, {},
                  CommandAck::QR_NONE, false);
    }
    // CMD_ENTER_REMOTE / CMD_EXIT_REMOTE 由 state_mgr 消费并回 ACK，此处忽略。
  }

  // 执行器时间驱动
  void executor_tick() { executor_->tick(now_ms()); }

  // ---- 成员 ----
  core::OrderBook book_;                              // 纯逻辑账本（内部已加锁）
  core::SqliteStore sqlite_store_;                    // 可选持久化（open 失败则降级）
  std::shared_ptr<core::IActionExecutor> executor_;   // 当前注入模拟执行器
  std::string cart_id_;
  std::atomic<uint64_t> seq_{0};

  // 解锁后 RFID 盘点分流：false=内置 mock /cloud/rfid；true=发 /rfid/session/start
  bool rfid_external_enabled_ = false;

  // RFID 软门控（阶段二）：true=柜类动作以 RFID FINAL 为结算权威 + 超时兜底
  bool rfid_gate_enabled_ = true;
  int64_t rfid_final_timeout_ms_ = 60000;
  // 门锁驱动开关（driver_gpio /gpio/lock）；false=模拟 ACK/时序
  bool gpio_lock_enabled_ = false;
  // 每任务 FINAL 兜底定时器（与 rfid_actions_ 共用 rfid_ctx_mu_）
  std::unordered_map<std::string, rclcpp::TimerBase::SharedPtr> rfid_timeout_timers_;

  // 每个订单动作的 RFID 相关上下文（下单时缓存，UNLOCKED 时聚合同柜会话）
  struct RfidActionCtx {
    std::string action_id;
    std::string cabinet_id;
    std::string module_id;
    std::string transaction_id;
    std::vector<std::string> authorized_tags;
    uint16_t duration_sec = 0;
  };
  std::mutex rfid_ctx_mu_;
  std::unordered_map<std::string, std::vector<RfidActionCtx>> rfid_actions_;
  // 已触发会话的同柜去重键（task_id + "|" + tx:/cab: 组键）
  std::set<std::string> rfid_triggered_groups_;

  // RFID FINAL 帧 msg_id LRU 去重（独立锁：与 rfid_ctx_mu_ 保护的会话上下文无关，
  // 且回调与 on_action_result 可能并发）。deque 保序淘汰最旧 id，set 做 O(1) 判重。
  std::mutex rfid_dedup_mu_;
  std::deque<std::string> rfid_seen_ids_;
  std::unordered_set<std::string> rfid_seen_set_;

  rclcpp::Publisher<CommandAck>::SharedPtr pub_ack_;
  rclcpp::Publisher<TaskEvent>::SharedPtr pub_event_;
  rclcpp::Publisher<RfidInventory>::SharedPtr pub_rfid_;
  rclcpp::Publisher<RfidSession>::SharedPtr pub_rfid_session_;
  rclcpp::Publisher<robot_msgs::msg::AlarmEvent>::SharedPtr pub_alarm_;
  rclcpp::Subscription<OrderCommand>::SharedPtr sub_order_;
  rclcpp::Subscription<OrderCancel>::SharedPtr sub_cancel_;
  rclcpp::Subscription<TaskQuery>::SharedPtr sub_query_;
  rclcpp::Subscription<LocalOrderStart>::SharedPtr sub_local_start_;
  rclcpp::Subscription<LocalOrderCancel>::SharedPtr sub_local_cancel_;
  rclcpp::Subscription<DeviceCommand>::SharedPtr sub_device_;
  rclcpp::Subscription<RfidInventory>::SharedPtr sub_rfid_inventory_;
  rclcpp::Client<StateGet>::SharedPtr cli_get_;
  rclcpp::Client<StateSet>::SharedPtr cli_set_;
  rclcpp::Client<GpioLock>::SharedPtr gpio_lock_client_;
  rclcpp::Node::SharedPtr svc_node_;  // 独立节点，专用于同步服务调用（见构造函数注释）
  rclcpp::TimerBase::SharedPtr exec_timer_;
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  // 多线程执行器：节点回调里同步调用 /state/get|set 时，
  // spin_until_future_complete 可在另一线程处理响应，避免死锁。
  rclcpp::executors::MultiThreadedExecutor exec(rclcpp::ExecutorOptions(), 2);
  auto node = std::make_shared<OrderTaskNode>();
  exec.add_node(node);
  exec.spin();
  rclcpp::shutdown();
  return 0;
}
