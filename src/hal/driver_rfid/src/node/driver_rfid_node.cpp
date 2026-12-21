// =============================================================================
// driver_rfid_node.cpp — UHF RFID 读写器 ROS 适配层（架构 D6：node 只做 ROS 壳）
// -----------------------------------------------------------------------------
// 职责（协议 v1.3 §2.2.14 / §4.2 / §4.7）：
//   1. 独占厂家 libUHFReader.so 串口句柄，后台 worker 线程串行执行所有 SDK 调用；
//   2. 空闲期低频盘存维护"开门前基线"baseline（解锁触发到达时基线天然是开门前快照，
//      避免解锁与首轮扫描之间商品已被取走的时序漏洞）；
//   3. 订阅 /rfid/session/start（app_order_task 在 UNLOCKED 后发布）开启一次取货会话：
//      窗口内连续盘存 → 发布 is_final=false 中间帧；窗口结束后多轮确认取并集 →
//      diff（TAKEN/ADDED）+ 授权核验 → 发布 is_final=true 最终帧到 /cloud/rfid，
//      由 service_cloud_comm 统一编码为 MQTT rfid/inventory；
//   4. 同柜同 transaction 的多个 action 合并为一次会话（一次开门、一次盘点）；
//   5. 保守原则：最终确认轮全部失败时不发最终帧，绝不凭空产生 TAKEN（协议：不虚报识别）。
//
// 硬件：RK3588 + UHFReader288 类读写器，RS232 /dev/ttyUSB10，57600 8N1，
//       单口天线固定 0x80（厂家 Linux SDK V1.5 手册 §3.1.2/§3.3.8）。
// =============================================================================
#include "rclcpp/rclcpp.hpp"

#include "driver_rfid/core/rfid_types.hpp"
#include "driver_rfid/core/uhf_sdk_reader.hpp"
#include "robot_msgs/msg/alarm_event.hpp"
#include "robot_msgs/msg/rfid_diff.hpp"
#include "robot_msgs/msg/rfid_inventory.hpp"
#include "robot_msgs/msg/rfid_session.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdio>
#include <deque>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <thread>
#include <vector>

namespace core = driver_rfid::core;
using robot_msgs::msg::RfidDiff;
using robot_msgs::msg::RfidInventory;
using robot_msgs::msg::RfidSession;

namespace {

std::string session_key(const RfidSession & s) {
  // transaction_id 是协议规定的同柜交易合并键；缺失时退化为 task+cabinet。
  if (!s.transaction_id.empty()) return "tx:" + s.transaction_id;
  return "task:" + s.task_id + "|cab:" + s.cabinet_id;
}

// 同柜多 action / 重复触发合并到同一会话：动作与授权标签取并集，窗口取较大值。
void merge_session(RfidSession & dst, const RfidSession & src) {
  if (dst.task_id.empty()) dst.task_id = src.task_id;
  if (dst.action_id.empty()) dst.action_id = src.action_id;
  if (dst.transaction_id.empty()) dst.transaction_id = src.transaction_id;
  if (dst.cabinet_id.empty()) dst.cabinet_id = src.cabinet_id;
  if (dst.header.msg_id.empty()) dst.header = src.header;
  for (const auto & id : src.action_ids) {
    if (std::find(dst.action_ids.begin(), dst.action_ids.end(), id) ==
        dst.action_ids.end()) {
      dst.action_ids.push_back(id);
    }
  }
  for (const auto & tag : src.authorized_tags) {
    if (std::find(dst.authorized_tags.begin(), dst.authorized_tags.end(), tag) ==
        dst.authorized_tags.end()) {
      dst.authorized_tags.push_back(tag);
    }
  }
  dst.duration_ms = std::max(dst.duration_ms, src.duration_ms);
}

// 无硬件联调时的模拟标签集（与历史 mock 口径一致）
std::vector<std::string> dry_run_tags() {
  return {"E20000170000000000000000", "E20000170000000000000001"};
}

}  // namespace

class DriverRfidNode : public rclcpp::Node {
 public:
  DriverRfidNode() : Node("driver_rfid") {
    // ---- 传输通道 / SDK 参数 ----
    // transport: auto（默认，TCP 优先、失败回退串口）/ tcp / serial
    transport_ = this->declare_parameter<std::string>("transport", "auto");
    if (!core::transport_from_string(transport_, &transport_enum_)) {
      RCLCPP_WARN(this->get_logger(),
                  "invalid transport='%s' (want auto|tcp|serial), fallback to auto",
                  transport_.c_str());
      transport_ = "auto";
      transport_enum_ = core::RfidTransport::Auto;
    }
    tcp_host_ = this->declare_parameter<std::string>("tcp_host", "192.168.2.190");
    tcp_port_ = this->declare_parameter<int>("tcp_port", 6000);
    tcp_reader_address_ =
        static_cast<uint8_t>(this->declare_parameter<int>("tcp_reader_address", 255));
    // 默认 0=关闭预探：真机实测预探短连接会诱发随后 OpenNetPort 稳定 0x30，
    // 厂家库不可达时自身约 1s 返回；需要快速失败的现场可显式设为 1500。
    tcp_connect_timeout_ms_ =
        this->declare_parameter<int>("tcp_connect_timeout_ms", 0);

    // 注意：现场实测该读写器为 115200（57600 下 OpenComPort=0x30），默认按实测值。
    device_ = this->declare_parameter<std::string>("serial_port", "/dev/ttyUSB10");
    baudrate_ = this->declare_parameter<int>("baudrate", 115200);
    reader_address_ = static_cast<uint8_t>(this->declare_parameter<int>("reader_address", 0));
    antenna_ = static_cast<uint8_t>(this->declare_parameter<int>("antenna", 0x80));
    q_value_ = static_cast<uint8_t>(this->declare_parameter<int>("q_value", 4));
    session_gen2_ = static_cast<uint8_t>(this->declare_parameter<int>("gen2_session", 0));
    scantime_ds_ = static_cast<uint8_t>(this->declare_parameter<int>("scantime_ds", 30));
    power_dbm_ = this->declare_parameter<int>("power_dbm", -1);  // <0=不改功率
    antenna_check_ = this->declare_parameter<bool>("antenna_check", false);
    dry_run_ = this->declare_parameter<bool>("dry_run", false);

    // ---- 盘点会话参数 ----
    idle_poll_enabled_ = this->declare_parameter<bool>("idle_poll_enabled", true);
    idle_interval_sec_ = this->declare_parameter<double>("idle_poll_interval_sec", 5.0);
    session_duration_sec_ = this->declare_parameter<double>("session_duration_sec", 30.0);
    session_scan_gap_sec_ = this->declare_parameter<double>("session_scan_gap_sec", 0.3);
    // 开门基线 = 空闲最近 N 轮 + 触发瞬间补扫 M 轮的"多轮并集"。
    // 密集标签单轮漏读明显（实测单轮 8~19 张波动），并集口径才能与最终确认帧一致，
    // 避免把基线漏读误报成 ADDED、或把在柜标签误判成 TAKEN。
    baseline_window_rounds_ = this->declare_parameter<int>("baseline_window_rounds", 4);
    baseline_capture_rounds_ = this->declare_parameter<int>("baseline_capture_rounds", 2);
    final_confirm_rounds_ = this->declare_parameter<int>("final_confirm_rounds", 5);
    // 窗口内中间帧最小发布间隔（轮询本身约 0.4s/轮，节流后避免高频刷云端）
    middle_frame_interval_sec_ =
        this->declare_parameter<double>("middle_frame_interval_sec", 1.0);
    // 是否发布窗口内 is_final=false 中间帧。弱网/省流现场可关闭：关闭后窗口内
    // 不盘存，仅等待取货窗口结束；窗口后的多轮最终确认与 FINAL 帧不受影响。
    publish_intermediate_frames_ =
        this->declare_parameter<bool>("publish_intermediate_frames", true);
    cart_id_ = this->declare_parameter<std::string>("cart_id", "cart-0000001");

    // ---- ROS 接口 ----
    // /cloud/rfid：与 app_order_task 历史 mock 同一话题，mqtt_cloud_bridge 订阅后
    // 经 encode_rfid_inventory 发 MQTT rfid/inventory(QoS1)，无需改桥。
    pub_rfid_ = this->create_publisher<RfidInventory>("/cloud/rfid", rclcpp::QoS(10));
    // /cloud/alarm：读写器链路/会话级告警（协议 2.2.15；与 app_order_task 结算告警
    // 走同一话题，cloud bridge 统一限速上云，云端按 alarm_id 去重/解除）
    pub_alarm_ =
        this->create_publisher<robot_msgs::msg::AlarmEvent>("/cloud/alarm", rclcpp::QoS(10));
    // 解锁会话触发（app_order_task → driver_rfid）
    sub_session_ = this->create_subscription<RfidSession>(
        "/rfid/session/start", rclcpp::QoS(10),
        std::bind(&DriverRfidNode::on_session, this, std::placeholders::_1));

    if (dry_run_) {
      RCLCPP_WARN(this->get_logger(),
                  "[DRY-RUN] driver_rfid starts WITHOUT vendor SDK/serial; "
                  "fixed simulated tags will be published");
    } else {
      core::UhfSdkReader::Config cfg;
      cfg.transport = transport_enum_;
      cfg.device = device_;
      cfg.baudrate = baudrate_;
      cfg.reader_address = reader_address_;
      cfg.tcp_host = tcp_host_;
      cfg.tcp_port = tcp_port_;
      cfg.tcp_address = tcp_reader_address_;
      cfg.tcp_connect_timeout_ms = tcp_connect_timeout_ms_;
      cfg.antenna = antenna_;
      cfg.q_value = q_value_;
      cfg.session = session_gen2_;
      cfg.scantime_ds = scantime_ds_;
      cfg.antenna_check = antenna_check_;
      reader_ = std::make_unique<core::UhfSdkReader>(cfg);
      // 打开失败不致命：worker 会按退避周期重试（USB 热插入/读写器上电晚于容器）。
      std::string err;
      if (reader_->open(&err)) {
        on_reader_opened();
      } else {
        RCLCPP_ERROR(this->get_logger(),
                     "initial RFID open failed: %s (will retry in background)",
                     err.c_str());
      }
    }

    worker_ = std::thread([this] { worker_loop(); });
    RCLCPP_INFO(this->get_logger(),
                "driver_rfid started: transport=%s tcp=%s:%d serial=%s@%d "
                "ant=0x%02X scantime=%d00ms "
                "idle_poll=%s(%.1fs) session_window=%.1fs confirm_rounds=%d dry_run=%d",
                transport_.c_str(), tcp_host_.c_str(), tcp_port_,
                device_.c_str(), baudrate_, antenna_, scantime_ds_,
                idle_poll_enabled_ ? "on" : "off", idle_interval_sec_,
                session_duration_sec_, final_confirm_rounds_, dry_run_);
  }

  ~DriverRfidNode() override {
    {
      std::lock_guard<std::mutex> lk(mu_);
      stop_ = true;
    }
    cv_.notify_all();
    if (worker_.joinable()) worker_.join();
  }

 private:
  int64_t now_ms() const { return this->now().nanoseconds() / 1'000'000; }

  // ---------------------------------------------------------------------------
  // 会话触发回调（ROS executor 线程）：只入队/合并，绝不阻塞等待串口。
  // ---------------------------------------------------------------------------
  void on_session(const RfidSession::SharedPtr msg) {
    RfidSession req = *msg;
    {
      std::lock_guard<std::mutex> lk(mu_);
      if (active_ && session_key(*active_) == session_key(req)) {
        merge_session(*active_, req);
        RCLCPP_INFO(this->get_logger(),
                    "rfid session merged into ACTIVE session: key=%s actions=%zu auth=%zu",
                    session_key(req).c_str(), active_->action_ids.size(),
                    active_->authorized_tags.size());
        return;
      }
      for (auto & queued : queue_) {
        if (session_key(queued) == session_key(req)) {
          merge_session(queued, req);
          RCLCPP_INFO(this->get_logger(),
                      "rfid session merged into QUEUED session: key=%s",
                      session_key(req).c_str());
          cv_.notify_one();
          return;
        }
      }
      queue_.push_back(std::move(req));
    }
    cv_.notify_one();
  }

  // ---------------------------------------------------------------------------
  // 后台 worker：空闲轮询基线 / 执行取货会话，所有 SDK 调用固定在本线程。
  // ---------------------------------------------------------------------------
  void worker_loop() {
    while (rclcpp::ok()) {
      RfidSession req;
      bool has_req = false;
      {
        std::unique_lock<std::mutex> lk(mu_);
        const double wait_s = idle_poll_enabled_ ? idle_interval_sec_ : 1.0;
        cv_.wait_for(lk, std::chrono::duration<double>(wait_s),
                     [this] { return stop_ || !queue_.empty(); });
        if (stop_ || !rclcpp::ok()) return;
        if (!queue_.empty()) {
          req = std::move(queue_.front());
          queue_.pop_front();
          active_ = req;
          has_req = true;
        }
      }

      if (has_req) {
        run_session(req);
        std::lock_guard<std::mutex> lk(mu_);
        active_.reset();
      } else if (idle_poll_enabled_) {
        idle_poll();
      }
    }
  }

  // 空闲低频盘存：维护"开门前基线"的最近 N 轮滑动窗口，baseline 取窗口并集。
  // RFID 单轮存在漏读，多轮并集才能稳定逼近柜内真实全集。
  void idle_poll() {
    if (dry_run_) {
      std::lock_guard<std::mutex> lk(mu_);
      baseline_ = dry_run_tags();
      baseline_valid_ = true;
      baseline_stamp_ = std::chrono::steady_clock::now();
      return;
    }

    if (!ensure_open()) return;
    core::InventoryScan scan = reader_->inventory();
    if (!scan.ok) {
      handle_scan_failure(scan);
      return;
    }
    consecutive_failures_ = 0;
    std::vector<std::string> set = core::to_epc_set(scan.tags);

    bool first = false;
    std::size_t union_size = 0;
    {
      std::lock_guard<std::mutex> lk(mu_);
      first = baseline_window_.empty();
      baseline_window_.push_back(std::move(set));
      while (static_cast<int>(baseline_window_.size()) > baseline_window_rounds_) {
        baseline_window_.pop_front();
      }
      baseline_ = union_baseline_window_locked();
      baseline_valid_ = true;
      baseline_stamp_ = std::chrono::steady_clock::now();
      union_size = baseline_.size();
    }
    if (first) {
      RCLCPP_INFO(this->get_logger(),
                  "RFID baseline window started: union=%zu tags (rounds<=%d)",
                  union_size, baseline_window_rounds_);
    } else {
      RCLCPP_DEBUG(this->get_logger(), "idle baseline window refresh: union=%zu tags",
                   union_size);
    }
  }

  // 合并滑动窗口内全部轮次的 EPC 为有序去重集合（调用方须持有 mu_）
  std::vector<std::string> union_baseline_window_locked() const {
    std::set<std::string> acc;
    for (const auto & round : baseline_window_) {
      for (const auto & epc : round) acc.insert(epc);
    }
    return {acc.begin(), acc.end()};
  }

  // 一次取货会话：基线 → 窗口中间帧 → 多轮确认 → 最终帧
  void run_session(const RfidSession & initial) {
    RCLCPP_INFO(this->get_logger(),
                "RFID session START: task=%s action=%s cabinet=%s txn=%s "
                "duration=%ums actions=%zu authorized=%zu",
                initial.task_id.c_str(), initial.action_id.c_str(),
                initial.cabinet_id.c_str(), initial.transaction_id.c_str(),
                initial.duration_ms, initial.action_ids.size(),
                initial.authorized_tags.size());

    std::optional<std::vector<std::string>> baseline_opt = acquire_baseline(initial);
    if (!baseline_opt.has_value()) {
      // 基线完全不可得（读写器全程无有效响应）：中止会话，不发布任何会被误读为
      // "全部商品被取走"的帧，交由云端超时/查询对账（协议 §4.7 保守原则）。
      RCLCPP_ERROR(this->get_logger(),
                   "RFID session task=%s aborted: no usable pre-pick baseline "
                   "(reader unresponsive); no frame published",
                   initial.task_id.c_str());
      publish_device_alarm(
          "rfid-baseline-unavailable-" + initial.task_id + "-" + initial.cabinet_id,
          "RFID_BASELINE_UNAVAILABLE",
          robot_msgs::msg::AlarmEvent::LEVEL_CRITICAL,
          robot_msgs::msg::AlarmEvent::STATUS_ACTIVE,
          "RFID 开门前基线不可得，会话已中止且未发布结算帧: task=" + initial.task_id +
              " cabinet=" + initial.cabinet_id + "，请检查读写器/天线后人工核验");
      return;
    }
    const std::vector<std::string> baseline = std::move(*baseline_opt);

    const uint32_t dur_ms = initial.duration_ms > 0
                                ? initial.duration_ms
                                : static_cast<uint32_t>(session_duration_sec_ * 1000.0);
    const auto deadline =
        std::chrono::steady_clock::now() + std::chrono::milliseconds(dur_ms);

    // 1) 取货窗口内连续盘存，按最小间隔节流发布中间帧
    //    （is_final=false，单轮差异不稳定，仅供界面/云端实时参考，不作为结算依据）
    // 注意：初值用默认 epoch（duration::zero）而非 time_point::min()——后者与 now 相减
    // 在 int64 纳秒下会溢出为负值，导致首次节流判断永远为 false、中间帧被全部抑制。
    auto last_middle_pub = std::chrono::steady_clock::time_point{};
    while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline) {
      // 省流模式：窗口内跳过盘存与中间帧，仅保持可中断等待；
      // FINAL 前的多轮确认盘存在循环外，不受此开关影响。
      if (publish_intermediate_frames_) {
        core::InventoryScan scan = do_scan();
        if (scan.ok) {
          std::vector<std::string> current = core::to_epc_set(scan.tags);
          const auto now_tp = std::chrono::steady_clock::now();
          if (now_tp - last_middle_pub >=
              std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                  std::chrono::duration<double>(middle_frame_interval_sec_))) {
            last_middle_pub = now_tp;
            RfidSession ctx = snapshot_context(initial);
            core::Verification verdict =
                core::judge_verification(baseline, current, ctx.authorized_tags);
            publish_frame(ctx, baseline, current, /*is_final=*/false, verdict);
          }
        }
      }
      interruptible_sleep(session_scan_gap_sec_);
    }

    // 2) 窗口结束后多轮确认取并集：RFID 存在漏读，"多轮任一读到即视为在场"，
    //    最大化避免把仍在柜内的标签误判成 TAKEN。
    std::set<std::string> final_union;
    bool any_ok = false;
    for (int k = 0; k < final_confirm_rounds_ && rclcpp::ok(); ++k) {
      core::InventoryScan scan = do_scan();
      if (scan.ok) {
        any_ok = true;
        for (auto & epc : core::to_epc_set(scan.tags)) final_union.insert(std::move(epc));
      }
      interruptible_sleep(session_scan_gap_sec_);
    }

    if (!any_ok) {
      // 保守兜底：最终核验期通讯全部失败，不发最终帧、不伪造 TAKEN，
      // 云端可经 cmd/query 对账或转售后人工核验（协议 §4.7 RFID_UNSTABLE）。
      RCLCPP_ERROR(this->get_logger(),
                   "RFID session task=%s: all %d final scans failed; "
                   "final frame suppressed to avoid false TAKEN",
                   initial.task_id.c_str(), final_confirm_rounds_);
      publish_device_alarm(
          "rfid-final-scan-failed-" + initial.task_id + "-" + initial.cabinet_id,
          "RFID_FINAL_SCAN_FAILED",
          robot_msgs::msg::AlarmEvent::LEVEL_CRITICAL,
          robot_msgs::msg::AlarmEvent::STATUS_ACTIVE,
          "RFID 最终确认连续 " + std::to_string(final_confirm_rounds_) +
              " 轮盘存全部失败，已抑制 FINAL 帧以防误判 TAKEN: task=" +
              initial.task_id + " cabinet=" + initial.cabinet_id + "，转人工/售后核验");
      return;
    }

    std::vector<std::string> final_current(final_union.begin(), final_union.end());
    RfidSession ctx = snapshot_context(initial);
    core::Verification verdict =
        core::judge_verification(baseline, final_current, ctx.authorized_tags);
    publish_frame(ctx, baseline, final_current, /*is_final=*/true, verdict);

    {
      std::lock_guard<std::mutex> lk(mu_);
      baseline_ = final_current;
      baseline_valid_ = true;
      baseline_stamp_ = std::chrono::steady_clock::now();
      // 会话结束后以最终场内集合重置滑动窗口，作为下一单开门前基线的起点
      baseline_window_.clear();
      baseline_window_.push_back(final_current);
    }

    RCLCPP_INFO(this->get_logger(),
                "RFID session FINAL: task=%s cabinet=%s verdict=%s "
                "baseline=%zu current=%zu diff=%zu",
                ctx.task_id.c_str(), ctx.cabinet_id.c_str(),
                core::verification_name(verdict), baseline.size(),
                final_current.size(),
                core::diff_sets(baseline, final_current).size());
  }

  // 取开门前基线：空闲滑动窗口并集（最近 N 轮）+ 触发瞬间补扫 M 轮的并集。
  // 解锁消息到达时门尚未被拉开/商品尚未取走，即时补扫安全，且能补上窗口外/漏读标签。
  // 返回 nullopt 表示读写器全程无有效响应、基线不可得（调用方应中止而非伪造结果）。
  std::optional<std::vector<std::string>> acquire_baseline(const RfidSession & req) {
    std::set<std::string> acc;
    {
      std::lock_guard<std::mutex> lk(mu_);
      for (const auto & round : baseline_window_) {
        for (const auto & epc : round) acc.insert(epc);
      }
    }
    const std::size_t idle_union_size = acc.size();

    int ok_rounds = 0;
    for (int i = 0; i < baseline_capture_rounds_ && rclcpp::ok(); ++i) {
      core::InventoryScan scan = do_scan();
      if (scan.ok) {
        ++ok_rounds;
        for (auto & epc : core::to_epc_set(scan.tags)) acc.insert(std::move(epc));
      }
      interruptible_sleep(0.2);
    }

    // 空闲窗口为空且补扫没有任何一轮通讯成功：无法区分"空柜"与"设备故障"，
    // 保守中止，避免空基线把所有 final 标签误判为 TAKEN。
    if (idle_union_size == 0 && ok_rounds == 0) {
      RCLCPP_ERROR(this->get_logger(),
                   "baseline capture failed for task=%s: idle window empty and %d "
                   "immediate scans all failed",
                   req.task_id.c_str(), baseline_capture_rounds_);
      return std::nullopt;
    }

    std::vector<std::string> baseline(acc.begin(), acc.end());
    {
      std::lock_guard<std::mutex> lk(mu_);
      baseline_ = baseline;
      baseline_valid_ = true;
      baseline_stamp_ = std::chrono::steady_clock::now();
    }
    RCLCPP_INFO(this->get_logger(),
                "pre-pick baseline locked for task=%s: %zu tags "
                "(idle_window_union=%zu, immediate_ok_rounds=%d/%d)",
                req.task_id.c_str(), baseline.size(), idle_union_size, ok_rounds,
                baseline_capture_rounds_);
    return baseline;
  }

  core::InventoryScan do_scan() {
    if (dry_run_) {
      core::InventoryScan scan;
      scan.ok = true;
      scan.sdk_ret = 0x00;
      for (const auto & epc : dry_run_tags()) scan.tags.push_back({epc, 0});
      return scan;
    }
    if (!ensure_open()) {
      core::InventoryScan scan;
      scan.ok = false;
      scan.error = "reader port unavailable";
      return scan;
    }
    core::InventoryScan scan = reader_->inventory();
    if (scan.ok) {
      consecutive_failures_ = 0;
      // 链路告警恢复边沿：同一 alarm_id 发 CLEARED，云端可自动解除工单/声光
      if (link_alarm_active_) {
        link_alarm_active_ = false;
        publish_device_alarm("rfid-reader-link", "RFID_READER_LINK",
                             robot_msgs::msg::AlarmEvent::LEVEL_CRITICAL,
                             robot_msgs::msg::AlarmEvent::STATUS_CLEARED,
                             "RFID 读写器链路已恢复: " + reader_->active_target());
      }
      return scan;
    }
    handle_scan_failure(scan);
    return scan;
  }

  void handle_scan_failure(const core::InventoryScan & scan) {
    // 0xF8 天线检测错误 / 0xFA 有标签但射频通信不畅：串口句柄仍然有效，多为密集标签
    // 场景下的瞬时射频问题，下一轮或多轮并集即可恢复。绝不能因此 close/reopen 串口
    // （实测重连后仍可能 0xF8，且重连空窗会漏掉取货窗口内的关键盘存）。
    const bool link_error = (scan.sdk_ret == 0x30 || scan.sdk_ret == 0x37);
    if (!link_error) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 3000,
                           "inventory round failed (ret=0x%02X): %s; retrying next round",
                           scan.sdk_ret, scan.error.c_str());
      return;
    }

    // 仅真正的链路/句柄错误（0x30 通讯错误、0x37 无效句柄）才累计并重连。
    ++consecutive_failures_;
    RCLCPP_WARN(this->get_logger(),
                "inventory link error (consecutive=%d): ret=0x%02X %s",
                consecutive_failures_, scan.sdk_ret, scan.error.c_str());
    if (consecutive_failures_ >= 3 && !dry_run_) {
      RCLCPP_ERROR(this->get_logger(),
                   "RFID link unhealthy after %d communication failures, closing for reopen",
                   consecutive_failures_);
      // 边沿触发一次 ACTIVE（不每轮刷屏）；下一次成功盘存时发同 id CLEARED
      if (!link_alarm_active_) {
        link_alarm_active_ = true;
        publish_device_alarm("rfid-reader-link", "RFID_READER_LINK",
                             robot_msgs::msg::AlarmEvent::LEVEL_CRITICAL,
                             robot_msgs::msg::AlarmEvent::STATUS_ACTIVE,
                             "RFID 读写器连续 " + std::to_string(consecutive_failures_) +
                                 " 次通讯失败（ret=0x" + [&] {
                                   char buf[8];
                                   std::snprintf(buf, sizeof(buf), "%02X", scan.sdk_ret);
                                   return std::string(buf);
                                 }() + "），正在重连: " + reader_->active_target());
      }
      reader_->close();
      consecutive_failures_ = 0;
      next_reopen_attempt_ = std::chrono::steady_clock::now();
    }
  }

  bool ensure_open() {
    if (dry_run_) return true;
    if (reader_->is_open()) return true;
    const auto now = std::chrono::steady_clock::now();
    if (now < next_reopen_attempt_) return false;
    next_reopen_attempt_ = now + std::chrono::seconds(5);  // 失败后退避 5s

    std::string err;
    if (!reader_->open(&err)) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                           "RFID open failed: %s", err.c_str());
      return false;
    }
    on_reader_opened();
    return true;
  }

  void on_reader_opened() {
    RCLCPP_INFO(this->get_logger(), "RFID reader opened: %s",
                reader_->active_target().c_str());
    if (reader_) {
      const std::string & ant_err = reader_->last_antenna_check_error();
      if (!ant_err.empty()) {
        RCLCPP_WARN(this->get_logger(), "SetCheckAnt setup warning: %s", ant_err.c_str());
      } else {
        RCLCPP_INFO(this->get_logger(), "inventory antenna detection: %s",
                    antenna_check_ ? "ON" : "OFF (SetCheckAnt=0x00)");
      }
    }
    if (power_dbm_ >= 0) {
      std::string err;
      if (!reader_->set_power(static_cast<uint8_t>(power_dbm_), &err)) {
        RCLCPP_WARN(this->get_logger(), "set rf power %d dBm failed: %s",
                    power_dbm_, err.c_str());
      }
    }
    core::UhfSdkReader::ReaderInfo info;
    std::string err;
    if (reader_->read_info(&info, &err)) {
      RCLCPP_INFO(this->get_logger(),
                  "reader info: type='%s' version='%s' protocols='%s' power=%d dBm ant=0x%02X",
                  info.reader_type.c_str(), info.version.c_str(),
                  info.protocols.c_str(), info.power_dbm, info.antenna_bitmap);
    } else {
      RCLCPP_WARN(this->get_logger(), "read reader info failed: %s", err.c_str());
    }
  }

  // 会话进行中若收到同 key 合并请求，取合并后的最新上下文（action_ids/授权清单）
  RfidSession snapshot_context(const RfidSession & fallback) {
    std::lock_guard<std::mutex> lk(mu_);
    if (active_.has_value()) return *active_;
    return fallback;
  }

  // 发布设备/会话级 AlarmEvent。alarm_id 必须确定性：云端按 alarm_id 去重，
  // 同一故障的 ACTIVE 与恢复 CLEARED 必须使用相同 id。
  void publish_device_alarm(const std::string & alarm_id, const std::string & code,
                            uint8_t level, uint8_t status, const std::string & message) {
    robot_msgs::msg::AlarmEvent a;
    a.header.msg_id = cart_id_ + "-alarm-" + std::to_string(++seq_);
    a.header.timestamp_ms = now_ms();
    a.header.protocol_version = "1.3";
    a.header.cart_id = cart_id_;
    a.alarm_id = alarm_id;
    a.module_id = "driver_rfid";
    a.level = level;
    a.code = code;
    a.status = status;
    a.message = message;
    pub_alarm_->publish(a);
    if (status == robot_msgs::msg::AlarmEvent::STATUS_CLEARED) {
      RCLCPP_INFO(this->get_logger(), "rfid alarm CLEARED: id=%s code=%s",
                  alarm_id.c_str(), code.c_str());
    } else {
      RCLCPP_WARN(this->get_logger(), "rfid alarm ACTIVE: id=%s level=%u code=%s",
                  alarm_id.c_str(), static_cast<unsigned>(level), code.c_str());
    }
  }

  void publish_frame(const RfidSession & ctx,
                     const std::vector<std::string> & baseline,
                     const std::vector<std::string> & current, bool is_final,
                     core::Verification verdict) {
    RfidInventory m;
    m.header.msg_id = cart_id_ + "-rfid-" + std::to_string(++seq_);
    m.header.timestamp_ms = now_ms();
    m.header.protocol_version = "1.3";
    m.header.cart_id = cart_id_;

    m.task_id = ctx.task_id;
    m.action_id = ctx.action_id;
    m.transaction_id = ctx.transaction_id;
    m.cabinet_id = ctx.cabinet_id;
    m.action_ids = ctx.action_ids;

    m.baseline_tags = baseline;
    m.current_tags = current;

    const std::vector<core::TagDiff> diffs = core::diff_sets(baseline, current);
    m.diff_tags.reserve(diffs.size());
    for (const auto & d : diffs) {
      RfidDiff rd;
      rd.rfid_code = d.epc;
      rd.status = (d.status == core::DiffStatus::Taken) ? RfidDiff::STATUS_TAKEN
                                                       : RfidDiff::STATUS_ADDED;
      m.diff_tags.push_back(std::move(rd));
    }

    m.verification_result = static_cast<uint8_t>(verdict);
    m.is_final = is_final;
    pub_rfid_->publish(m);

    RCLCPP_INFO(this->get_logger(),
                "rfid/inventory %s: task=%s cabinet=%s cur=%zu diff=%zu verdict=%s",
                is_final ? "FINAL " : "MIDDLE", ctx.task_id.c_str(),
                ctx.cabinet_id.c_str(), current.size(), m.diff_tags.size(),
                core::verification_name(verdict));
  }

  // 可被 stop_ 快速唤醒的睡眠（析构时最多 50ms 退出）
  void interruptible_sleep(double seconds) {
    const auto end =
        std::chrono::steady_clock::now() +
        std::chrono::duration_cast<std::chrono::steady_clock::duration>(
            std::chrono::duration<double>(seconds));
    std::unique_lock<std::mutex> lk(mu_);
    while (!stop_ && std::chrono::steady_clock::now() < end) {
      cv_.wait_for(lk, std::chrono::milliseconds(50));
    }
  }

  // ---- 配置 ----
  std::string transport_ = "auto";
  core::RfidTransport transport_enum_ = core::RfidTransport::Auto;
  std::string tcp_host_ = "192.168.2.190";
  int tcp_port_ = 6000;
  uint8_t tcp_reader_address_ = 0xFF;
  int tcp_connect_timeout_ms_ = 1500;
  std::string device_;
  int baudrate_ = 115200;
  uint8_t reader_address_ = 0;
  uint8_t antenna_ = 0x80;
  uint8_t q_value_ = 4;
  uint8_t session_gen2_ = 0;
  uint8_t scantime_ds_ = 30;
  int power_dbm_ = -1;
  bool antenna_check_ = false;
  bool dry_run_ = false;
  bool idle_poll_enabled_ = true;
  double idle_interval_sec_ = 5.0;
  double session_duration_sec_ = 30.0;
  double session_scan_gap_sec_ = 0.3;
  int baseline_window_rounds_ = 4;
  int baseline_capture_rounds_ = 2;
  int final_confirm_rounds_ = 5;
  double middle_frame_interval_sec_ = 1.0;
  bool publish_intermediate_frames_ = true;
  std::string cart_id_;

  // ---- ROS ----
  rclcpp::Publisher<RfidInventory>::SharedPtr pub_rfid_;
  rclcpp::Publisher<robot_msgs::msg::AlarmEvent>::SharedPtr pub_alarm_;
  rclcpp::Subscription<RfidSession>::SharedPtr sub_session_;

  // ---- SDK / 线程 ----
  std::unique_ptr<core::UhfSdkReader> reader_;
  std::thread worker_;
  std::mutex mu_;
  std::condition_variable cv_;
  bool stop_ = false;
  std::deque<RfidSession> queue_;
  std::optional<RfidSession> active_;

  // ---- 开门前基线（mu_ 保护）----
  // 最近 N 轮空闲盘存的 EPC 集合（滑动窗口），baseline_ 为其并集快照
  std::deque<std::vector<std::string>> baseline_window_;
  std::vector<std::string> baseline_;
  bool baseline_valid_ = false;
  std::chrono::steady_clock::time_point baseline_stamp_{};

  // ---- 链路健康（仅 worker 线程访问，无需锁）----
  int consecutive_failures_ = 0;
  bool link_alarm_active_ = false;  // RFID_READER_LINK 告警边沿去重
  std::chrono::steady_clock::time_point next_reopen_attempt_{};

  std::atomic<uint64_t> seq_{0};
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<DriverRfidNode>());
  rclcpp::shutdown();
  return 0;
}
