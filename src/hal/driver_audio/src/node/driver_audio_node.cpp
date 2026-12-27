// =============================================================================
// driver_audio_node.cpp — 语音播报 ROS 壳（双设备 + 云端 CRUD 版）
// -----------------------------------------------------------------------------
// 架构约束（接口裁决 D6）：只做 ROS 适配 + 编排；SQLite 存储/帧拼装/串口 IO 全在 core/
//
// **两大输入**：
//   1) /voice_play（业务节点 + 云端 cmd/voice）：
//      - scene 非空 → 查 SQLite 取该 device_index+scene 的 enabled 条目，顺序播报
//      - scene 空 → 播报 msg.text
//      - 每条 item 的 device_index 从 DB 行读取；云端直传用 msg.device_index（默认 0）
//   2) /voice/library/cmd（云端 cmd/voice_config → bridge 解码转发）：
//      - QUERY / ADD / UPDATE / DELETE / REPLACE（条目级）
//      - ADD_DEVICE / UPDATE_DEVICE / DELETE_DEVICE（设备级）
//      - 处理完立即发 cmd/ack + 发 /voice/library/report 全量上报
//
// **输出**：
//   - /cmd/ack（复用现有 topic，bridge 转 MQTT cmd/ack）
//   - /voice/library/report（bridge 转 MQTT voice/library 上行）
//   - N 个 TtsRs485 实例（每个 enabled 设备一个，热重载支持）
//
// 线程模型（经验 2023763）：worker 只按值捕获 shared_ptr，析构 join。
// =============================================================================
#include "rclcpp/rclcpp.hpp"
#include "robot_msgs/msg/command_ack.hpp"
#include "robot_msgs/msg/voice_play.hpp"
#include "robot_msgs/msg/voice_library_command.hpp"
#include "robot_msgs/msg/voice_library_item.hpp"
#include "robot_msgs/msg/voice_library_device.hpp"
#include "robot_msgs/msg/voice_library_report.hpp"

#include "driver_audio/core/voice_store.hpp"
#include "driver_audio/core/tts_rs485.hpp"

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <deque>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

using robot_msgs::msg::CommandAck;
using robot_msgs::msg::VoicePlay;
using robot_msgs::msg::VoiceLibraryCommand;
using robot_msgs::msg::VoiceLibraryItem;
using robot_msgs::msg::VoiceLibraryDevice;
using robot_msgs::msg::VoiceLibraryReport;
namespace core = driver_audio::core;

namespace {

int64_t now_ms() {
  return std::chrono::duration_cast<std::chrono::milliseconds>(
             std::chrono::system_clock::now().time_since_epoch())
      .count();
}

// 硬件固定映射：device_index N → /dev/cart_485_port(N + 2)
// （RK3588 上 CH9344 USB-485 共 8 路，语音模块硬接在 port2/port3）
inline std::string device_index_to_port(uint8_t idx) {
  return "/dev/cart_485_port" + std::to_string(static_cast<int>(idx) + 2);
}

// 把 VoiceStore 结构体 → ROS msg（device_index 从 uint8 → uint8；值相同）
VoiceLibraryItem to_ros_item(const core::VoiceLibraryItem & it) {
  VoiceLibraryItem m;
  m.header = robot_msgs::msg::ProtocolHeader{};
  m.id = it.id;
  m.device_index = it.device_index;
  m.scene = it.scene;
  m.text = it.text;
  m.speaker = it.speaker;
  m.volume = it.volume;
  m.enabled = it.enabled;
  m.sort_order = it.sort_order;
  m.updated_at = it.updated_at;
  return m;
}
VoiceLibraryDevice to_ros_device(const core::VoiceLibraryDevice & d) {
  VoiceLibraryDevice m;
  m.device_index = d.device_index;
  m.name = d.name;
  m.port = d.port;
  m.baudrate = d.baudrate;
  m.default_speaker = d.default_speaker;
  m.default_volume = d.default_volume;
  m.timeout = d.timeout;
  m.inter_msg_ms = d.inter_msg_ms;
  m.enabled = d.enabled;
  return m;
}

// 反向：ROS msg → VoiceStore 结构体（ADD/UPDATE 时用）
core::VoiceLibraryItem from_ros_item(const VoiceLibraryItem & m) {
  core::VoiceLibraryItem it;
  it.id = m.id;
  it.device_index = m.device_index;
  it.scene = m.scene;
  it.text = m.text;
  it.speaker = m.speaker;
  it.volume = m.volume;
  it.enabled = m.enabled;
  it.sort_order = m.sort_order;
  return it;
}
core::VoiceLibraryDevice from_ros_device(const VoiceLibraryDevice & m) {
  core::VoiceLibraryDevice d;
  d.device_index = m.device_index;
  d.name = m.name;
  d.port = m.port;  // 实际由 dispatch 用 device_index_to_port 覆盖
  d.baudrate = 9600;  // BY-E001 固定，云端不可改
  d.default_speaker = m.default_speaker;
  d.default_volume = m.default_volume;
  d.timeout = m.timeout;
  d.inter_msg_ms = m.inter_msg_ms;
  d.enabled = m.enabled;
  return d;
}

// 组装 CommandAck（统一构造，避免各处手动拼 header/status）
CommandAck make_ack(const std::string & ack_msg_id, const std::string & ack_topic,
                    CommandAck::_status_type status, const std::string & cart_id,
                    const std::string & error_code = "",
                    uint8_t query_result = CommandAck::QR_NONE) {
  CommandAck a;
  a.header.msg_id = "ack-" + ack_msg_id;
  a.header.timestamp_ms = now_ms();
  a.header.protocol_version = "1.3";
  a.header.cart_id = cart_id;
  a.ack_msg_id = ack_msg_id;
  a.ack_topic = ack_topic;
  a.status = status;
  a.error_code = error_code;
  a.query_result = query_result;
  return a;
}

}  // namespace

// =============================================================================
// VoiceQueue — VoicePlay 播报队列（worker 与回调共享）
// =============================================================================
struct VoiceQueue {
  std::deque<VoicePlay> dq;
  std::mutex mtx;
  std::condition_variable cv;
};

class DriverAudioNode : public rclcpp::Node {
 public:
  DriverAudioNode() : Node("driver_audio"), logger_(this->get_logger()) {
    // ---- 参数 ----
    this->declare_parameter("db_path", "/opt/roto_ws/data/voice/voice.db");
    this->declare_parameter("dry_run", true);  // 联调默认：串口打不开只打日志

    const std::string db_path = this->get_parameter("db_path").as_string();
    const bool dry_run = this->get_parameter("dry_run").as_bool();
    dry_run_ = dry_run;
    cart_id_ = "cart-0000001";  // 实际部署从 bridge 参数同步；此处保守占位

    // ---- 存储 ----
    store_ = std::make_shared<core::VoiceStore>();
    if (!store_->open(db_path)) {
      RCLCPP_ERROR(logger_, "open voice db failed: %s", db_path.c_str());
    }

    // ---- 设备 → TtsRs485 实例映射（每个 enabled 设备一台；热重载）----
    {
      std::lock_guard<std::mutex> lk(tts_mtx_);
      build_tts_map_locked(dry_run);
    }

    // ---- 播报队列 + worker ----
    q_ = std::make_shared<VoiceQueue>();
    stop_ = std::make_shared<std::atomic<bool>>(false);
    worker_ = std::thread([this] { worker_loop(); });

    // ---- 订阅 ----
    sub_voice_play_ = this->create_subscription<VoicePlay>(
        "/voice_play", 10,
        std::bind(&DriverAudioNode::on_voice_play, this, std::placeholders::_1));
    sub_voice_cmd_ = this->create_subscription<VoiceLibraryCommand>(
        "/voice/library/cmd", 10,
        std::bind(&DriverAudioNode::on_voice_cmd, this, std::placeholders::_1));

    // ---- 发布 ----
    pub_ack_ = this->create_publisher<CommandAck>("/cmd/ack", 10);
    pub_report_ = this->create_publisher<VoiceLibraryReport>("/voice/library/report", 10);

    // 启动时立即发一次 report（让云端能"读取现有"）
    publish_report();

    // ---- 启动日志 ----
    std::ostringstream oss;
    auto devs = store_->list_all_devices();
    auto items = store_->list_all_items();
    for (auto & d : devs) {
      oss << "  dev" << static_cast<int>(d.device_index)
          << " port=" << device_index_to_port(d.device_index)
          << " spk=" << d.default_speaker
          << " vol=" << static_cast<int>(d.default_volume)
          << " enabled=" << (d.enabled ? "Y" : "N");
      auto it_cnt = std::count_if(items.begin(), items.end(), [&](const auto & it) {
        return it.device_index == d.device_index;
      });
      oss << " items=" << it_cnt;
    }
    RCLCPP_INFO(logger_,
        "driver_audio started: db=%s tts_instances=%zu dry_run=%d %s",
        db_path.c_str(), devs.size(), dry_run, oss.str().c_str());
  }

  ~DriverAudioNode() override {
    stop_->store(true);
    {
      std::lock_guard<std::mutex> lk(q_->mtx);
      q_->cv.notify_all();
    }
    if (worker_.joinable()) worker_.join();
  }

 private:
  // ===========================================================================
  // Tts 实例管理（热重载：设备配置变更后重建映射）
  // ===========================================================================
  void build_tts_map_locked(bool dry_run) {
    tts_map_.clear();
    auto devs = store_->list_all_devices();
    for (const auto & d : devs) {
      if (!d.enabled) continue;
      auto tts = std::make_shared<core::TtsRs485>();
      auto log = [logger = logger_, idx = static_cast<int>(d.device_index)](const std::string & s) {
        RCLCPP_INFO(logger, "[dev%d] %s", idx, s.c_str());
      };
      tts->set_logger(log);
      tts->open(device_index_to_port(d.device_index), 9600, static_cast<double>(d.timeout), dry_run);
      tts_map_.emplace(d.device_index, tts);
    }
  }

  std::shared_ptr<core::TtsRs485> get_tts(uint8_t device_index) {
    std::lock_guard<std::mutex> lk(tts_mtx_);
    auto it = tts_map_.find(device_index);
    if (it != tts_map_.end()) return it->second;
    // 找不到目标设备 → 降级到 0（主设备），避免完全不报
    auto it0 = tts_map_.find(0);
    return it0 != tts_map_.end() ? it0->second : nullptr;
  }

  bool find_device_config(uint8_t device_index, core::VoiceLibraryDevice & out) const {
    return store_->find_device(device_index, out);
  }

  // ===========================================================================
  // VoicePlay 回调（只入队）
  // ===========================================================================
  void on_voice_play(const VoicePlay::SharedPtr msg) {
    std::lock_guard<std::mutex> lk(q_->mtx);
    if (msg->priority == VoicePlay::PRIORITY_ALARM) q_->dq.push_front(*msg);
    else q_->dq.push_back(*msg);
    q_->cv.notify_one();
  }

  void worker_loop() {
    auto stop = stop_;
    auto q = q_;
    auto store = store_;
    while (rclcpp::ok() && !stop->load()) {
      VoicePlay msg;
      {
        std::unique_lock<std::mutex> lk(q->mtx);
        q->cv.wait_for(lk, std::chrono::milliseconds(500), [&] {
          return !q->dq.empty() || stop->load() || !rclcpp::ok();
        });
        if (q->dq.empty()) continue;
        msg = q->dq.front(); q->dq.pop_front();
      }
      try {
        handle_voice_play(msg, store);
      } catch (const std::exception & e) {
        RCLCPP_ERROR(logger_, "handle voice failed: %s", e.what());
      }
    }
  }

  void handle_voice_play(const VoicePlay & msg, const std::shared_ptr<core::VoiceStore> & store) {
    uint8_t dev_idx = msg.device_index;  // 0=默认（可能没设备 0 的配置）
    // 如果 DB 里根本没有任何设备（启动前迁移异常），降级到 dry-run 日志
    auto devs = store->list_all_devices();
    if (devs.empty()) {
      RCLCPP_WARN(logger_, "no devices configured in DB; skip speak");
      return;
    }

    // 解析目标设备配置
    core::VoiceLibraryDevice dev;
    const bool dev_ok = store->find_device(dev_idx, dev);
    if (!dev_ok && dev_idx != 0) {
      // 指定的设备不存在 → 降级到 0
      dev_idx = 0;
      store->find_device(0, dev);
    }

    auto tts = get_tts(dev_idx);
    if (!tts) {
      RCLCPP_WARN(logger_, "no tts instance for device_index=%u (not enabled?); skip", dev_idx);
      return;
    }

    int inter_msg_ms = dev.inter_msg_ms;
    int def_speaker = dev.default_speaker;
    int def_volume = dev.default_volume;

    if (!msg.scene.empty()) {
      auto contents = store->get_scene_contents(dev_idx, msg.scene);
      if (contents.empty()) {
        RCLCPP_WARN(logger_, "scene='%s' dev=%u: no enabled contents in DB",
                    msg.scene.c_str(), dev_idx);
        return;
      }
      RCLCPP_INFO(logger_, "scene='%s' dev=%u: %zu contents",
                  msg.scene.c_str(), dev_idx, contents.size());
      for (size_t i = 0; i < contents.size(); ++i) {
        const auto & c = contents[i];
        // 每条 item 的 speaker/volume 解析：item 显式值 > dev 默认 > fallback 全局（已在 dev.default_*）
        int spk = c.speaker ? c.speaker : def_speaker;
        int vol = c.volume ? c.volume : def_volume;
        int gap = (i > 0) ? inter_msg_ms : 0;
        tts->speak(c.text, spk, vol, gap);
      }
    } else {
      int spk = msg.speaker ? msg.speaker : def_speaker;
      int vol = msg.volume ? msg.volume : def_volume;
      tts->speak(msg.text, spk, vol, inter_msg_ms);
    }
  }

  // ===========================================================================
  // VoiceLibraryCommand（云端 CRUD）
  // ===========================================================================
  void on_voice_cmd(const VoiceLibraryCommand::SharedPtr msg) {
    if (!msg) return;
    const std::string & action = msg->action;
    std::string err;
    bool ok = dispatch_voice_action(*msg, err);
    // ACK
    auto status = ok ? CommandAck::ACK_SUCCESS : CommandAck::ACK_FAILED;
    auto qr = ok ? CommandAck::QR_NONE : CommandAck::QR_NOT_FOUND;
    CommandAck ack = make_ack(msg->header.msg_id, "cmd/voice_config",
                              status, cart_id_, ok ? "" : err, qr);
    pub_ack_->publish(ack);
    if (!ok) {
      RCLCPP_WARN(logger_, "cmd/voice_config action=%s rejected: %s",
                  action.c_str(), err.c_str());
      return;
    }
    // 成功后统一重发 report（云端看到最新全量）
    publish_report();
    // 设备管理动作：热重载 Tts 实例（如果设备 enabled/port 变了）
    if (action == VoiceLibraryCommand::ACTION_ADD_DEVICE ||
        action == VoiceLibraryCommand::ACTION_UPDATE_DEVICE ||
        action == VoiceLibraryCommand::ACTION_DELETE_DEVICE) {
      std::lock_guard<std::mutex> lk(tts_mtx_);
      build_tts_map_locked(dry_run_);
      RCLCPP_INFO(logger_, "tts map rebuilt after device change, instances=%zu",
                  tts_map_.size());
    }
  }

  bool dispatch_voice_action(const VoiceLibraryCommand & cmd, std::string & err) {
    auto store = store_;
    if (!store->is_open()) { err = "db not open"; return false; }

    // ---- QUERY ----
    if (cmd.action == VoiceLibraryCommand::ACTION_QUERY) {
      // 直接返回；caller 会 publish_report
      return true;
    }

    // ---- ADD ----
    if (cmd.action == VoiceLibraryCommand::ACTION_ADD) {
      if (cmd.item.scene.empty() || cmd.item.text.empty()) { err = "ADD: item.scene/text required"; return false; }
      // 目标设备必须存在（未指定=0）
      uint8_t di = cmd.item.device_index ? cmd.item.device_index : 0;
      core::VoiceLibraryDevice dev;
      if (!store->find_device(di, dev)) { err = "ADD: device_index=" + std::to_string(di) + " not found"; return false; }
      auto it = from_ros_item(cmd.item);
      it.device_index = di;
      int new_id = store->insert_item(it);
      if (new_id <= 0) { err = "ADD: insert failed"; return false; }
      RCLCPP_INFO(logger_, "voice ADD id=%d device=%u scene=%s", new_id, di, it.scene.c_str());
      return true;
    }

    // ---- UPDATE ----
    // 局部更新语义（云端 JSON 只带部分字段时，未传字段保持库中原值，避免被默认值清空）
    if (cmd.action == VoiceLibraryCommand::ACTION_UPDATE) {
      if (cmd.item.id <= 0) { err = "UPDATE: item.id required"; return false; }
      core::VoiceLibraryItem existing;
      if (!store->find_item(cmd.item.id, existing)) {
        err = "UPDATE: id=" + std::to_string(cmd.item.id) + " not found"; return false;
      }
      auto it = core::VoiceStore::merge_item_update(
          existing, from_ros_item(cmd.item), cmd.item_fields_mask);
      // 合并后目标设备必须存在（未传 device_index 时沿用库中原值）
      core::VoiceLibraryDevice dev;
      if (!store->find_device(it.device_index, dev)) {
        err = "UPDATE: device_index=" + std::to_string(it.device_index) + " not found"; return false;
      }
      if (!store->update_item(it)) { err = "UPDATE: id=" + std::to_string(it.id) + " not found"; return false; }
      RCLCPP_INFO(logger_, "voice UPDATE id=%d device=%u", it.id, it.device_index);
      return true;
    }

    // ---- DELETE ----
    if (cmd.action == VoiceLibraryCommand::ACTION_DELETE) {
      if (cmd.item.id <= 0) { err = "DELETE: item.id required"; return false; }
      if (!store->delete_item(cmd.item.id)) { err = "DELETE: id=" + std::to_string(cmd.item.id) + " not found"; return false; }
      RCLCPP_INFO(logger_, "voice DELETE id=%d", cmd.item.id);
      return true;
    }

    // ---- REPLACE ----
    if (cmd.action == VoiceLibraryCommand::ACTION_REPLACE) {
      if (cmd.items.empty()) { err = "REPLACE: items[] required (even empty)"; return false; }
      uint8_t di = cmd.device_index;
      // 验证所有 items 的 device_index 合法（若 REPLACE 是单设备模式，全部 items.device_index 必须等于 di）
      for (const auto & m : cmd.items) {
        core::VoiceLibraryDevice dev;
        if (!store->find_device(m.device_index, dev)) {
          err = "REPLACE: device_index=" + std::to_string(m.device_index) + " not found in item";
          return false;
        }
      }
      std::vector<core::VoiceLibraryItem> items;
      items.reserve(cmd.items.size());
      for (const auto & m : cmd.items) {
        items.push_back(from_ros_item(m));
      }
      if (!store->replace_items(di, items)) { err = "REPLACE: transaction failed"; return false; }
      RCLCPP_INFO(logger_, "voice REPLACE device_index=%u items=%zu", di, items.size());
      return true;
    }

    // ---- ADD_DEVICE ----
    if (cmd.action == VoiceLibraryCommand::ACTION_ADD_DEVICE) {
      core::VoiceLibraryDevice existing_dev;
      if (store->find_device(cmd.device.device_index, existing_dev)) {
        err = "ADD_DEVICE: device_index=" + std::to_string(cmd.device.device_index) + " already exists"; return false;
      }
      auto d = from_ros_device(cmd.device);
      d.port = device_index_to_port(d.device_index);  // 硬编码，云端不可改
      if (!store->insert_device(d)) { err = "ADD_DEVICE: insert failed"; return false; }
      RCLCPP_INFO(logger_, "device ADD index=%u port=%s", d.device_index, d.port.c_str());
      return true;
    }

    // ---- UPDATE_DEVICE ----
    if (cmd.action == VoiceLibraryCommand::ACTION_UPDATE_DEVICE) {
      core::VoiceLibraryDevice existing;
      if (!store->find_device(cmd.device.device_index, existing)) {
        err = "UPDATE_DEVICE: device_index=" + std::to_string(cmd.device.device_index) + " not found"; return false;
      }
      auto d = core::VoiceStore::merge_device_update(
          existing, from_ros_device(cmd.device), cmd.device_fields_mask);
      d.port = device_index_to_port(d.device_index);  // port 硬编码，不允许改
      d.baudrate = 9600;                              // BY-E001 固定，云端不可改
      if (!store->update_device(d)) { err = "UPDATE_DEVICE: update failed"; return false; }
      RCLCPP_INFO(logger_, "device UPDATE index=%u", d.device_index);
      return true;
    }

    // ---- DELETE_DEVICE ----
    if (cmd.action == VoiceLibraryCommand::ACTION_DELETE_DEVICE) {
      core::VoiceLibraryDevice existing;
      if (!store->find_device(cmd.device.device_index, existing)) {
        err = "DELETE_DEVICE: device_index=" + std::to_string(cmd.device.device_index) + " not found"; return false;
      }
      if (!store->delete_device(cmd.device.device_index)) { err = "DELETE_DEVICE: cascade failed"; return false; }
      RCLCPP_INFO(logger_, "device DELETE index=%u", cmd.device.device_index);
      return true;
    }

    err = "unknown action: " + cmd.action;
    return false;
  }

  // ===========================================================================
  // 全量上报（启动时 + 每次写库成功后）
  // ===========================================================================
  void publish_report() {
    auto store = store_;
    auto report = std::make_shared<VoiceLibraryReport>();
    report->header.msg_id = "vl-" + std::to_string(now_ms());
    report->header.timestamp_ms = now_ms();
    report->header.protocol_version = "1.3";
    report->header.cart_id = cart_id_;
    for (const auto & d : store->list_all_devices()) {
      report->devices.push_back(to_ros_device(d));
    }
    for (const auto & it : store->list_all_items()) {
      report->items.push_back(to_ros_item(it));
    }
    pub_report_->publish(*report);
  }

  // ===========================================================================
  rclcpp::Logger logger_;
  rclcpp::Subscription<VoicePlay>::SharedPtr sub_voice_play_;
  rclcpp::Subscription<VoiceLibraryCommand>::SharedPtr sub_voice_cmd_;
  rclcpp::Publisher<CommandAck>::SharedPtr pub_ack_;
  rclcpp::Publisher<VoiceLibraryReport>::SharedPtr pub_report_;

  std::shared_ptr<core::VoiceStore> store_;
  std::shared_ptr<VoiceQueue> q_;
  std::shared_ptr<std::atomic<bool>> stop_;
  std::thread worker_;

  // 多设备 Tts 实例：device_index → shared_ptr<TtsRs485>（热重载）
  mutable std::mutex tts_mtx_;
  std::unordered_map<uint8_t, std::shared_ptr<core::TtsRs485>> tts_map_;
  bool dry_run_ = true;
  std::string cart_id_;
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<DriverAudioNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
