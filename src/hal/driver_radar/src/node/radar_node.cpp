// =============================================================================
// radar_node.cpp — SR71/AFM711 毫米波雷达的 ROS 壳（L2-HAL）
// -----------------------------------------------------------------------------
// 分层接口裁决 D6：本文件只做 ROS 收发，COM 帧解析全在 radar_core.hpp。
//
// 职责：
//   - 打开 /dev/cart_485_radar（115200bps，COM 口，雷达主动推送）
//   - 持续 poll+read 字节流，累积到 rx_buf_
//   - 用 radar_core::find_frame_len 切帧（AA AA ... 55 55）
//   - 按帧ID 0x60A（列表头）/0x60B（单目标）解析
//   - 收齐一帧目标则发布到 /sensor/radar/targets (RadarFrame)
// =============================================================================
#include "rclcpp/rclcpp.hpp"
#include "driver_radar/radar_core.hpp"
#include "driver_radar/radar_serial.hpp"

#include "robot_msgs/msg/radar_frame.hpp"
#include "robot_msgs/msg/radar_target.hpp"

#include <atomic>
#include <memory>
#include <string>
#include <vector>

using robot_msgs::msg::RadarFrame;
using robot_msgs::msg::RadarTarget;
namespace core = driver_radar::core;

class RadarNode : public rclcpp::Node {
 public:
  RadarNode() : Node("driver_radar") {
    this->declare_parameter("cart_id", "cart-0000001");
    this->declare_parameter("serial_port", "/dev/cart_485_radar");
    this->declare_parameter("baud_rate", 115200);
    this->declare_parameter("radar_frame", "front_radar");
    this->declare_parameter("read_hz", 50.0);  // poll 频率

    cart_id_ = this->get_parameter("cart_id").as_string();
    radar_frame_id_ = this->get_parameter("radar_frame").as_string();

    // ---- 发布 ----
    pub_targets_ = this->create_publisher<RadarFrame>("/sensor/radar/targets", 10);

    // ---- 打开串口 ----
    core::RadarSerialConfig cfg;
    cfg.port = this->get_parameter("serial_port").as_string();
    cfg.baudrate = static_cast<uint32_t>(this->get_parameter("baud_rate").as_int());
    cfg.poll_timeout_ms = 20;  // 20ms poll，配合 50Hz read tick
    serial_ = std::make_unique<core::RadarSerial>(cfg);
    std::string err;
    if (!serial_->open(&err)) {
      RCLCPP_ERROR(this->get_logger(), "radar serial open FAILED: %s", err.c_str());
    } else {
      RCLCPP_INFO(this->get_logger(),
                  "driver_radar started: port=%s baud=%d frame=%s",
                  cfg.port.c_str(), cfg.baudrate, radar_frame_id_.c_str());
    }

    // ---- 周期 poll+read ----
    double hz = std::max(1.0, this->get_parameter("read_hz").as_double());
    timer_ = this->create_wall_timer(
        std::chrono::milliseconds(static_cast<int>(1000.0 / hz)),
        std::bind(&RadarNode::read_tick, this));
  }

 private:
  void read_tick() {
    if (!serial_ || !serial_->is_open()) return;

    // 1. 非阻塞读一批字节
    std::vector<uint8_t> chunk;
    std::string err;
    if (!serial_->read_some(chunk, &err)) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                           "radar read error: %s", err.c_str());
      return;
    }
    if (chunk.empty()) return;

    // 2. 累积到接收缓冲
    rx_buf_.insert(rx_buf_.end(), chunk.begin(), chunk.end());

    // 3. 从缓冲开头找完整帧
    size_t i = 0;
    while (i < rx_buf_.size()) {
      // 快速找帧头：不是 AA AA 就丢弃该字节（抗噪声）
      if (i + 1 < rx_buf_.size() && rx_buf_[i] != 0xAA) {
        ++i;
        continue;
      }
      size_t flen = core::find_frame_len(rx_buf_.data() + i, rx_buf_.size() - i);
      if (flen == 0) break;  // 不完整，等下次累积

      const uint8_t* f = rx_buf_.data() + i;
      uint16_t fid = core::frame_id_of(f);
      const uint8_t* data = core::frame_data_of(f);

      if (fid == core::FRAME_ID_TARGET_LIST) {
        uint8_t nobj = 0; uint16_t mcnt = 0;
        core::parse_list_header(data, nobj, mcnt);
        pending_count_ = nobj;
        meas_count_ = mcnt;
        targets_.clear();
      } else if (fid == core::FRAME_ID_TARGET) {
        auto t = core::parse_target(data);
        RadarTarget rt;
        rt.target_id = t.target_id;
        rt.dist_long_m = t.dist_long_m;
        rt.dist_lat_m = t.dist_lat_m;
        rt.vrel_long_mps = t.vrel_long_mps;
        rt.vrel_lat_mps = t.vrel_lat_mps;
        rt.rcs_db = t.rcs_db;
        rt.dyn_prop = t.dyn_prop;
        targets_.push_back(rt);
        // 收齐一帧目标则发布（0x60A 说有 N 个，收到 N 个 0x60B）
        if (pending_count_ > 0 && targets_.size() >= pending_count_) {
          publish_frame();
          pending_count_ = 0;
        }
      }
      i += flen;
    }

    // 4. 清理已消费的字节（保留尚未处理的尾部）
    if (i > 0) rx_buf_.erase(rx_buf_.begin(), rx_buf_.begin() + i);

    // 防止缓冲无限增长（异常情况下）
    if (rx_buf_.size() > 4096) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                           "radar rx_buf overflow, dropping");
      rx_buf_.clear();
    }
  }

  void publish_frame() {
    RadarFrame f;
    f.header.msg_id = cart_id_ + "-radar-" + std::to_string(++seq_);
    f.header.timestamp_ms = this->now().nanoseconds() / 1'000'000;
    f.header.protocol_version = "1.3";
    f.header.cart_id = cart_id_;
    f.radar_frame = radar_frame_id_;
    f.meas_count = meas_count_;
    f.target_count = static_cast<uint32_t>(targets_.size());
    f.targets = targets_;
    pub_targets_->publish(f);
  }

  // ---- 状态 ----
  std::string cart_id_;
  std::string radar_frame_id_;
  std::unique_ptr<core::RadarSerial> serial_;
  std::vector<uint8_t> rx_buf_;          // 接收缓冲（跨 tick 累积）
  uint8_t pending_count_{0};              // 0x60A 声明的本帧目标数
  uint16_t meas_count_{0};
  std::vector<RadarTarget> targets_;     // 本帧已收到的目标
  std::atomic<uint64_t> seq_{0};

  // ---- ROS 句柄 ----
  rclcpp::Publisher<RadarFrame>::SharedPtr pub_targets_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<RadarNode>());
  rclcpp::shutdown();
  return 0;
}
