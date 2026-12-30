// =============================================================================
// radar_node.cpp — SR71/AFM711 毫米波雷达的 ROS 壳（L2-HAL）
// -----------------------------------------------------------------------------
// 分层接口裁决 D6：本文件只做 ROS 收发，COM 帧解析全在 radar_core.hpp。
//
// 职责（骨架版）：
//   - 从 /dev/cart_485_port11（115200bps，COM 口）读雷达主动推送的字节流
//   - 用 radar_core 切帧（AA AA ... 55 55）+ 按帧ID 0x60A/0x60B 解析目标
//   - 发布到 /sensor/radar/targets (RadarFrame)
//
// 串口接入位置（后续填）：
//   - read_stream() 里读真实串口字节流；当前骨架 stub，先把解析链与 topic 跑通。
// =============================================================================
#include "rclcpp/rclcpp.hpp"
#include "driver_radar/radar_core.hpp"

#include "robot_msgs/msg/radar_frame.hpp"
#include "robot_msgs/msg/radar_target.hpp"

#include <array>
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
    this->declare_parameter("serial_port", "/dev/cart_485_port11");
    this->declare_parameter("baud_rate", 115200);
    this->declare_parameter("radar_frame", "front_radar");
    this->declare_parameter("poll_hz", 20.0);

    cart_id_ = this->get_parameter("cart_id").as_string();
    radar_frame_id_ = this->get_parameter("radar_frame").as_string();

    // ---- 发布 ----
    pub_targets_ = this->create_publisher<RadarFrame>("/sensor/radar/targets", 10);

    // ---- 周期读串口（默认 20Hz）----
    double hz = std::max(1.0, this->get_parameter("poll_hz").as_double());
    timer_ = this->create_wall_timer(
        std::chrono::milliseconds(static_cast<int>(1000.0 / hz)),
        std::bind(&RadarNode::read_tick, this));

    RCLCPP_INFO(this->get_logger(),
                "driver_radar started (skeleton): port=%s baud=%d frame=%s",
                this->get_parameter("serial_port").as_string().c_str(),
                this->get_parameter("baud_rate").as_int(),
                radar_frame_id_.c_str());
  }

 private:
  // ---- 真实串口读取占位（骨架返回空字节流）----
  std::vector<uint8_t> read_stream() {
    // TODO(hal): 从 /dev/cart_485_port11 读字节，按 radar_core::find_frame_len 切帧
    return {};  // 骨架：无数据
  }

  void read_tick() {
    auto bytes = read_stream();
    if (bytes.empty()) return;

    // 按完整帧切分（骨架阶段无真实字节，这里只演示解析调用链）
    size_t i = 0;
    while (i + 14 <= bytes.size()) {
      const uint8_t* f = bytes.data() + i;
      size_t flen = core::find_frame_len(f, bytes.size() - i);
      if (flen == 0) { ++i; continue; }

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
        // 收齐一帧目标则发布
        if (targets_.size() >= pending_count_ && pending_count_ > 0) {
          publish_frame();
          pending_count_ = 0;
        }
      }
      i += flen;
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
  uint8_t pending_count_{0};
  uint16_t meas_count_{0};
  std::vector<RadarTarget> targets_;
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
