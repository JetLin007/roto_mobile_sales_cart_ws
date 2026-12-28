// ============================================================================
// gps_hw_impl — ZL-GPS-012 GPS/北斗定位模块真实硬件实现（RS485 Modbus-RTU）
// ----------------------------------------------------------------------------
// 协议/解析/串口全部在 core/（可脱离 ROS 单测），本节点只做参数、线程编排与
// ROS 消息映射：
//   - 独立 worker 线程按 poll_hz 周期做 5 块 Modbus 事务（150..181）
//   - 基类 10Hz timer 从最新快照发布 /gps/fix（GeoLocation）
//   - 串口打不开/连续事务失败：标记 valid=false（云端 location=null），退避重连
//
// 真机（2026-12-28）：GPS 模块接在 /dev/cart_485_port6，9600 8N1 从站 1。
// ============================================================================

#include "gps_driver_base.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include "rclcpp/rclcpp.hpp"

#include "driver_gps/core/gps_codec.hpp"
#include "driver_gps/core/gps_master.hpp"

namespace driver_gps {

namespace {

int64_t steady_now_ms() {
  return std::chrono::duration_cast<std::chrono::milliseconds>(
             std::chrono::steady_clock::now().time_since_epoch())
      .count();
}

robot_msgs::msg::GeoLocation to_geo_msg(const core::GpsSample & s) {
  robot_msgs::msg::GeoLocation m;
  m.valid = s.valid;
  m.latitude = s.latitude;
  m.longitude = s.longitude;
  m.altitude_m = s.altitude_m;
  m.heading_deg = s.heading_deg;
  m.speed_mps = s.speed_mps;
  m.satellites = static_cast<uint8_t>(std::min<int>(255, s.visible_sats));
  m.hdop = 0.0f;  // ZL-GPS-012 无对应寄存器
  m.vdop = 0.0f;
  return m;
}

}  // namespace

class GpsHw : public GpsDriverBase {
 public:
  GpsHw() : GpsDriverBase("driver_gps_hw") {
    serial_port_ = this->declare_parameter<std::string>("serial_port", "/dev/cart_485_port6");
    baudrate_ = static_cast<uint32_t>(this->declare_parameter<int>("baudrate", 9600));
    slave_id_ = static_cast<uint8_t>(this->declare_parameter<int>("slave_id", 1));
    poll_hz_ = this->declare_parameter<double>("poll_hz", 1.0);
    timeout_ms_ = this->declare_parameter<int>("request_timeout_ms", 1000);
    retries_ = this->declare_parameter<int>("retries", 2);
    retry_delay_ms_ = this->declare_parameter<int>("retry_delay_ms", 200);
    reconnect_interval_ms_ = this->declare_parameter<int>("reconnect_interval_ms", 3000);
    max_link_failures_ = this->declare_parameter<int>("max_link_failures", 3);

    core::GpsMasterConfig cfg;
    cfg.port = serial_port_;
    cfg.baudrate = baudrate_;
    cfg.slave_id = slave_id_;
    cfg.timeout_ms = timeout_ms_;
    cfg.retries = retries_;
    cfg.retry_delay_ms = retry_delay_ms_;
    master_ = std::make_unique<core::GpsMaster>(cfg);

    worker_ = std::thread(&GpsHw::worker_loop, this);

    RCLCPP_INFO(this->get_logger(),
                "driver_gps_hw started: %s @ %u 8N1 slave=%u poll=%.1fHz timeout=%dms",
                serial_port_.c_str(), baudrate_, slave_id_, poll_hz_, timeout_ms_);
  }

  ~GpsHw() override {
    running_.store(false);
    if (worker_.joinable()) worker_.join();
    master_->close();
  }

 protected:
  // 基类 10Hz timer 调用：返回最近一次成功轮询的快照（无数据时为 valid=false）
  robot_msgs::msg::GeoLocation read_once() override {
    std::lock_guard<std::mutex> lk(data_mtx_);
    return latest_msg_;
  }

 private:
  void worker_loop() {
    int open_fail_count = 0;
    while (running_.load()) {
      if (!master_->is_open()) {
        std::string err;
        if (master_->open(&err)) {
          open_fail_count = 0;
          RCLCPP_INFO(this->get_logger(), "GPS serial opened: %s @ %u 8N1 slave=%u",
                      serial_port_.c_str(), baudrate_, slave_id_);
        } else {
          ++open_fail_count;
          RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                               "GPS open failed (%d): %s", open_fail_count, err.c_str());
          mark_invalid();
          sleep_interruptible(reconnect_interval_ms_);
          continue;
        }
      }

      core::GpsSample sample;
      std::string err;
      if (master_->read_all(sample, err)) {
        consecutive_failures_ = 0;
        {
          std::lock_guard<std::mutex> lk(data_mtx_);
          latest_msg_ = to_geo_msg(sample);
        }
        const int64_t now = steady_now_ms();
        if (!had_success_ || sample.valid != last_valid_ ||
            (now - last_log_ms_) >= 10000) {
          had_success_ = true;
          last_valid_ = sample.valid;
          last_log_ms_ = now;
          RCLCPP_INFO(this->get_logger(),
                      "GPS %s: lat=%.7f lon=%.7f alt=%.1fm speed=%.2fm/s "
                      "sats=%u/%u heading=%.1f fix=%u mode=%u",
                      sample.valid ? "FIX" : "NO-FIX",
                      sample.latitude, sample.longitude, sample.altitude_m,
                      sample.speed_mps, sample.visible_sats, sample.used_sats,
                      sample.heading_deg, sample.fix, sample.position_mode);
        }
      } else {
        ++consecutive_failures_;
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                             "GPS transaction failed (%d/%d): %s",
                             consecutive_failures_, max_link_failures_, err.c_str());
        if (consecutive_failures_ >= max_link_failures_) {
          mark_invalid();
          master_->close();  // 下一轮重新 open，清理可能的脏 fd 状态
          consecutive_failures_ = 0;
        }
      }

      const double hz = std::max(0.1, poll_hz_);
      sleep_interruptible(static_cast<int>(1000.0 / hz));
    }
  }

  void mark_invalid() {
    std::lock_guard<std::mutex> lk(data_mtx_);
    latest_msg_ = robot_msgs::msg::GeoLocation{};
    latest_msg_.valid = false;
  }

  void sleep_interruptible(int total_ms) {
    constexpr int kStepMs = 50;
    int waited = 0;
    while (running_.load() && waited < total_ms) {
      std::this_thread::sleep_for(std::chrono::milliseconds(kStepMs));
      waited += kStepMs;
    }
  }

  // ---- 参数 ----
  std::string serial_port_;
  uint32_t baudrate_{9600};
  uint8_t slave_id_{1};
  double poll_hz_{1.0};
  int timeout_ms_{1000};
  int retries_{2};
  int retry_delay_ms_{200};
  int reconnect_interval_ms_{3000};
  int max_link_failures_{3};

  // ---- 协议/线程 ----
  std::unique_ptr<core::GpsMaster> master_;
  std::thread worker_;
  std::atomic<bool> running_{true};

  std::mutex data_mtx_;
  robot_msgs::msg::GeoLocation latest_msg_;

  // 仅 worker 线程访问
  int consecutive_failures_{0};
  bool had_success_{false};
  bool last_valid_{false};
  int64_t last_log_ms_{0};
};

}  // namespace driver_gps

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<driver_gps::GpsHw>());
  rclcpp::shutdown();
  return 0;
}
