#include "ultrasonic_driver_base.hpp"

#include <cmath>
#include <random>

namespace driver_ultrasonic {

// ============================================================================
// 超声波 stub 实现（模拟数据，用于无硬件开发/测试）
// 模拟 10 通道：前 4、后 4、左右各 1
// ============================================================================
class UltrasonicStub : public UltrasonicDriverBase {
 public:
  UltrasonicStub() : UltrasonicDriverBase("driver_ultrasonic_stub"), rng_(42) {
    // 构建通道配置（与 hw 同结构，数据为模拟值）
    std::vector<UsChannelConfig> configs;

    // 前组 A05：4 探头
    {
      UsChannelConfig cfg;
      cfg.name = "us_front";
      cfg.serial_port = "/dev/null";
      cfg.baudrate = 9600;
      cfg.slave_addr = 0x01;
      cfg.read_reg_start = 0x0106;
      cfg.read_count = 4;
      cfg.range_min_m = 0.25f;
      cfg.range_max_m = 4.5f;
      cfg.poll_period_ms = 500;
      cfg.probes = {
          {"ul_f_1", 0, "us_front_1",  45.0f},
          {"ul_f_2", 1, "us_front_2",  15.0f},
          {"ul_f_3", 2, "us_front_3", -15.0f},
          {"ul_f_4", 3, "us_front_4", -45.0f},
      };
      configs.push_back(cfg);
    }

    // 后组 A05：4 探头
    {
      UsChannelConfig cfg;
      cfg.name = "us_back";
      cfg.serial_port = "/dev/null";
      cfg.baudrate = 9600;
      cfg.slave_addr = 0x01;
      cfg.read_reg_start = 0x0106;
      cfg.read_count = 4;
      cfg.range_min_m = 0.25f;
      cfg.range_max_m = 4.5f;
      cfg.poll_period_ms = 500;
      cfg.probes = {
          {"ul_b_1", 0, "us_back_1", -135.0f},
          {"ul_b_2", 1, "us_back_2", -165.0f},
          {"ul_b_3", 2, "us_back_3",  165.0f},
          {"ul_b_4", 3, "us_back_4",  135.0f},
      };
      configs.push_back(cfg);
    }

    // 左右 E08：2 探头
    {
      UsChannelConfig cfg;
      cfg.name = "us_side";
      cfg.serial_port = "/dev/null";
      cfg.baudrate = 9600;
      cfg.slave_addr = 0x01;
      cfg.read_reg_start = 0x0106;
      cfg.read_count = 2;
      cfg.range_min_m = 0.20f;
      cfg.range_max_m = 2.0f;
      cfg.poll_period_ms = 250;
      cfg.probes = {
          {"ul_l", 0, "us_left",   90.0f},
          {"ul_r", 1, "us_right", -90.0f},
      };
      configs.push_back(cfg);
    }

    configure_channels(std::move(configs));
    start_scheduler(/*timer_ms=*/100);
  }

 protected:
  bool read_channel(const UsChannelConfig& cfg,
                    std::vector<uint16_t>& out_registers,
                    std::string& /*err*/) override {
    // 模拟返回 2000~4000mm 的随机距离
    std::uniform_int_distribution<> dist(2000, 4000);
    out_registers.clear();
    for (uint16_t i = 0; i < cfg.read_count; ++i) {
      out_registers.push_back(static_cast<uint16_t>(dist(rng_)));
    }
    return true;
  }

 private:
  std::mt19937 rng_;
};

}  // namespace driver_ultrasonic

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<driver_ultrasonic::UltrasonicStub>());
  rclcpp::shutdown();
  return 0;
}
