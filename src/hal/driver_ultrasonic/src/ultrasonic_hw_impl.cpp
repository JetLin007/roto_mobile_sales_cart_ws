#include "ultrasonic_driver_base.hpp"

#include "driver_ultrasonic/ultrasonic_modbus.hpp"

#include <memory>
#include <string>
#include <vector>

namespace driver_ultrasonic {

// ============================================================================
// 超声波硬件实现（3 通道 Modbus-RTU）
// ----------------------------------------------------------------------------
// 拓扑（2026-12-30 确认）：
//   前组 A05（/dev/cart_485_us_front）：4 探头扇形朝前
//   后组 A05（/dev/cart_485_us_back） ：4 探头扇形朝后
//   左右 E08（/dev/cart_485_us_side） ：接口1=左，接口2=右
//
// 串口路径可由 launch 参数覆盖：
//   ~us_front_port / ~us_back_port / ~us_side_port
// ============================================================================
class UltrasonicHw : public UltrasonicDriverBase {
 public:
  UltrasonicHw() : UltrasonicDriverBase("driver_ultrasonic_hw") {
    // 声明串口路径参数（默认走 udev 稳定别名）
    this->declare_parameter("us_front_port", "/dev/cart_485_us_front");
    this->declare_parameter("us_back_port", "/dev/cart_485_us_back");
    this->declare_parameter("us_side_port", "/dev/cart_485_us_side");
    this->declare_parameter("modbus_timeout_ms", 800);   // E08 有回波响应 ~200ms；无回波时少等 700ms 提速
    this->declare_parameter("modbus_retries", 0);       // E08 应答稳定，不重试（重试拖慢帧率）

    const std::string front_port = this->get_parameter("us_front_port").as_string();
    const std::string back_port = this->get_parameter("us_back_port").as_string();
    const std::string side_port = this->get_parameter("us_side_port").as_string();
    const int modbus_timeout = this->get_parameter("modbus_timeout_ms").as_int();
    const int modbus_retries = this->get_parameter("modbus_retries").as_int();

    RCLCPP_INFO(this->get_logger(), "ultrasonic hw ports: front=%s back=%s side=%s",
                front_port.c_str(), back_port.c_str(), side_port.c_str());

    // ---- 构建通道配置（基于已确认的硬件拓扑）----
    std::vector<UsChannelConfig> configs;

    // 前组 A05：4 探头扇形朝前
    {
      UsChannelConfig cfg;
      cfg.name = "us_front";
      cfg.serial_port = front_port;
      cfg.baudrate = 9600;
      cfg.slave_addr = 0x01;
      cfg.read_reg_start = 0x0106;
      cfg.read_count = 4;
      cfg.range_min_m = 0.25f;
      cfg.range_max_m = 4.5f;
      cfg.poll_period_ms = 500;  // 2Hz
      cfg.probes = {
          {"ul_f_1", 0, "us_front_1",  45.0f},
          {"ul_f_2", 1, "us_front_2",  15.0f},
          {"ul_f_3", 2, "us_front_3", -15.0f},
          {"ul_f_4", 3, "us_front_4", -45.0f},
      };
      configs.push_back(cfg);
    }

    // 后组 A05：4 探头扇形朝后
    {
      UsChannelConfig cfg;
      cfg.name = "us_back";
      cfg.serial_port = back_port;
      cfg.baudrate = 9600;
      cfg.slave_addr = 0x01;
      cfg.read_reg_start = 0x0106;
      cfg.read_count = 4;
      cfg.range_min_m = 0.25f;
      cfg.range_max_m = 4.5f;
      cfg.poll_period_ms = 500;  // 2Hz
      cfg.probes = {
          {"ul_b_1", 0, "us_back_1", -135.0f},
          {"ul_b_2", 1, "us_back_2", -165.0f},
          {"ul_b_3", 2, "us_back_3",  165.0f},
          {"ul_b_4", 3, "us_back_4",  135.0f},
      };
      configs.push_back(cfg);
    }

    // 左右 E08：接口1=左，接口2=右
    {
      UsChannelConfig cfg;
      cfg.name = "us_side";
      cfg.serial_port = side_port;
      cfg.baudrate = 9600;
      cfg.slave_addr = 0x01;
      cfg.read_reg_start = 0x0106;
      cfg.read_count = 2;
      cfg.range_min_m = 0.20f;
      cfg.range_max_m = 2.0f;
      cfg.poll_period_ms = 250;  // 4Hz
      cfg.probes = {
          {"ul_l", 0, "us_left",   90.0f},
          {"ul_r", 1, "us_right", -90.0f},
      };
      configs.push_back(cfg);
    }

    // ---- 为每个通道创建 ModbusMaster ----
    for (const auto& cfg : configs) {
      ModbusMasterConfig mcfg;
      mcfg.port = cfg.serial_port;
      mcfg.baudrate = cfg.baudrate;
      mcfg.slave_id = cfg.slave_addr;
      mcfg.timeout_ms = modbus_timeout;
      mcfg.retries = modbus_retries;

      auto master = std::make_unique<ModbusMaster>(mcfg);
      std::string err;
      if (!master->open(&err)) {
        RCLCPP_ERROR(this->get_logger(), "channel %s open failed: %s (will retry in scheduler)",
                     cfg.name.c_str(), err.c_str());
      } else {
        RCLCPP_INFO(this->get_logger(), "channel %s opened on %s @ %d",
                    cfg.name.c_str(), cfg.serial_port.c_str(), cfg.baudrate);
      }
      modbus_masters_[cfg.name] = std::move(master);
    }

    // 注册通道并启动调度
    configure_channels(std::move(configs));
    start_scheduler(/*timer_ms=*/100);
  }

 protected:
  bool read_channel(const UsChannelConfig& cfg,
                    std::vector<uint16_t>& out_registers,
                    std::string& err) override {
    auto it = modbus_masters_.find(cfg.name);
    if (it == modbus_masters_.end()) {
      err = "no modbus master for channel " + cfg.name;
      return false;
    }
    auto& master = it->second;

    // 串口未打开时尝试重开
    if (!master->is_open()) {
      std::string open_err;
      if (!master->open(&open_err)) {
        err = "port not open: " + open_err;
        return false;
      }
      RCLCPP_INFO(this->get_logger(), "channel %s re-opened", cfg.name.c_str());
    }

    return master->read_holding(cfg.read_reg_start, cfg.read_count, out_registers, err);
  }

 private:
  std::map<std::string, std::unique_ptr<ModbusMaster>> modbus_masters_;
};

}  // namespace driver_ultrasonic

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<driver_ultrasonic::UltrasonicHw>());
  rclcpp::shutdown();
  return 0;
}
