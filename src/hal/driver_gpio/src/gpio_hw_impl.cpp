// ============================================================================
// gpio_hw_impl.cpp — 数字量 IO / 门锁模块真实硬件实现（RS485 Modbus RTU）
// ----------------------------------------------------------------------------
// 设备：汇控电子 HK-8DO-8DI（RS485 版）
//   - 输出：保持寄存器 0x0000 + (ch-1)，写 1 吸合 / 0 释放（FC06）
//   - 状态：保持寄存器 0x0000 起 N 个（FC03 回读）
//   - DI  ：输入寄存器 0x0032..0x0034 位图（FC04，bit0=通道1）
// 真机（2026-12-28）：/dev/cart_485_port7，38400 8N1，从站 1。
// ============================================================================

#include "gpio_driver_base.hpp"

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"

#include "driver_gpio/core/gpio_registers.hpp"
#include "driver_gpio/core/modbus_master.hpp"

namespace driver_gpio {

class GpioHw : public GpioDriverBase {
 public:
  GpioHw() : GpioDriverBase("driver_gpio_hw") {
    this->declare_parameter("request_timeout_ms", 300);
    this->declare_parameter("retries", 1);
    this->declare_parameter("retry_delay_ms", 60);
    core::ModbusMasterConfig cfg;
    cfg.port = serial_port_;
    cfg.baudrate = static_cast<uint32_t>(baudrate_);
    cfg.slave_id = static_cast<uint8_t>(slave_id_);
    cfg.timeout_ms = static_cast<int>(this->get_parameter("request_timeout_ms").as_int());
    cfg.retries = static_cast<int>(this->get_parameter("retries").as_int());
    cfg.retry_delay_ms = static_cast<int>(this->get_parameter("retry_delay_ms").as_int());
    cfg.frame_interval_ms = 20;
    master_ = std::make_unique<core::ModbusMaster>(cfg);
  }

  ~GpioHw() override { master_->close(); }

 protected:
  bool hw_open(std::string & err) override { return master_->open(&err); }
  void hw_close() override { master_->close(); }

  bool hw_write_channel(uint8_t channel, bool on, std::string & err) override {
    if (channel < 1 || channel > 16) {
      err = "invalid channel: " + std::to_string(channel);
      return false;
    }
    const uint16_t addr = static_cast<uint16_t>(reg::CHANNEL_CTRL_BASE + (channel - 1));
    return master_->write_single(addr, on ? 1 : 0, err);
  }

  bool hw_read_io(uint16_t & output_mask, uint16_t & input_mask,
                  std::string & err) override {
    std::vector<uint16_t> outs;
    if (!master_->read_holding(reg::CHANNEL_CTRL_BASE,
                               static_cast<uint16_t>(channel_count_), outs, err)) {
      return false;
    }
    uint16_t om = 0;
    for (int i = 0; i < channel_count_ && i < static_cast<int>(outs.size()); ++i) {
      if (outs[static_cast<std::size_t>(i)] != 0) {
        om = static_cast<uint16_t>(om | (1u << i));
      }
    }

    std::vector<uint16_t> ins;
    if (!master_->read_input(reg::INPUT_BITMASK_BASE, 3, ins, err)) {
      return false;
    }
    uint16_t im = 0;
    if (!ins.empty()) im = ins[0];  // 通道 1~16 位图

    output_mask = om;
    input_mask = im;
    return true;
  }

 private:
  std::unique_ptr<core::ModbusMaster> master_;
};

}  // namespace driver_gpio

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<driver_gpio::GpioHw>());
  rclcpp::shutdown();
  return 0;
}
