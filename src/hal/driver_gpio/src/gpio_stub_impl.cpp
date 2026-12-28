// ============================================================================
// gpio_stub_impl.cpp — 数字量 IO / 门锁模块无硬件桩实现
// ----------------------------------------------------------------------------
// 用途：CI / 仿真 launch（launch_board_sim）跑通 /gpio/lock 与 /gpio/status。
// 输出保存在内存位图；stub_input_mask 可模拟 DI 状态（默认 0=未触发）。
// ============================================================================

#include "gpio_driver_base.hpp"

#include <cstdint>
#include <string>

#include "rclcpp/rclcpp.hpp"

namespace driver_gpio {

class GpioStub : public GpioDriverBase {
 public:
  GpioStub() : GpioDriverBase("driver_gpio_stub") {
    this->declare_parameter("stub_input_mask", 0);
    stub_input_mask_ =
        static_cast<uint16_t>(this->get_parameter("stub_input_mask").as_int());
  }

 protected:
  bool hw_open(std::string &) override { return true; }
  void hw_close() override {}

  bool hw_write_channel(uint8_t channel, bool on, std::string & err) override {
    if (channel < 1 || channel > 16) {
      err = "invalid channel: " + std::to_string(channel);
      return false;
    }
    if (on) {
      out_mask_ = static_cast<uint16_t>(out_mask_ | (1u << (channel - 1)));
    } else {
      out_mask_ = static_cast<uint16_t>(out_mask_ & ~(1u << (channel - 1)));
    }
    return true;
  }

  bool hw_read_io(uint16_t & output_mask, uint16_t & input_mask,
                  std::string &) override {
    output_mask = out_mask_;
    input_mask = stub_input_mask_;
    return true;
  }

 private:
  uint16_t out_mask_{0};
  uint16_t stub_input_mask_{0};
};

}  // namespace driver_gpio

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<driver_gpio::GpioStub>());
  rclcpp::shutdown();
  return 0;
}
