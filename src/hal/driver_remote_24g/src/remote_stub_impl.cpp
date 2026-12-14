// =============================================================================
// remote_stub_impl.cpp — 2.4G 遥控驱动无硬件桩实现
// -----------------------------------------------------------------------------
// 用途：CI / 无 RK3588 硬件时跑通 ROS 图，验证节点启动、参数、话题发布链路。
// 默认模拟遥控器"在线且静止"（comm_ok=true、所有键松开）→ 持续发布
// enable=true、速度为 0 的 /remote/cmd，证明链路通畅；可用 stub_comm_ok:=false
// 模拟信号丢失，验证安全停车发布。
// =============================================================================

#include "driver_remote_24g/remote_driver_base.hpp"

#include <cstdint>

#include "rclcpp/rclcpp.hpp"

#include "driver_remote_24g/core/remote_registers.hpp"

namespace driver_remote_24g {

class RemoteDriverStub : public RemoteDriverBase {
 public:
  RemoteDriverStub() : RemoteDriverBase("remote_driver_stub") {
    this->declare_parameter("stub_comm_ok", true);
    this->declare_parameter("stub_heartbeat", true);
    stub_comm_ok_ = this->get_parameter("stub_comm_ok").as_bool();
    stub_heartbeat_ = this->get_parameter("stub_heartbeat").as_bool();
    RCLCPP_INFO(this->get_logger(),
                "remote_driver_stub: comm_ok=%d heartbeat=%d "
                "(无硬件，模拟在线静止)",
                static_cast<int>(stub_comm_ok_), static_cast<int>(stub_heartbeat_));
  }

 protected:
  bool hw_open() override { return true; }
  void hw_close() override {}

  bool hw_read_remote(uint16_t words[4]) override {
    // W1：comm_ok 位 + 可选心跳（自增，模拟真实遥控器）
    uint16_t w1 = 0;
    if (stub_comm_ok_) w1 |= BIT_COMM_OK;
    if (stub_heartbeat_) {
      hb_counter_ = (hb_counter_ + 1) & MASK_HEARTBEAT;
      w1 |= hb_counter_;
    }
    words[0] = w1;   // 无按键
    words[1] = 0;    // 门全关
    words[2] = 0;    // START 松开
    words[3] = 0;
    return true;
  }

 private:
  bool stub_comm_ok_ = true;
  bool stub_heartbeat_ = true;
  uint8_t hb_counter_ = 0;
};

}  // namespace driver_remote_24g

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<driver_remote_24g::RemoteDriverStub>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
