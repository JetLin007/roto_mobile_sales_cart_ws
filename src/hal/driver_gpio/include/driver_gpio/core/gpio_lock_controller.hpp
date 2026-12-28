#ifndef DRIVER_GPIO_CORE_GPIO_LOCK_CONTROLLER_HPP_
#define DRIVER_GPIO_CORE_GPIO_LOCK_CONTROLLER_HPP_

#include <cstdint>
#include <string>
#include <vector>

namespace driver_gpio {
namespace core {

// ============================================================================
// 门锁控制器纯逻辑（D6 合规：不依赖 rclcpp / 串口，可独立单测）
//   - module_id → 通道映射（channel_modules 配置表）
//   - 软件脉冲：写 1 开锁，hold_ms 后写 0 上锁（8 路及以下模块不支持改工作模式，
//     点动由主控软件实现）
//   - 同通道重复开锁时续期，不提前关闭
// ============================================================================

struct GpioLockConfig {
  int channel_count = 8;                  // 模块可用输出通道数（1..16；本模块 8）
  int32_t pulse_ms = 1000;                // 默认开锁保持时长（ms）
  std::vector<std::string> channel_modules;  // 索引 0=通道1；空串=未映射
};

class GpioLockController {
 public:
  explicit GpioLockController(GpioLockConfig cfg);

  int channel_count() const { return cfg_.channel_count; }
  int32_t default_pulse_ms() const { return cfg_.pulse_ms; }
  const std::vector<std::string> & channel_modules() const { return cfg_.channel_modules; }

  // 解析目标通道（1-based）：
  //   module_id 非空 → 按 channel_modules 查表（忽略 channel）
  //   module_id 为空 → 直接使用 channel（必须 1..channel_count）
  bool resolve_channel(const std::string & module_id, uint8_t channel,
                       uint8_t & out_channel, std::string & error_code,
                       std::string & message) const;

  // 触发/续期通道脉冲；hold_ms<=0 使用默认 pulse_ms（夹到 [50, 600000]）
  void trigger(uint8_t channel, int64_t now_ms, int32_t hold_ms);

  // 收集已到期需要写 0 关闭的通道（1-based），并从 active 集合移除
  std::vector<uint8_t> collect_due_off(int64_t now_ms);

  uint16_t active_mask() const { return active_mask_; }
  bool is_active(uint8_t channel) const;

 private:
  struct Pending {
    uint8_t channel;
    int64_t off_at_ms;
  };

  GpioLockConfig cfg_;
  uint16_t active_mask_{0};
  std::vector<Pending> pending_;
};

}  // namespace core
}  // namespace driver_gpio

#endif  // DRIVER_GPIO_CORE_GPIO_LOCK_CONTROLLER_HPP_
