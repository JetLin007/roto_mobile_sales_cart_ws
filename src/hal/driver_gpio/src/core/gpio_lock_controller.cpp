#include "driver_gpio/core/gpio_lock_controller.hpp"

#include <algorithm>
#include <utility>

namespace driver_gpio {
namespace core {

GpioLockController::GpioLockController(GpioLockConfig cfg) : cfg_(std::move(cfg)) {
  if (cfg_.channel_count < 1) cfg_.channel_count = 1;
  if (cfg_.channel_count > 16) cfg_.channel_count = 16;
  if (cfg_.pulse_ms < 50) cfg_.pulse_ms = 50;
  if (static_cast<int>(cfg_.channel_modules.size()) < cfg_.channel_count) {
    cfg_.channel_modules.resize(static_cast<std::size_t>(cfg_.channel_count));
  }
}

bool GpioLockController::resolve_channel(const std::string & module_id, uint8_t channel,
                                         uint8_t & out_channel, std::string & error_code,
                                         std::string & message) const {
  if (!module_id.empty()) {
    for (std::size_t i = 0; i < cfg_.channel_modules.size() &&
                            static_cast<int>(i) < cfg_.channel_count; ++i) {
      if (cfg_.channel_modules[i] == module_id) {
        out_channel = static_cast<uint8_t>(i + 1);
        return true;
      }
    }
    error_code = "E_MAP";
    message = "module_id not mapped to any channel: " + module_id;
    return false;
  }
  if (channel < 1 || channel > cfg_.channel_count) {
    error_code = "E_ARGS";
    message = "invalid channel: " + std::to_string(channel) +
              " (valid 1.." + std::to_string(cfg_.channel_count) + ")";
    return false;
  }
  out_channel = channel;
  return true;
}

void GpioLockController::trigger(uint8_t channel, int64_t now_ms, int32_t hold_ms) {
  if (channel < 1 || channel > cfg_.channel_count || channel > 16) return;
  int32_t hold = hold_ms > 0 ? hold_ms : cfg_.pulse_ms;
  if (hold < 50) hold = 50;
  if (hold > 600000) hold = 600000;
  const int64_t off_at = now_ms + hold;
  active_mask_ = static_cast<uint16_t>(active_mask_ | (1u << (channel - 1)));
  for (auto & p : pending_) {
    if (p.channel == channel) {
      if (off_at > p.off_at_ms) p.off_at_ms = off_at;
      return;
    }
  }
  pending_.push_back(Pending{channel, off_at});
}

std::vector<uint8_t> GpioLockController::collect_due_off(int64_t now_ms) {
  std::vector<uint8_t> due;
  for (auto it = pending_.begin(); it != pending_.end();) {
    if (it->off_at_ms <= now_ms) {
      due.push_back(it->channel);
      active_mask_ = static_cast<uint16_t>(active_mask_ & ~(1u << (it->channel - 1)));
      it = pending_.erase(it);
    } else {
      ++it;
    }
  }
  return due;
}

bool GpioLockController::is_active(uint8_t channel) const {
  if (channel < 1 || channel > 16) return false;
  return (active_mask_ & (1u << (channel - 1))) != 0;
}

}  // namespace core
}  // namespace driver_gpio
