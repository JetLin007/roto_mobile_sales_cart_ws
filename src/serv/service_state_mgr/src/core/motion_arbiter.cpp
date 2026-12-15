#include "service_state_mgr/core/motion_arbiter.hpp"

namespace service_state_mgr {
namespace core {

MotionArbiter::MotionArbiter() {
  for (auto& f : latest_) f = Frame{};
}

void MotionArbiter::feed(const Frame& f) {
  if (f.source > SRC_ALARM) return;  // 非法来源忽略
  std::lock_guard<std::mutex> lk(mtx_);
  latest_[f.source] = f;
}

void MotionArbiter::clear_source(uint8_t source) {
  if (source > SRC_ALARM) return;
  std::lock_guard<std::mutex> lk(mtx_);
  latest_[source] = Frame{};
}

void MotionArbiter::clear_all() {
  std::lock_guard<std::mutex> lk(mtx_);
  for (auto& f : latest_) f = Frame{};
}

bool MotionArbiter::select(int64_t now_ms, Frame& out) const {
  std::lock_guard<std::mutex> lk(mtx_);
  // 从最高优先级(SRC_ALARM=4)往下找第一个未过期的帧
  for (uint8_t s = SRC_ALARM; s > SRC_NONE; --s) {
    if (latest_[s].source == s && is_still_valid(latest_[s], now_ms)) {
      out = latest_[s];
      return true;
    }
  }
  return false;
}

uint8_t MotionArbiter::active_source(int64_t now_ms) const {
  Frame f;
  if (select(now_ms, f)) return f.source;
  return SRC_NONE;
}

}  // namespace core
}  // namespace service_state_mgr
