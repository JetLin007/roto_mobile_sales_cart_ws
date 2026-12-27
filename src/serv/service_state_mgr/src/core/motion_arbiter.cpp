#include "service_state_mgr/core/motion_arbiter.hpp"

#include <cmath>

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

bool MotionArbiter::is_rc_command_active(const Frame& f) {
  if (!f.enable) {
    return f.note == "estop_pressed";
  }
  return std::fabs(f.linear_x) > 1e-4f || std::fabs(f.angular_z) > 1e-4f;
}

bool MotionArbiter::select(int64_t now_ms, Frame& out) const {
  std::lock_guard<std::mutex> lk(mtx_);
  // 第一轮：从最高优先级(SRC_ALARM=4)往下找“主动指令”帧。
  //   - ALARM 始终最高（含 enable=false 急停/限速）；
  //   - RC 仅真正操作（非零速度/急停键）时压过云端，空闲/失联帧不压云端；
  //   - CLOUD/LOCAL 有效即生效（云端 enable=false 即停车指令）。
  for (uint8_t s = SRC_ALARM; s > SRC_NONE; --s) {
    const Frame& f = latest_[s];
    if (f.source != s || !is_still_valid(f, now_ms)) continue;
    if (s == SRC_RC && !is_rc_command_active(f)) continue;
    out = f;
    return true;
  }
  // 第二轮：没有主动指令时，按优先级回退到任意有效帧（通常是 RC 停车/失联帧），
  // 保持安全停车语义；全部过期则返回 false。
  for (uint8_t s = SRC_ALARM; s > SRC_NONE; --s) {
    const Frame& f = latest_[s];
    if (f.source == s && is_still_valid(f, now_ms)) {
      out = f;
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
