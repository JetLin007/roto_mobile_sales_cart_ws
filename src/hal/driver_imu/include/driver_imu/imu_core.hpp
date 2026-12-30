#ifndef DRIVER_IMU_IMU_CORE_HPP_
#define DRIVER_IMU_IMU_CORE_HPP_

#include <array>
#include <cmath>
#include <cstdint>

// =============================================================================
// ImuCore：HWT901B-485（维特智能）的纯逻辑换算核心（D6 合规：不 include rclcpp）
// -----------------------------------------------------------------------------
// 职责：把 Modbus 读到的原始寄存器值换算成物理量（可 gtest 直测）。
//   - 加速度 raw/32768 * 16g   (量程默认 16g)
//   - 角速度 raw/32768 * 2000°/s (转 rad/s)
//   - 角度 (HRoll<<16|LRoll)/32768 ° (Roll/Pitch/Yaw)
//   - 四元数 q/32768
//
// 明确不做：串口收发、Modbus 帧编解码（复用 driver_gpio 的 modbus_rtu）、ROS 发布。
// =============================================================================
namespace driver_imu {
namespace core {

// 一次读取到的全部原始寄存器值（从 0x34 连续读到 0x42，角度占双字）
struct ImuRawFrame {
  int16_t ax{0}, ay{0}, az{0};        // 0x34~0x36 加速度
  int16_t gx{0}, gy{0}, gz{0};        // 0x37~0x39 角速度
  int16_t hx{0}, hy{0}, hz{0};         // 0x3A~0x3C 磁场
  int32_t roll{0}, pitch{0}, yaw{0};  // 0x3D~0x42 角度（双字拼接）
};

// 换算后的物理量
struct ImuPhysical {
  // 加速度 m/s²
  float ax_mps2{0.0f}, ay_mps2{0.0f}, az_mps2{0.0f};
  // 角速度 rad/s
  float gx_rad{0.0f}, gy_rad{0.0f}, gz_rad{0.0f};
  // 磁场 µT（LSB，算法侧自行标定转换）
  float hx{0.0f}, hy{0.0f}, hz{0.0f};
  // 角度 rad
  float roll_rad{0.0f}, pitch_rad{0.0f}, yaw_rad{0.0f};
};

class ImuCore {
 public:
  // 量程可配置（默认值来自协议）
  struct Config {
    float accel_range_g{16.0f};     // 加速度量程 g
    float gyro_range_dps{2000.0f};  // 角速度量程 °/s
  };

  void set_config(const Config& cfg) { cfg_ = cfg; }
  const Config& config() const { return cfg_; }

  ImuPhysical convert(const ImuRawFrame& r) const {
    ImuPhysical p;
    const float g = 9.80665f;
    // 加速度
    p.ax_mps2 = (r.ax / 32768.0f) * cfg_.accel_range_g * g;
    p.ay_mps2 = (r.ay / 32768.0f) * cfg_.accel_range_g * g;
    p.az_mps2 = (r.az / 32768.0f) * cfg_.accel_range_g * g;
    // 角速度：°/s → rad/s
    const float deg2rad = 0.01745329252f;
    p.gx_rad = (r.gx / 32768.0f) * cfg_.gyro_range_dps * deg2rad;
    p.gy_rad = (r.gy / 32768.0f) * cfg_.gyro_range_dps * deg2rad;
    p.gz_rad = (r.gz / 32768.0f) * cfg_.gyro_range_dps * deg2rad;
    // 磁场（LSB 原样透传）
    p.hx = static_cast<float>(r.hx);
    p.hy = static_cast<float>(r.hy);
    p.hz = static_cast<float>(r.hz);
    // 角度：双字 /32768 × 180° → rad（协议：角度=raw/32768*180）
    p.roll_rad = (r.roll / 32768.0f) * 180.0f * deg2rad;
    p.pitch_rad = (r.pitch / 32768.0f) * 180.0f * deg2rad;
    p.yaw_rad = (r.yaw / 32768.0f) * 180.0f * deg2rad;
    return p;
  }

 private:
  Config cfg_;
};

}  // namespace core
}  // namespace driver_imu

#endif  // DRIVER_IMU_IMU_CORE_HPP_
