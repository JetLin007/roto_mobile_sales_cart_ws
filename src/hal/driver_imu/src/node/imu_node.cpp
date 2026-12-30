// =============================================================================
// imu_node.cpp — HWT901B-485 IMU 的 ROS 壳（L2-HAL）
// -----------------------------------------------------------------------------
// 分层接口裁决 D6：本文件只做 ROS 收发，寄存器→物理量换算全在 imu_core.hpp。
//
// 职责（骨架版）：
//   - 周期通过 Modbus RTU 读 /dev/cart_485_port12（9600bps，从站 0x50）
//     → 0x34~0x42（加速度/角速度/磁场/角度）
//   - 经 ImuCore 换算 → 发标准 sensor_msgs topic
//
// 输出 topic（算法/定位层直接用标准消息）：
//   /sensor/imu/data    (sensor_msgs/Imu)         加速度+角速度+姿态四元数
//   /sensor/imu/mag     (sensor_msgs/MagneticField) 磁场
//
// 串口接入位置（后续填）：
//   - read_registers() 里调 modbus_master 实现真实轮询；
//     当前骨架返回 stub 数据，先把 topic 契约与换算链跑通。
// =============================================================================
#include "rclcpp/rclcpp.hpp"
#include "driver_imu/imu_core.hpp"

#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/magnetic_field.hpp"

#include <memory>
#include <string>

using sensor_msgs::msg::Imu;
using sensor_msgs::msg::MagneticField;
namespace core = driver_imu::core;

class ImuNode : public rclcpp::Node {
 public:
  ImuNode() : Node("driver_imu") {
    this->declare_parameter("cart_id", "cart-0000001");
    this->declare_parameter("serial_port", "/dev/cart_485_port12");
    this->declare_parameter("baud_rate", 9600);
    this->declare_parameter("slave_addr", 0x50);
    this->declare_parameter("publish_hz", 10.0);
    this->declare_parameter("frame_id", "imu_link");

    cart_id_ = this->get_parameter("cart_id").as_string();
    frame_id_ = this->get_parameter("frame_id").as_string();

    // ---- 发布 ----
    pub_imu_ = this->create_publisher<Imu>("/sensor/imu/data", 10);
    pub_mag_ = this->create_publisher<MagneticField>("/sensor/imu/mag", 10);

    // ---- 周期轮询（默认 10Hz）----
    double hz = std::max(1.0, this->get_parameter("publish_hz").as_double());
    timer_ = this->create_wall_timer(
        std::chrono::milliseconds(static_cast<int>(1000.0 / hz)),
        std::bind(&ImuNode::poll_tick, this));

    RCLCPP_INFO(this->get_logger(),
                "driver_imu started (skeleton): port=%s baud=%d slave=0x%02X frame=%s",
                this->get_parameter("serial_port").as_string().c_str(),
                this->get_parameter("baud_rate").as_int(),
                this->get_parameter("slave_addr").as_int(),
                frame_id_.c_str());
  }

 private:
  // ---- 真实 Modbus 轮询占位（骨架返回 stub）----
  core::ImuRawFrame read_registers() {
    // TODO(hal): 接入 modbus_master，读 0x34~0x42（共 15 寄存器，角度占双字）
    //   build_read_holding(0x50, 0x34, 15) → parse_read_response → 填充 raw
    core::ImuRawFrame raw;
    return raw;  // 骨架：全 0
  }

  void poll_tick() {
    auto raw = read_registers();
    auto phys = logic_.convert(raw);

    // ---- 封 sensor_msgs/Imu ----
    Imu imu;
    imu.header.stamp = this->now();
    imu.header.frame_id = frame_id_;
    imu.linear_acceleration.x = phys.ax_mps2;
    imu.linear_acceleration.y = phys.ay_mps2;
    imu.linear_acceleration.z = phys.az_mps2;
    imu.angular_velocity.x = phys.gx_rad;
    imu.angular_velocity.y = phys.gy_rad;
    imu.angular_velocity.z = phys.gz_rad;
    // 姿态四元数：骨架暂置单位四元数（后续由角度或四元数寄存器填充）
    imu.orientation.w = 1.0;
    imu.orientation.x = 0.0;
    imu.orientation.y = 0.0;
    imu.orientation.z = 0.0;
    pub_imu_->publish(imu);

    // ---- 封 MagneticField ----
    MagneticField mag;
    mag.header.stamp = this->now();
    mag.header.frame_id = frame_id_;
    mag.magnetic_field.x = phys.hx;
    mag.magnetic_field.y = phys.hy;
    mag.magnetic_field.z = phys.hz;
    pub_mag_->publish(mag);
  }

  // ---- 状态 ----
  std::string cart_id_;
  std::string frame_id_;
  core::ImuCore logic_;

  // ---- ROS 句柄 ----
  rclcpp::Publisher<Imu>::SharedPtr pub_imu_;
  rclcpp::Publisher<MagneticField>::SharedPtr pub_mag_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ImuNode>());
  rclcpp::shutdown();
  return 0;
}
