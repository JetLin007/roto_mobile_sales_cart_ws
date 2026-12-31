// =============================================================================
// imu_node.cpp — HWT901B-485 IMU 的 ROS 壳（L2-HAL）
// -----------------------------------------------------------------------------
// 分层接口裁决 D6：本文件只做 ROS 收发，寄存器→物理量换算全在 imu_core.hpp。
//
// 职责：
//   - 周期通过 Modbus RTU 读 /dev/cart_485_imu（115200bps，从站 0x50）
//     → 0x34~0x42（加速度/角速度/磁场/角度，15 寄存器一次读完）
//   - 经 ImuCore 换算 → 发标准 sensor_msgs topic
//
// 波特率说明（方案 B）：
//   该模块固件仅支持 Modbus 问答模式（无主动推送 0x55 帧）。为满足算法团队
//   EKF 融合 100~200Hz 的输入要求，将串口从出厂 9600 提升到 115200，使单帧
//   问答延迟从 ~22ms 压到 ~2ms，理论频率上限 ~160Hz。
//   板卡侧需一次性发 `50 06 00 04 00 06 45 88`（寄存器 0x04 写 0x06=115200）
//   并保存掉电保留；驱动侧默认 baud_rate 已同步为 115200。
//
// RS485 方向控制（关键）：
//   CH9344/CH340 的 DE/RE 方向控制脚接在 DTR 上：
//     - DTR 低 = 发送方向（发请求帧前）
//     - DTR 高 = 接收方向（发完切回，读回包）
//   雷达能工作是因为只收不发（被动推送）；IMU 是问答模式，必须切换方向。
//
// 输出 topic：
//   /sensor/imu/data    (sensor_msgs/Imu)        100Hz（EKF 融合输入）
//   /sensor/imu/mag     (sensor_msgs/MagneticField)
// =============================================================================
#include "rclcpp/rclcpp.hpp"
#include "driver_imu/imu_core.hpp"

#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/magnetic_field.hpp"

#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <memory>
#include <poll.h>
#include <string>
#include <sys/ioctl.h>
#include <termios.h>
#include <unistd.h>

using sensor_msgs::msg::Imu;
using sensor_msgs::msg::MagneticField;
namespace core = driver_imu::core;

// ---- Modbus CRC16（多项式 0xA001，初始 0xFFFF）----
static uint16_t crc16_modbus(const uint8_t* data, size_t len) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < len; ++i) {
    crc ^= data[i];
    for (int j = 0; j < 8; ++j) {
      if (crc & 1) crc = (crc >> 1) ^ 0xA001;
      else crc >>= 1;
    }
  }
  return crc;
}

class ImuNode : public rclcpp::Node {
 public:
  ImuNode() : Node("driver_imu") {
    this->declare_parameter("cart_id", "cart-0000001");
    this->declare_parameter("serial_port", "/dev/cart_485_imu");
    this->declare_parameter("baud_rate", 115200);   // 方案B：9600→115200（板卡侧已配）
    this->declare_parameter("slave_addr", 0x50);
    this->declare_parameter("publish_hz", 100.0);   // 100Hz（EKF 融合输入）
    this->declare_parameter("frame_id", "imu_link");

    cart_id_ = this->get_parameter("cart_id").as_string();
    frame_id_ = this->get_parameter("frame_id").as_string();

    // ---- 发布 ----
    pub_imu_ = this->create_publisher<Imu>("/sensor/imu/data", 10);
    pub_mag_ = this->create_publisher<MagneticField>("/sensor/imu/mag", 10);

    // ---- 打开串口 ----
    std::string err;
    if (!open_serial(&err)) {
      RCLCPP_ERROR(this->get_logger(), "imu serial open FAILED: %s", err.c_str());
    } else {
      RCLCPP_INFO(this->get_logger(),
                  "driver_imu started: port=%s baud=%d slave=0x%02X frame=%s",
                  this->get_parameter("serial_port").as_string().c_str(),
                  this->get_parameter("baud_rate").as_int(),
                  this->get_parameter("slave_addr").as_int(),
                  frame_id_.c_str());
    }

    // ---- 周期轮询（默认 10Hz）----
    double hz = std::max(1.0, this->get_parameter("publish_hz").as_double());
    timer_ = this->create_wall_timer(
        std::chrono::milliseconds(static_cast<int>(1000.0 / hz)),
        std::bind(&ImuNode::poll_tick, this));
  }

  ~ImuNode() { close_serial(); }

 private:
  // ---- 打开串口（9600 8N1 原始模式）----
  bool open_serial(std::string* err) {
    const std::string port = this->get_parameter("serial_port").as_string();
    const int baud = this->get_parameter("baud_rate").as_int();

    const speed_t speed = baud_to_speed(baud);
    if (speed == B0) {
      if (err) *err = "unsupported baudrate: " + std::to_string(baud);
      return false;
    }

    fd_ = ::open(port.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    if (fd_ < 0) {
      if (err) *err = "open " + port + " failed: " + std::string(std::strerror(errno));
      return false;
    }

    struct termios tio {};
    tcgetattr(fd_, &tio);
    cfsetispeed(&tio, speed);
    cfsetospeed(&tio, speed);
    tio.c_cflag &= ~CSIZE;
    tio.c_cflag |= CS8;
    tio.c_cflag &= ~PARENB;
    tio.c_cflag &= ~CSTOPB;
    tio.c_cflag &= ~CRTSCTS;
    tio.c_cflag |= (CLOCAL | CREAD);
    tio.c_iflag &= ~(IXON | IXOFF | IXANY);
    tio.c_iflag &= ~(IGNBRK | BRKINT | PARMRK | ISTRIP | INLCR | IGNCR | ICRNL);
    tio.c_oflag &= ~OPOST;
    tio.c_lflag &= ~(ECHO | ECHONL | ICANON | ISIG | IEXTEN);
    tio.c_cc[VMIN] = 0;
    tio.c_cc[VTIME] = 0;
    tcsetattr(fd_, TCSANOW, &tio);
    tcflush(fd_, TCIOFLUSH);

    // 初始状态：DTR 高 = 接收方向（等待回包）
    set_dtr(true);
    return true;
  }

  void close_serial() {
    if (fd_ >= 0) {
      ::close(fd_);
      fd_ = -1;
    }
  }

  // ---- DTR 方向控制（TIOCMBIS/TIOCMBIC 已由 <sys/ioctl.h> 定义为宏）----
  void set_dtr(bool high) {
    if (fd_ < 0) return;
    unsigned long req = TIOCM_DTR;
    if (high) ioctl(fd_, TIOCMBIS, &req);
    else ioctl(fd_, TIOCMBIC, &req);
  }

  // ---- 真实 Modbus 轮询：读 0x34~0x42（15 寄存器）----
  core::ImuRawFrame read_registers() {
    core::ImuRawFrame raw;
    if (fd_ < 0) return raw;

    const uint8_t slave = static_cast<uint8_t>(this->get_parameter("slave_addr").as_int());

    // 构建读帧：slave 0x03 reg=0x0034 count=15
    uint8_t req[8];
    req[0] = slave;          // 从站地址
    req[1] = 0x03;           // 功能码：读保持寄存器
    req[2] = 0x00;           // 寄存器地址高字节
    req[3] = 0x34;           // 寄存器地址低字节（AX）
    req[4] = 0x00;           // 寄存器数量高字节
    req[5] = 0x0F;           // 寄存器数量低字节（15 个）
    uint16_t crc = crc16_modbus(req, 6);
    req[6] = crc & 0xFF;     // CRC 低字节（标准 Modbus 字节序）
    req[7] = (crc >> 8);    // CRC 高字节

    // 1. DTR 低 = 发送方向
    set_dtr(false);
    tcflush(fd_, TCIOFLUSH);

    // 2. 发送请求帧
    ssize_t nw = ::write(fd_, req, sizeof(req));
    if (nw != (ssize_t)sizeof(req)) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                           "imu write short: %zd/%zu", nw, sizeof(req));
    }

    // 3. 等帧发完（8N1 = 10bit/字节，按当前波特率算发送时间 + 余量）
    //    请求帧 8 字节：9600→8.3ms，115200→0.7ms
    const int baud = this->get_parameter("baud_rate").as_int();
    const double req_tx_ms = (8.0 * 10.0) / baud * 1000.0;
    ::usleep(static_cast<useconds_t>((req_tx_ms + 2.0) * 1000.0));

    // 4. DTR 高 = 接收方向
    set_dtr(true);

    // 5. poll 等待回包（回包 33 字节，按波特率算接收时间 × 5 倍余量）
    //    9600→34ms→170ms，115200→2.9ms→15ms
    const double rx_tx_ms = (33.0 * 10.0) / baud * 1000.0;
    const int rx_timeout_ms = static_cast<int>(rx_tx_ms * 5.0);
    struct pollfd pfd {};
    pfd.fd = fd_;
    pfd.events = POLLIN;
    const int pr = ::poll(&pfd, 1, rx_timeout_ms);
    if (pr <= 0) {
      // 超时或错误，无回包
      return raw;
    }

    // 6. 读回包（最多 40 字节）
    uint8_t buf[64];
    ssize_t nr = ::read(fd_, buf, sizeof(buf));
    if (nr < 11) {
      return raw;
    }

    // 7. 校验：slave + 0x03 + byte_count
    if (buf[0] != slave || buf[1] != 0x03) {
      return raw;
    }
    const uint8_t byte_count = buf[2];  // 应为 30（15 寄存器 × 2）
    if (byte_count != 30 || nr < 3 + 30 + 2) {
      return raw;
    }

    // 8. 校验 CRC（回包最后两字节）
    uint16_t rx_crc = crc16_modbus(buf, 3 + byte_count);
    if (buf[3 + byte_count] != (rx_crc & 0xFF) ||
        buf[3 + byte_count + 1] != (rx_crc >> 8)) {
      return raw;
    }

    // 9. 填充 raw 帧（寄存器从 buf[3] 开始）
    // 注意：Modbus 寄存器是大端字节序（高字节在前）
    const uint8_t* d = buf + 3;
    // 0x34: AX, 0x35: AY, 0x36: AZ（int16，大端）
    raw.ax = static_cast<int16_t>((d[0] << 8) | d[1]);
    raw.ay = static_cast<int16_t>((d[2] << 8) | d[3]);
    raw.az = static_cast<int16_t>((d[4] << 8) | d[5]);
    // 0x37: GX, 0x38: GY, 0x39: GZ
    raw.gx = static_cast<int16_t>((d[6] << 8) | d[7]);
    raw.gy = static_cast<int16_t>((d[8] << 8) | d[9]);
    raw.gz = static_cast<int16_t>((d[10] << 8) | d[11]);
    // 0x3A: HX, 0x3B: HY, 0x3C: HZ
    raw.hx = static_cast<int16_t>((d[12] << 8) | d[13]);
    raw.hy = static_cast<int16_t>((d[14] << 8) | d[15]);
    raw.hz = static_cast<int16_t>((d[16] << 8) | d[17]);
    // 0x3D~0x42: Roll/Pitch/Yaw（int32 双字拼接，大端）
    raw.roll  = static_cast<int32_t>((d[18] << 24) | (d[19] << 16) | (d[20] << 8) | d[21]);
    raw.pitch = static_cast<int32_t>((d[22] << 24) | (d[23] << 16) | (d[24] << 8) | d[25]);
    raw.yaw   = static_cast<int32_t>((d[26] << 24) | (d[27] << 16) | (d[28] << 8) | d[29]);

    return raw;
  }

  void poll_tick() {
    if (fd_ < 0) return;

    auto raw = read_registers();
    // 如果读到的全是 0（无回包），不发空数据
    if (raw.ax == 0 && raw.ay == 0 && raw.az == 0 &&
        raw.gx == 0 && raw.gy == 0 && raw.gz == 0) {
      return;
    }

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
    // 姿态四元数：由角度换算（骨架暂置单位四元数，后续用四元数寄存器）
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

  static speed_t baud_to_speed(int baud) {
    switch (baud) {
      case 9600: return B9600;
      case 19200: return B19200;
      case 38400: return B38400;
      case 57600: return B57600;
      case 115200: return B115200;
      default: return B0;
    }
  }

  // ---- 状态 ----
  std::string cart_id_;
  std::string frame_id_;
  core::ImuCore logic_;
  int fd_{-1};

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
