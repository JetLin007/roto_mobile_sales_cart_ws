// =============================================================================
// remote_hw_impl.cpp — 2.4G 遥控驱动真实硬件实现（termios + Modbus RTU 主站）
// -----------------------------------------------------------------------------
// 对接 RK3588 上的 Q1200 无线接收器（经 STM32 透传 RS485，/dev/ttyCH9344USB5）。
// 寄存器映射见 core/remote_registers.hpp，已在 RK3588 用 Python 实测通过：
//   - FC03 读 0x0000 起 4 个寄存器：W1(按键/心跳/通讯) / W2(门) / W3(START) / 保留
//   - 从站 0x05，波特率 9600，8N1
//
// 串口配置照搬 chassis_hw_impl / scripts/modbus_scan.py 中已验证的 raw 8N1 方案。
// =============================================================================

#include "driver_remote_24g/remote_driver_base.hpp"

#include <cerrno>
#include <cstdint>
#include <cstring>
#include <fcntl.h>
#include <poll.h>
#include <string>
#include <termios.h>
#include <time.h>
#include <unistd.h>
#include <vector>

#include "rclcpp/rclcpp.hpp"

#include "driver_remote_24g/core/modbus_rtu.hpp"
#include "driver_remote_24g/core/remote_registers.hpp"

namespace driver_remote_24g {

namespace {

int64_t now_ms_mono() {
  struct timespec ts;
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return static_cast<int64_t>(ts.tv_sec) * 1000 + ts.tv_nsec / 1'000'000;
}

speed_t baud_to_speed(uint32_t baud) {
  switch (baud) {
    case 9600:   return B9600;
    case 19200:  return B19200;
    case 38400:  return B38400;
    case 57600:  return B57600;
    case 115200: return B115200;
    case 230400: return B230400;
#ifdef B460800
    case 460800: return B460800;
#endif
    default:     return B0;
  }
}

}  // namespace

class RemoteDriverHw : public RemoteDriverBase {
 public:
  RemoteDriverHw() : RemoteDriverBase("remote_driver_hw") {
    serial_port_ = this->get_parameter("serial_port").as_string();
    baudrate_ = static_cast<uint32_t>(this->get_parameter("baudrate").as_int());
    slave_ = static_cast<uint8_t>(this->get_parameter("slave_id").as_int());
    this->declare_parameter("response_timeout_ms", 1000);  // 对齐 Python 版 1.0s
    timeout_ms_ = this->get_parameter("response_timeout_ms").as_int();
    this->declare_parameter("frame_interval_ms", 100);      // 对齐 Python frame_interval=0.1s
    frame_interval_ms_ = this->get_parameter("frame_interval_ms").as_int();
    this->declare_parameter("retries", 2);                  // 对齐 Python retries=2
    retries_ = this->get_parameter("retries").as_int();
    RCLCPP_INFO(this->get_logger(),
                "remote_driver_hw: port=%s baud=%u slave=0x%02X timeout=%dms",
                serial_port_.c_str(), baudrate_, slave_, timeout_ms_);
  }

  ~RemoteDriverHw() override { close_serial(); }

 protected:
  bool hw_open() override {
    if (fd_ >= 0) return true;
    return open_serial();
  }

  void hw_close() override { close_serial(); }

  bool hw_read_remote(uint16_t words[4]) override {
    if (fd_ < 0) return false;
    // frame interval 节流（对齐 Python frame_interval=0.1s）
    const int64_t now = now_ms_mono();
    const int64_t since_last = now - last_tx_ms_;
    if (since_last < frame_interval_ms_) {
      usleep(static_cast<useconds_t>((frame_interval_ms_ - since_last) * 1000));
    }

    auto req = build_read_holding(slave_, reg::WORD1, READ_REG_COUNT);
    ModbusResponse resp;
    for (int attempt = 0; attempt <= retries_; ++attempt) {
      const int64_t tx_ts = now_ms_mono();
      if (transaction(req, FC_READ_HOLDING, resp) && resp.registers.size() >= 3) {
        last_tx_ms_ = tx_ts;
        words[0] = resp.registers[0];
        words[1] = resp.registers[1];
        words[2] = resp.registers[2];
        words[3] = (resp.registers.size() >= 4) ? resp.registers[3] : 0;
        return true;
      }
      if (attempt < retries_) usleep(200'000);  // Python retry_delay=0.2s
    }
    return false;
  }

 private:
  bool open_serial() {
    close_serial();
    const speed_t speed = baud_to_speed(baudrate_);
    if (speed == B0) {
      RCLCPP_ERROR(this->get_logger(), "unsupported baudrate: %u", baudrate_);
      return false;
    }
    fd_ = ::open(serial_port_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd_ < 0) {
      const int64_t now = now_ms_mono();
      if (now - last_err_log_ms_ >= 5000) {
        RCLCPP_ERROR(this->get_logger(),
                     "open %s failed: %s (repeated logs suppressed)",
                     serial_port_.c_str(), std::strerror(errno));
        last_err_log_ms_ = now;
      }
      return false;
    }
    struct termios tio;
    if (tcgetattr(fd_, &tio) != 0) {
      RCLCPP_ERROR(this->get_logger(), "tcgetattr failed: %s", std::strerror(errno));
      close_serial();
      return false;
    }
    tio.c_iflag = 0;
    tio.c_oflag = 0;
    tio.c_cflag = CLOCAL | CREAD | CS8;
    tio.c_lflag = 0;
    cfsetispeed(&tio, speed);
    cfsetospeed(&tio, speed);
    tio.c_cc[VMIN] = 0;
    tio.c_cc[VTIME] = 0;
    if (tcsetattr(fd_, TCSANOW, &tio) != 0) {
      RCLCPP_ERROR(this->get_logger(), "tcsetattr failed: %s", std::strerror(errno));
      close_serial();
      return false;
    }
    // 关闭 DTR/RTS（对齐 Python dtr=False, rts=False），避免 RS485 方向干扰
#ifdef TIOCMBIC
    int mask = TIOCM_DTR | TIOCM_RTS;
    ::ioctl(fd_, TIOCMBIC, &mask);
#endif
    tcflush(fd_, TCIOFLUSH);
    RCLCPP_INFO(this->get_logger(), "serial opened: %s @ %u",
                serial_port_.c_str(), baudrate_);
    return true;
  }

  void close_serial() {
    if (fd_ >= 0) {
      ::close(fd_);
      fd_ = -1;
    }
  }

  bool write_all(const std::vector<uint8_t> &data) {
    std::size_t off = 0;
    while (off < data.size()) {
      const ssize_t n = ::write(fd_, data.data() + off, data.size() - off);
      if (n > 0) {
        off += static_cast<std::size_t>(n);
      } else if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
        struct pollfd pfd{fd_, POLLOUT, 0};
        if (poll(&pfd, 1, 100) <= 0) return false;
      } else {
        return false;
      }
    }
    return true;
  }

  bool transaction(const std::vector<uint8_t> &req, uint8_t expected_fc,
                   ModbusResponse &resp) {
    tcflush(fd_, TCIOFLUSH);
    if (!write_all(req)) return false;
    tcdrain(fd_);

    std::vector<uint8_t> buf;
    buf.reserve(64);
    const int64_t deadline = now_ms_mono() + timeout_ms_;
    while (true) {
      const int64_t remain = deadline - now_ms_mono();
      if (remain <= 0) break;
      struct pollfd pfd{fd_, POLLIN, 0};
      if (poll(&pfd, 1, static_cast<int>(remain)) <= 0) break;
      uint8_t tmp[128];
      const ssize_t n = ::read(fd_, tmp, sizeof(tmp));
      if (n > 0) {
        buf.insert(buf.end(), tmp, tmp + n);
        if (buf.size() >= 5) {
          // 3.5 字符间隔分帧：再等 ~10ms 收完尾部（9600 波特下足够）
          struct pollfd pfd2{fd_, POLLIN, 0};
          if (poll(&pfd2, 1, 10) > 0) {
            const ssize_t n2 = ::read(fd_, tmp, sizeof(tmp));
            if (n2 > 0) buf.insert(buf.end(), tmp, tmp + n2);
          }
          break;
        }
      }
    }
    if (buf.size() < 5) return false;

    switch (expected_fc) {
      case FC_READ_HOLDING:
      case FC_READ_INPUT:
        resp = parse_read_response(buf.data(), buf.size(), slave_, expected_fc);
        break;
      case FC_WRITE_SINGLE:
        resp = parse_write_single_response(buf.data(), buf.size(), slave_);
        break;
      case FC_WRITE_MULTIPLE:
        resp = parse_write_multiple_response(buf.data(), buf.size(), slave_);
        break;
      default:
        return false;
    }
    if (resp.error != ModbusError::OK) {
      RCLCPP_WARN(this->get_logger(), "modbus fc=0x%02X fail: err=%d",
                  expected_fc, static_cast<int>(resp.error));
      return false;
    }
    return true;
  }

  uint32_t baudrate_ = DEFAULT_BAUDRATE;
  uint8_t slave_ = DEFAULT_SLAVE;
  int timeout_ms_ = 1000;
  int frame_interval_ms_ = 100;
  int retries_ = 2;
  int fd_ = -1;
  int64_t last_tx_ms_ = 0;
  int64_t last_err_log_ms_ = 0;
};

}  // namespace driver_remote_24g

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<driver_remote_24g::RemoteDriverHw>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
