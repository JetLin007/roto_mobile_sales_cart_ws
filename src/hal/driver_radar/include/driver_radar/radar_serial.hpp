// =============================================================================
// radar_serial.hpp — SR71/AFM711 毫米波雷达的串口封装（COM 主动推送模式）
// -----------------------------------------------------------------------------
// 与 GPS/Modbus 的"问答"不同：雷达是雷达主动周期推送字节流，本类只负责：
//   - 打开 /dev/cart_485_radar，配置 115200 8N1 原始模式
//   - 持续 read() 字节流（非阻塞 poll）
//   - 不做任何 write（雷达无需指令）
//
// 分层接口裁决 D6：串口收发属于 node 壳职责，解析逻辑仍在 radar_core.hpp。
// =============================================================================
#ifndef DRIVER_RADAR_RADAR_SERIAL_HPP_
#define DRIVER_RADAR_RADAR_SERIAL_HPP_

#include <cerrno>
#include <cstdint>
#include <cstring>
#include <fcntl.h>
#include <poll.h>
#include <string>
#include <sys/ioctl.h>
#include <termios.h>
#include <unistd.h>
#include <vector>

namespace driver_radar {
namespace core {

// 配置
struct RadarSerialConfig {
  std::string port{"/dev/cart_485_radar"};
  uint32_t baudrate{115200};
  int poll_timeout_ms{50};  // 每次 read 循环 poll 超时
};

class RadarSerial {
 public:
  explicit RadarSerial(RadarSerialConfig cfg) : cfg_(cfg) {}
  ~RadarSerial() { close(); }

  bool open(std::string* err) {
    close();
    const speed_t speed = baud_to_speed(cfg_.baudrate);
    if (speed == B0) {
      if (err) *err = "unsupported baudrate: " + std::to_string(cfg_.baudrate);
      return false;
    }
    const int fd = ::open(cfg_.port.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    if (fd < 0) {
      if (err) *err = "open " + cfg_.port + " failed: " + std::string(std::strerror(errno));
      return false;
    }

    struct termios tio {};
    if (tcgetattr(fd, &tio) != 0) {
      if (err) *err = "tcgetattr failed: " + std::string(std::strerror(errno));
      ::close(fd);
      return false;
    }
    cfsetispeed(&tio, speed);
    cfsetospeed(&tio, speed);

    // 8N1、无流控、原始模式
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

    if (tcsetattr(fd, TCSANOW, &tio) != 0) {
      if (err) *err = "tcsetattr failed: " + std::string(std::strerror(errno));
      ::close(fd);
      return false;
    }
    tcflush(fd, TCIOFLUSH);

    // RS485 方向控制：CH9344/CH340 的 DE/RE 脚接在 DTR 上
    // 雷达是被动推送（只收不发），保持 DTR 高 = 接收方向
    set_dtr(fd, true);

    fd_ = fd;
    return true;
  }

  void close() {
    if (fd_ >= 0) {
      ::close(fd_);
      fd_ = -1;
    }
  }

  bool is_open() const { return fd_ >= 0; }

  // 非阻塞读取：poll + read，返回读到的字节（可能为空）
  bool read_some(std::vector<uint8_t>& out, std::string* err) {
    if (fd_ < 0) {
      if (err) *err = "serial port not open";
      return false;
    }
    struct pollfd pfd {};
    pfd.fd = fd_;
    pfd.events = POLLIN;
    const int pr = ::poll(&pfd, 1, cfg_.poll_timeout_ms);
    if (pr > 0) {
      if ((pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) != 0) {
        if (err) *err = "serial poll error";
        return false;
      }
      uint8_t tmp[512];
      const ssize_t n = ::read(fd_, tmp, sizeof(tmp));
      if (n > 0) {
        out.insert(out.end(), tmp, tmp + n);
      }
    } else if (pr < 0 && errno != EINTR) {
      if (err) *err = "poll failed: " + std::string(std::strerror(errno));
      return false;
    }
    return true;  // poll 超时（pr==0）也算正常，返回空 out
  }

 private:
  // DTR 方向控制（TIOCMBIS/TIOCMBIC/TIOCM_DTR 已由 <sys/ioctl.h> 定义为宏）
  static void set_dtr(int fd, bool high) {
    unsigned long req = TIOCM_DTR;
    if (high) ioctl(fd, TIOCMBIS, &req);
    else ioctl(fd, TIOCMBIC, &req);
  }

  static speed_t baud_to_speed(uint32_t baud) {
    switch (baud) {
      case 2400: return B2400;
      case 4800: return B4800;
      case 9600: return B9600;
      case 19200: return B19200;
      case 38400: return B38400;
      case 57600: return B57600;
      case 115200: return B115200;
#ifdef B230400
      case 230400: return B230400;
#endif
      default: return B0;
    }
  }

  RadarSerialConfig cfg_;
  int fd_{-1};
};

}  // namespace core
}  // namespace driver_radar

#endif  // DRIVER_RADAR_RADAR_SERIAL_HPP_
