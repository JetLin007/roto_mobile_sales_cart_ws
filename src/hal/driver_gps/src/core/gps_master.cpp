#include "driver_gps/core/gps_master.hpp"

#include <cerrno>
#include <chrono>
#include <cstring>
#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>

#include "driver_gps/core/gps_registers.hpp"
#include "driver_gps/core/modbus_rtu.hpp"

namespace driver_gps {
namespace core {

namespace {

int64_t now_ms() {
  return std::chrono::duration_cast<std::chrono::milliseconds>(
             std::chrono::steady_clock::now().time_since_epoch())
      .count();
}

speed_t baud_to_speed(uint32_t baud) {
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
#ifdef B460800
    case 460800: return B460800;
#endif
    default: return B0;
  }
}

}  // namespace

GpsMaster::GpsMaster(GpsMasterConfig config) : cfg_(std::move(config)) {}

GpsMaster::~GpsMaster() { close(); }

bool GpsMaster::open(std::string * err) {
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

  // 8N1、无流控、原始模式（与 Python ModbusRtuClient 默认参数一致）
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

  // 非阻塞 + poll 超时
  tio.c_cc[VMIN] = 0;
  tio.c_cc[VTIME] = 0;

  if (tcsetattr(fd, TCSANOW, &tio) != 0) {
    if (err) *err = "tcsetattr failed: " + std::string(std::strerror(errno));
    ::close(fd);
    return false;
  }
  tcflush(fd, TCIOFLUSH);

  fd_ = fd;
  return true;
}

void GpsMaster::close() {
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
}

bool GpsMaster::write_all(const std::vector<uint8_t> & frame, std::string & err) {
  std::size_t sent = 0;
  const int64_t deadline = now_ms() + cfg_.timeout_ms;
  while (sent < frame.size()) {
    const ssize_t n = ::write(fd_, frame.data() + sent, frame.size() - sent);
    if (n > 0) {
      sent += static_cast<std::size_t>(n);
      continue;
    }
    if (n < 0 && errno == EINTR) continue;
    if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
      const int64_t remain = deadline - now_ms();
      if (remain <= 0) {
        err = "write timeout";
        return false;
      }
      struct pollfd pfd {};
      pfd.fd = fd_;
      pfd.events = POLLOUT;
      if (::poll(&pfd, 1, static_cast<int>(remain)) <= 0) {
        err = "write poll timeout/error";
        return false;
      }
      continue;
    }
    err = "write failed: " + std::string(std::strerror(errno));
    return false;
  }
  return true;
}

GpsMaster::ReadStatus GpsMaster::read_response(uint16_t expected_count,
                                               std::vector<uint16_t> & out,
                                               std::string & err) {
  const int64_t deadline = now_ms() + cfg_.timeout_ms;
  std::vector<uint8_t> buf;
  buf.reserve(128);

  while (now_ms() < deadline) {
    const int64_t remain64 = deadline - now_ms();
    if (remain64 <= 0) break;
    const int wait_ms = static_cast<int>(std::min<int64_t>(remain64, 50));

    struct pollfd pfd {};
    pfd.fd = fd_;
    pfd.events = POLLIN;
    const int pr = ::poll(&pfd, 1, wait_ms);
    if (pr > 0) {
      if ((pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) != 0) {
        err = "serial poll error";
        return ReadStatus::kProtocolError;
      }
      uint8_t tmp[256];
      const ssize_t n = ::read(fd_, tmp, sizeof(tmp));
      if (n > 0) {
        buf.insert(buf.end(), tmp, tmp + n);
      }
    } else if (pr < 0 && errno != EINTR) {
      err = "poll failed: " + std::string(std::strerror(errno));
      return ReadStatus::kProtocolError;
    }

    // 在接收缓冲中扫描候选帧（跳过前导噪声；按 CRC 确认）
    for (std::size_t i = 0; i + 2 < buf.size(); ++i) {
      if (buf[i] != cfg_.slave_id) continue;
      const uint8_t fc = buf[i + 1];
      if ((fc & 0x7F) != FC_READ_HOLDING) continue;

      if (fc & 0x80) {
        // 异常响应固定 5 字节
        if (buf.size() < i + 5) continue;
        const uint8_t * frame = buf.data() + i;
        std::vector<uint16_t> dummy;
        std::string perr;
        // 用解析器校验 CRC 与异常码；异常响应会返回 false 并填 err
        (void)parse_read_holding_response(frame, 5, cfg_.slave_id, expected_count,
                                          dummy, &perr);
        if (perr.find("CRC") == std::string::npos) {
          err = perr.empty() ? describe_exception(frame[2]) : perr;
          return ReadStatus::kProtocolError;
        }
        continue;  // CRC 不匹配，继续向后扫描
      }

      if (buf.size() < i + 3) continue;
      const uint8_t byte_count = buf[i + 2];
      if (byte_count != expected_count * 2) continue;
      const std::size_t total = 3 + static_cast<std::size_t>(byte_count) + 2;
      if (buf.size() < i + total) continue;  // 尚未收齐

      const uint8_t * frame = buf.data() + i;
      std::string perr;
      std::vector<uint16_t> regs;
      if (parse_read_holding_response(frame, total, cfg_.slave_id,
                                      expected_count, regs, &perr)) {
        out = std::move(regs);
        return ReadStatus::kOk;
      }
      if (perr.find("CRC") == std::string::npos) {
        err = perr;
        return ReadStatus::kProtocolError;
      }
      // CRC 不匹配：可能是噪声，继续扫描
    }
  }

  err = "timeout waiting response";
  return ReadStatus::kTimeout;
}

bool GpsMaster::read_holding_registers(uint16_t addr, uint16_t count,
                                       std::vector<uint16_t> & out,
                                       std::string & err) {
  if (fd_ < 0) {
    err = "serial port not open";
    return false;
  }
  if (count == 0 || count > 125) {
    err = "invalid register count: " + std::to_string(count);
    return false;
  }

  const std::vector<uint8_t> req =
      build_read_holding_request(cfg_.slave_id, addr, count);
  const int total_attempts = std::max(1, cfg_.retries + 1);
  std::string last_err;

  for (int attempt = 0; attempt < total_attempts; ++attempt) {
    tcflush(fd_, TCIOFLUSH);
    if (!write_all(req, last_err)) {
      err = last_err;
      return false;
    }
    tcdrain(fd_);

    std::string rerr;
    const ReadStatus st = read_response(count, out, rerr);
    if (st == ReadStatus::kOk) return true;
    if (st == ReadStatus::kProtocolError) {
      err = rerr;
      return false;  // 协议/异常错误不重试（与 Python 一致）
    }
    last_err = rerr;
    if (attempt + 1 < total_attempts && cfg_.retry_delay_ms > 0) {
      ::usleep(static_cast<useconds_t>(cfg_.retry_delay_ms) * 1000U);
    }
  }
  err = "no valid response after " + std::to_string(total_attempts) +
        " attempt(s): " + last_err;
  return false;
}

bool GpsMaster::read_all(GpsSample & out, std::string & err) {
  std::vector<uint16_t> block1, block2, heading, lat_double, lon_double;

  auto step = [&](const char * name, uint16_t addr, uint16_t count,
                  std::vector<uint16_t> & dst) -> bool {
    std::string e;
    if (!read_holding_registers(addr, count, dst, e)) {
      err = std::string(name) + " (reg " + std::to_string(addr) + "+" +
            std::to_string(count) + "): " + e;
      return false;
    }
    return true;
  };

  if (!step("block1", REG_LAT, kBlock1Count, block1)) return false;
  if (!step("block2", REG_UTC_TS, kBlock2Count, block2)) return false;
  if (!step("heading", REG_HEADING, kHeadingCount, heading)) return false;
  if (!step("lat_double", REG_LAT_D, kDoubleCount, lat_double)) return false;
  if (!step("lon_double", REG_LON_D, kDoubleCount, lon_double)) return false;

  if (!decode_sample(block1, block2, heading, lat_double, lon_double, out)) {
    err = "decode sample failed";
    return false;
  }
  return true;
}

}  // namespace core
}  // namespace driver_gps
