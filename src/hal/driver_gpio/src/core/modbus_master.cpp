// ============================================================================
// modbus_master.cpp — 数字量 IO 模块 Modbus-RTU 同步主站（8N1 raw，poll 超时）
// ============================================================================

#include "driver_gpio/core/modbus_master.hpp"

#include <cerrno>
#include <chrono>
#include <cstring>
#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>
#include <utility>

#include "driver_gpio/core/modbus_rtu.hpp"

namespace driver_gpio {
namespace core {

namespace {

int64_t mono_ms() {
  return std::chrono::duration_cast<std::chrono::milliseconds>(
             std::chrono::steady_clock::now().time_since_epoch())
      .count();
}

speed_t baud_to_speed(uint32_t baud) {
  switch (baud) {
    case 4800: return B4800;
    case 9600: return B9600;
#ifdef B14400
    case 14400: return B14400;
#endif
    case 19200: return B19200;
    case 38400: return B38400;
#ifdef B56000
    case 56000: return B56000;
#endif
    case 57600: return B57600;
    case 115200: return B115200;
    default: return B0;
  }
}

}  // namespace

ModbusMaster::ModbusMaster(ModbusMasterConfig config) : cfg_(std::move(config)) {}

ModbusMaster::~ModbusMaster() { close(); }

bool ModbusMaster::open(std::string * err) {
  close();
  const speed_t speed = baud_to_speed(cfg_.baudrate);
  if (speed == B0) {
    if (err) *err = "unsupported baudrate: " + std::to_string(cfg_.baudrate);
    return false;
  }
  const int fd = ::open(cfg_.port.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
  if (fd < 0) {
    if (err) *err = "open " + cfg_.port + " failed: " + std::strerror(errno);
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
  tio.c_iflag = 0;
  tio.c_oflag = 0;
  tio.c_lflag = 0;
  tio.c_cflag = CS8 | CREAD | CLOCAL;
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

void ModbusMaster::close() {
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
}

bool ModbusMaster::transaction(const std::vector<uint8_t> & req, uint8_t expected_fc,
                               uint8_t expected_read_count, uint16_t expected_addr,
                               uint16_t expected_value, std::vector<uint16_t> & out,
                               std::string & err) {
  if (fd_ < 0) {
    err = "serial port not open";
    return false;
  }
  const int attempts = (cfg_.retries < 0 ? 0 : cfg_.retries) + 1;
  std::string last_err;

  for (int attempt = 0; attempt < attempts; ++attempt) {
    const int64_t now = mono_ms();
    if (cfg_.frame_interval_ms > 0 && last_tx_ms_ > 0 &&
        (now - last_tx_ms_) < cfg_.frame_interval_ms) {
      ::usleep(static_cast<useconds_t>(cfg_.frame_interval_ms - (now - last_tx_ms_)) * 1000U);
    }

    tcflush(fd_, TCIOFLUSH);
    std::size_t sent = 0;
    bool write_ok = true;
    const int64_t wdeadline = mono_ms() + cfg_.timeout_ms;
    while (sent < req.size()) {
      const ssize_t n = ::write(fd_, req.data() + sent, req.size() - sent);
      if (n > 0) {
        sent += static_cast<std::size_t>(n);
        continue;
      }
      if (n < 0 && errno == EINTR) continue;
      if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
        const int64_t remain = wdeadline - mono_ms();
        if (remain <= 0) { write_ok = false; last_err = "write timeout"; break; }
        struct pollfd pfd {};
        pfd.fd = fd_;
        pfd.events = POLLOUT;
        if (::poll(&pfd, 1, static_cast<int>(remain)) <= 0) {
          write_ok = false; last_err = "write poll timeout";
          break;
        }
        continue;
      }
      write_ok = false;
      last_err = "write failed: " + std::string(std::strerror(errno));
      break;
    }
    if (!write_ok) {
      if (attempt + 1 < attempts && cfg_.retry_delay_ms > 0) {
        ::usleep(static_cast<useconds_t>(cfg_.retry_delay_ms) * 1000U);
      }
      continue;
    }
    tcdrain(fd_);
    last_tx_ms_ = mono_ms();

    std::vector<uint8_t> buf;
    buf.reserve(64);
    const int64_t deadline = mono_ms() + cfg_.timeout_ms;
    while (mono_ms() < deadline) {
      const int64_t remain = deadline - mono_ms();
      if (remain <= 0) break;
      struct pollfd pfd {};
      pfd.fd = fd_;
      pfd.events = POLLIN;
      const int pr = ::poll(&pfd, 1, static_cast<int>(remain < 50 ? remain : 50));
      if (pr > 0) {
        if ((pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) != 0) {
          last_err = "serial poll error";
          break;
        }
        uint8_t tmp[128];
        const ssize_t n = ::read(fd_, tmp, sizeof(tmp));
        if (n > 0) buf.insert(buf.end(), tmp, tmp + n);
        // 收齐候选帧：读响应 3+2*count+2；写响应固定 8 字节
        std::size_t need = 0;
        if (expected_fc == FC_READ_HOLDING || expected_fc == FC_READ_INPUT) {
          need = 3 + static_cast<std::size_t>(expected_read_count) * 2 + 2;
        } else {
          need = 8;
        }
        if (buf.size() >= need) {
          struct pollfd pfd2 {};
          pfd2.fd = fd_;
          pfd2.events = POLLIN;
          if (::poll(&pfd2, 1, 8) > 0) {
            const ssize_t n2 = ::read(fd_, tmp, sizeof(tmp));
            if (n2 > 0) buf.insert(buf.end(), tmp, tmp + n2);
          }
          break;
        }
      } else if (pr < 0 && errno != EINTR) {
        last_err = "poll failed: " + std::string(std::strerror(errno));
        break;
      }
    }
    if (buf.size() < 5) {
      last_err = "timeout waiting response";
      if (attempt + 1 < attempts && cfg_.retry_delay_ms > 0) {
        ::usleep(static_cast<useconds_t>(cfg_.retry_delay_ms) * 1000U);
      }
      continue;
    }

    ModbusResponse resp;
    if (expected_fc == FC_READ_HOLDING || expected_fc == FC_READ_INPUT) {
      resp = parse_read_response(buf.data(), buf.size(), cfg_.slave_id, expected_fc);
      if (resp.error == ModbusError::OK &&
          resp.registers.size() != expected_read_count) {
        resp.error = ModbusError::BAD_LENGTH;
      }
    } else {
      resp = parse_write_single_response(buf.data(), buf.size(), cfg_.slave_id);
      if (resp.error == ModbusError::OK &&
          (resp.registers.size() < 2 || resp.registers[0] != expected_addr ||
           resp.registers[1] != expected_value)) {
        resp.error = ModbusError::BAD_LENGTH;
      }
    }

    if (resp.error == ModbusError::OK) {
      out = std::move(resp.registers);
      return true;
    }
    last_err = describe_error(resp.error, resp.exception_code);
    if (resp.error == ModbusError::EXCEPTION) {
      // 从站明确返回异常码，不重试
      err = last_err;
      return false;
    }
    if (attempt + 1 < attempts && cfg_.retry_delay_ms > 0) {
      ::usleep(static_cast<useconds_t>(cfg_.retry_delay_ms) * 1000U);
    }
  }
  err = "modbus failed after " + std::to_string(attempts) + " attempt(s): " + last_err;
  return false;
}

bool ModbusMaster::read_holding(uint16_t addr, uint16_t count,
                                std::vector<uint16_t> & out, std::string & err) {
  if (count == 0 || count > 125) {
    err = "invalid register count: " + std::to_string(count);
    return false;
  }
  const auto req = build_read_holding(cfg_.slave_id, addr, count);
  return transaction(req, FC_READ_HOLDING, static_cast<uint8_t>(count), 0, 0, out, err);
}

bool ModbusMaster::read_input(uint16_t addr, uint16_t count,
                              std::vector<uint16_t> & out, std::string & err) {
  if (count == 0 || count > 125) {
    err = "invalid register count: " + std::to_string(count);
    return false;
  }
  const auto req = build_read_input(cfg_.slave_id, addr, count);
  return transaction(req, FC_READ_INPUT, static_cast<uint8_t>(count), 0, 0, out, err);
}

bool ModbusMaster::write_single(uint16_t addr, uint16_t value, std::string & err) {
  const auto req = build_write_single(cfg_.slave_id, addr, value);
  std::vector<uint16_t> out;
  return transaction(req, FC_WRITE_SINGLE, 0, addr, value, out, err);
}

}  // namespace core
}  // namespace driver_gpio
