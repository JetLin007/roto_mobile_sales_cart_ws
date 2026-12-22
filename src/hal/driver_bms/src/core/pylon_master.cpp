#include "driver_bms/core/pylon_master.hpp"

#include <cerrno>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>

namespace driver_bms {
namespace pylon {

namespace {

int64_t now_ms() {
  return std::chrono::duration_cast<std::chrono::milliseconds>(
             std::chrono::steady_clock::now().time_since_epoch())
      .count();
}

speed_t baud_to_speed(uint32_t baud) {
  switch (baud) {
    case 1200: return B1200;
    case 2400: return B2400;
    case 4800: return B4800;
    case 9600: return B9600;
    case 19200: return B19200;
    case 38400: return B38400;
    case 57600: return B57600;
    case 115200: return B115200;
    default: return B9600;
  }
}

}  // namespace

PylonMaster::PylonMaster(PylonMasterConfig config) : cfg_(std::move(config)) {}

PylonMaster::~PylonMaster() { close(); }

bool PylonMaster::open(std::string * err) {
  close();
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

  const speed_t speed = baud_to_speed(cfg_.baudrate);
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

  // 非阻塞 + 自行 poll 超时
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

void PylonMaster::close() {
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
}

bool PylonMaster::write_all(const Bytes & frame, std::string & err) {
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

bool PylonMaster::read_exact(std::size_t n, Bytes & out, int64_t deadline_ms) {
  const std::size_t begin = out.size();
  while (out.size() - begin < n) {
    const int64_t remain64 = deadline_ms - now_ms();
    if (remain64 <= 0) return false;
    const int wait_ms = static_cast<int>(std::min<int64_t>(remain64, 3000));

    struct pollfd pfd {};
    pfd.fd = fd_;
    pfd.events = POLLIN;
    const int pr = ::poll(&pfd, 1, wait_ms);
    if (pr == 0) continue;  // 单次 poll 窗口到期，回到 deadline 判断
    if (pr < 0) {
      if (errno == EINTR) continue;
      return false;
    }
    if ((pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) != 0) return false;
    if ((pfd.revents & POLLIN) == 0) continue;

    uint8_t buf[256];
    const std::size_t need = n - (out.size() - begin);
    const ssize_t r = ::read(fd_, buf, std::min<std::size_t>(need, sizeof(buf)));
    if (r > 0) {
      out.insert(out.end(), buf, buf + r);
    } else if (r == 0) {
      return false;  // 对端关闭
    } else if (errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) {
      return false;
    }
  }
  return true;
}

bool PylonMaster::read_response(Bytes & raw, std::string & err) {
  const int64_t deadline = now_ms() + cfg_.timeout_ms;
  raw.clear();

  // 1) 帧头驱动：在 deadline 内扫描 SOI，丢弃线路噪声（与经验教训一致，
  //    不允许“无帧头按超时切包”的降级路径）
  bool got_soi = false;
  while (now_ms() < deadline) {
    Bytes one;
    if (!read_exact(1, one, deadline)) break;
    if (one[0] == kSoi) {
      raw.push_back(kSoi);
      got_soi = true;
      break;
    }
  }
  if (!got_soi) {
    err = "timeout waiting SOI (0x3E)";
    return false;
  }

  // 2) 固定 12 字节头：VER ADR CID1 CID2 LENGTH
  Bytes head;
  if (!read_exact(12, head, deadline) || head.size() < 12) {
    err = "incomplete frame header (12B)";
    return false;
  }
  raw.insert(raw.end(), head.begin(), head.end());

  // 3) 解析 LENGTH 并校验 LCHKSUM
  try {
    Bytes len_decoded = hex_decode(Bytes(head.begin() + 8, head.begin() + 12));
    const uint16_t length =
        static_cast<uint16_t>((len_decoded[0] << 8) | len_decoded[1]);
    if (!verify_length(length)) {
      err = "LCHKSUM verification failed";
      return false;
    }
    const uint16_t lenid = length & 0x0FFF;

    // 4) INFO(lenid ASCII) + CHKSUM(4) + EOI(1)
    Bytes tail;
    if (!read_exact(static_cast<std::size_t>(lenid) + 5, tail, deadline) ||
        tail.size() < static_cast<std::size_t>(lenid) + 5) {
      // 兼容部分 USB-485 丢失末尾 CR：已收到 lenid+4 则补 EOI
      if (tail.size() >= static_cast<std::size_t>(lenid) + 4) {
        tail.resize(static_cast<std::size_t>(lenid) + 4);
        tail.push_back(kEoi);
      } else {
        err = "incomplete frame payload (want " + std::to_string(lenid + 5) +
              " got " + std::to_string(tail.size()) + ")";
        return false;
      }
    }
    if (tail.back() != kEoi) tail.back() = kEoi;  // 与 Python 一致强制纠正末字节
    raw.insert(raw.end(), tail.begin(), tail.end());
    return true;
  } catch (const PylonError & e) {
    err = std::string("length decode error: ") + e.what();
    return false;
  }
}

bool PylonMaster::transaction(uint8_t cid2, const Bytes & info,
                              ParsedFrame & resp, std::string & err, uint8_t cid1) {
  if (fd_ < 0) {
    err = "serial port not open";
    return false;
  }

  const Bytes frame = build_frame(cfg_.ver, cfg_.slave_id, cid1, cid2, info);
  const int total_attempts = std::max(1, cfg_.retries + 1);
  std::string last_err;

  for (int attempt = 0; attempt < total_attempts; ++attempt) {
    tcflush(fd_, TCIOFLUSH);  // 清空上一轮残留，避免脏字节污染帧头扫描

    if (!write_all(frame, last_err)) {
      err = last_err;  // 写失败属于本地严重错误，不做重试
      return false;
    }
    tcdrain(fd_);

    Bytes raw;
    if (!read_response(raw, last_err)) {
      if (attempt + 1 < total_attempts && cfg_.retry_delay_ms > 0) {
        usleep(static_cast<useconds_t>(cfg_.retry_delay_ms) * 1000U);
      }
      continue;
    }

    ParsedFrame parsed;
    try {
      parsed = parse_frame(raw);
    } catch (const PylonError & e) {
      err = std::string("parse frame failed: ") + e.what();
      return false;  // 帧结构错误，重试无意义（与 Python PylonError 不重试一致）
    }

    if (!parsed.lchksum_ok || !parsed.chksum_ok) {
      err = "response checksum mismatch (lchksum=" +
            std::to_string(parsed.lchksum_ok) +
            ", chksum=" + std::to_string(parsed.chksum_ok) + ")";
      return false;
    }
    if (parsed.rtn() != kRtnOk) {
      err = "BMS RTN=0x" + [&] {
        char b[4];
        std::snprintf(b, sizeof(b), "%02X", parsed.rtn());
        return std::string(b);
      }() + " " + rtn_description(parsed.rtn());
      return false;
    }

    resp = std::move(parsed);
    return true;
  }

  err = "no valid response after " + std::to_string(total_attempts) +
        " attempt(s): " + last_err;
  return false;
}

bool PylonMaster::read_analog(bms::BmsAnalogData & out, std::string & err) {
  ParsedFrame resp;
  // 主机请求 DATAINFO=0xFF（与 Python get_analog_fixed 一致，BMS 全量返回）
  if (!transaction(kCid2AnalogFixed, Bytes{0xFF}, resp, err)) return false;
  out = bms::parse_analog_info(resp.info_raw);
  return true;
}

}  // namespace pylon
}  // namespace driver_bms
