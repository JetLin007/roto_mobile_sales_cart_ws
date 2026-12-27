// =============================================================================
// tts_rs485.cpp — BY-E001 TTS 模块 RS485 通信实现（自有协议 V1.2 §6.2）
// -----------------------------------------------------------------------------
// 纯 C++（不含 ROS 运行时，符合接口裁决 D6）。
// 串口配置照搬 driver_chassis_rs485 已在 RK 验证的 raw 8N1 模式；
// 帧拼装：'#' + [mN] + [vN] + text，整体 iconv UTF-8→GB2312（等价 Python encode('gb2312')）。
// 无硬件（dry_run）：open 失败只置 available=false，speak 打日志返回成功，不崩溃。
// =============================================================================

#include "driver_audio/core/tts_rs485.hpp"

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <fcntl.h>
#include <iconv.h>
#include <poll.h>
#include <termios.h>
#include <thread>
#include <time.h>
#include <unistd.h>

namespace driver_audio {
namespace core {

namespace {

// 单调时钟毫秒（超时与日志限流用，不依赖 ROS 时间）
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
    default:     return B0;
  }
}

// iconv：UTF-8 → 指定编码，无法转换的字节替换为 '?'（等价 Python errors='replace'）
std::vector<uint8_t> iconv_convert(const std::string & in,
                                   const char * to, const char * from) {
  std::vector<uint8_t> result;
  iconv_t cd = iconv_open(to, from);
  if (cd == reinterpret_cast<iconv_t>(-1)) {
    result.assign(in.begin(), in.end());  // 降级：原样返回
    return result;
  }
  size_t inleft = in.size();
  char * inptr = const_cast<char *>(in.data());
  char outbuf[4096];
  while (inleft > 0) {
    char * outptr = outbuf;
    size_t outleft = sizeof(outbuf);
    size_t r = iconv(cd, &inptr, &inleft, &outptr, &outleft);
    result.insert(result.end(), outbuf, outptr);
    if (r != static_cast<size_t>(-1)) break;        // 转换完成
    if (errno == E2BIG) continue;                    // 输出缓冲满，清空再续
    // EILSEQ / EINVAL：跳过一个输入字节，输出 '?'
    result.push_back('?');
    if (inleft == 0) break;
    ++inptr;
    --inleft;
  }
  iconv_close(cd);
  return result;
}

// 回复中是否包含 "OK"（模块收帧应答，通常 2 字节）
bool has_ok_reply(const std::vector<uint8_t> & buf) {
  for (size_t i = 0; i + 1 < buf.size(); ++i) {
    if (buf[i] == 'O' && buf[i + 1] == 'K') return true;
  }
  return false;
}

// Python 风格 bytes repr：可打印 ASCII 原样，其余 \xHH（用于 dry-run 日志与金标准比对）
std::string bytes_repr(const std::vector<uint8_t> & b) {
  std::string out = "b'";
  for (uint8_t c : b) {
    if (c == '\\') out += "\\\\";
    else if (c == '\'') out += "\\'";
    else if (c == '\n') out += "\\n";
    else if (c == '\r') out += "\\r";
    else if (c == '\t') out += "\\t";
    else if (c >= 0x20 && c < 0x7f) out.push_back(static_cast<char>(c));
    else {
      char buf[5];
      std::snprintf(buf, sizeof(buf), "\\x%02x", c);
      out += buf;
    }
  }
  out += "'";
  return out;
}

}  // namespace

// =============================================================================
TtsRs485::TtsRs485() = default;
TtsRs485::~TtsRs485() { close(); }

bool TtsRs485::is_valid_speaker(int speaker) {
  static const int kValid[] = {3, 51, 52, 53, 54, 55};
  for (int v : kValid) if (v == speaker) return true;
  return false;
}

// '#' + [mN](合法发音人) + [vN](1-10) + text → 整体 UTF-8→GB2312
std::vector<uint8_t> TtsRs485::build_frame(const std::string & text,
                                           int speaker, int volume) {
  std::string frame = "#";
  if (is_valid_speaker(speaker)) {
    frame += "[m" + std::to_string(speaker) + "]";
  }
  if (volume >= 1 && volume <= 10) {
    frame += "[v" + std::to_string(volume) + "]";
  }
  frame += text;
  return iconv_convert(frame, "GB2312", "UTF-8");
}

int64_t TtsRs485::estimate_speak_ms(const std::string & text) {
  constexpr int64_t kBaseMs = 300;
  constexpr int64_t kPerCjkMs = 280;
  constexpr int64_t kPerAsciiMs = 150;
  int64_t ms = kBaseMs;
  for (size_t i = 0; i < text.size();) {
    const unsigned char c = static_cast<unsigned char>(text[i]);
    size_t len = 1;
    if (c >= 0x80) {
      if ((c >> 5) == 0x6) len = 2;
      else if ((c >> 4) == 0xE) len = 3;
      else len = 4;
    }
    ms += (len == 1) ? kPerAsciiMs : kPerCjkMs;
    i += len;
  }
  return ms;
}

bool TtsRs485::open(const std::string & port, uint32_t baud,
                    double timeout_sec, bool dry_run) {
  close();
  busy_until_ms_ = 0;
  port_ = port;
  baud_ = baud;
  timeout_sec_ = timeout_sec;
  dry_run_ = dry_run;
  if (port.empty()) {
    log("WARN: TTS RS485 port empty -> dry-run: log only, no crash");
    return false;
  }
  if (!open_serial()) {
    if (dry_run_) {
      // dry-run：只打日志，不抛错（PC 联调无硬件）
      log("WARN: TTS RS485 open failed (" + port +
          ") -> dry-run: log only, no crash");
    }
    return false;
  }
  log("TTS RS485 opened: " + port + " @ " + std::to_string(baud));
  return true;
}

void TtsRs485::close() {
  if (fd_ >= 0) { ::close(fd_); fd_ = -1; }
}

bool TtsRs485::open_serial() {
  const speed_t speed = baud_to_speed(baud_);
  if (speed == B0) {
    log("ERROR: unsupported baudrate: " + std::to_string(baud_));
    return false;
  }
  fd_ = ::open(port_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
  if (fd_ < 0) {
    const int64_t now = now_ms_mono();
    if (now - last_err_log_ms_ >= 5000) {
      log(std::string("ERROR: open ") + port_ + " failed: " + std::strerror(errno));
      last_err_log_ms_ = now;
    }
    return false;
  }
  struct termios tio;
  if (tcgetattr(fd_, &tio) != 0) {
    log(std::string("ERROR: tcgetattr failed: ") + std::strerror(errno));
    close();
    return false;
  }
  // raw 8N1，与底盘 _StdSerial 完全一致
  tio.c_iflag = 0;
  tio.c_oflag = 0;
  tio.c_cflag = CLOCAL | CREAD | CS8;
  tio.c_lflag = 0;
  cfsetispeed(&tio, speed);
  cfsetospeed(&tio, speed);
  tio.c_cc[VMIN] = 0;
  tio.c_cc[VTIME] = 0;
  if (tcsetattr(fd_, TCSANOW, &tio) != 0) {
    log(std::string("ERROR: tcsetattr failed: ") + std::strerror(errno));
    close();
    return false;
  }
  tcflush(fd_, TCIOFLUSH);
  return true;
}

bool TtsRs485::write_all(const std::vector<uint8_t> & data) {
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

bool TtsRs485::speak(const std::string & text, int speaker, int volume,
                     int inter_msg_ms) {
  const std::vector<uint8_t> frame = build_frame(text, speaker, volume);

  // 无硬件 dry-run：只打日志，返回成功
  if (!is_available()) {
    log("DRY-RUN speak speaker=" + std::to_string(speaker) +
        " vol=" + std::to_string(volume) + " -> " +
        std::to_string(frame.size()) + " bytes: " + bytes_repr(frame));
    return true;
  }

  try {
    // 模块只在收帧后回 "OK"（实测 ~0.1s），不回报"播报完成"；播报期间写入新帧会打断
    // 当前播报（长句被截断）。因此按上一条估算播报结束时刻 + inter_msg_ms 做节流。
    const int64_t now0 = now_ms_mono();
    int64_t wait_until = busy_until_ms_;
    if (inter_msg_ms > 0) wait_until += inter_msg_ms;
    if (wait_until > now0) {
      std::this_thread::sleep_for(std::chrono::milliseconds(wait_until - now0));
    }
    tcflush(fd_, TCIOFLUSH);
    if (!write_all(frame)) {
      log("ERROR: TTS write failed");
      return false;
    }
    tcdrain(fd_);  // 确保帧完全发出后再读

    // 等模块回复 "OK"（通常 2 字节），收到即结束等待；超时视为无应答
    std::vector<uint8_t> buf;
    buf.reserve(64);
    const int64_t deadline = now_ms_mono() +
                             static_cast<int64_t>(timeout_sec_ * 1000);
    while (true) {
      if (has_ok_reply(buf)) break;
      const int remain = static_cast<int>(deadline - now_ms_mono());
      if (remain <= 0) break;
      struct pollfd pfd{fd_, POLLIN, 0};
      if (poll(&pfd, 1, std::min(remain, 2)) > 0) {
        uint8_t tmp[128];
        const ssize_t n = ::read(fd_, tmp, sizeof(tmp));
        if (n > 0) buf.insert(buf.end(), tmp, tmp + n);
      }
    }
    const int64_t now1 = now_ms_mono();
    if (has_ok_reply(buf)) {
      // 模块已应答 → 按字数估算播报时长占位，防止下一条提前写入打断本条
      const int64_t play_ms = estimate_speak_ms(text);
      busy_until_ms_ = now1 + play_ms;
      log("TTS spoke text=" + text.substr(0, 24) + " resp=" + bytes_repr(buf) +
          " play_ms=" + std::to_string(play_ms));
    } else {
      // 无应答（模块未接/异常）→ 不占用播报时长，避免阻塞后续播报
      busy_until_ms_ = now1;
      log("TTS spoke text=" + text.substr(0, 24) + " resp=" + bytes_repr(buf));
    }
    return true;
  } catch (const std::exception & e) {
    log(std::string("ERROR: TTS speak failed: ") + e.what());
    return false;
  }
}

void TtsRs485::log(const std::string & s) const {
  if (log_) log_(s);
}

}  // namespace core
}  // namespace driver_audio
