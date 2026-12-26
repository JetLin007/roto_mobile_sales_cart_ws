#include "driver_chassis_rs485/core/ymodem_sender.hpp"

#include <algorithm>
#include <chrono>
#include <cstring>
#include <fstream>
#include <iterator>
#include <vector>

namespace driver_chassis_rs485 {

namespace {
constexpr std::uint8_t SOH = 0x01;
constexpr std::uint8_t EOT = 0x04;
constexpr std::uint8_t ACK = 0x06;
constexpr std::uint8_t NAK = 0x15;
constexpr std::uint8_t CAN = 0x18;
constexpr std::uint8_t C   = 0x43;

constexpr int PAYLOAD = 128;      // 定长包载荷（test_ota.py packet_size=128）
constexpr int PKT_OVERHEAD = 5;   // SOH + seq + ~seq + CRC(2)
constexpr int START_TIMEOUT_MS = 60000;  // 等对端第一个 'C'
constexpr int PKT_TIMEOUT_MS   = 10000;  // 每包等 ACK 超时
constexpr int EOT_TIMEOUT_MS   = 5000;
constexpr int RETRIES          = 10;   // 单包最大重发次数
constexpr int EOT_RETRIES      = 3;

// 在 timeout_ms 内等到 wants 中任意字节（中间杂字节直接丢弃）。
// 返回命中的字节；0=超时；-1=通道错误。
int wait_for_byte(const std::vector<std::uint8_t> &wants, int timeout_ms,
                  const YmodemSender::ReadFn &read) {
  std::uint8_t tmp[64];
  const auto deadline =
      std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
  while (std::chrono::steady_clock::now() < deadline) {
    const auto remain =
        std::chrono::duration_cast<std::chrono::milliseconds>(
            deadline - std::chrono::steady_clock::now())
            .count();
    const int n = read(tmp, sizeof(tmp), remain > 5 ? static_cast<int>(remain) : 5);
    if (n < 0) return -1;
    for (int i = 0; i < n; ++i) {
      for (std::uint8_t w : wants) {
        if (tmp[i] == w) return w;
      }
    }
  }
  return 0;
}

// 组一个定长包：头部 + payload_buf（PAYLOAD 字节，调用方已填好填充字节）+ CRC 大端
std::vector<std::uint8_t> build_packet(std::uint8_t seq,
                                       const std::uint8_t *payload) {
  std::vector<std::uint8_t> pkt(PAYLOAD + PKT_OVERHEAD, 0);
  pkt[0] = SOH;
  pkt[1] = seq;
  pkt[2] = static_cast<std::uint8_t>(~seq);
  std::memcpy(&pkt[3], payload, PAYLOAD);
  const std::uint16_t crc = YmodemSender::crc16_ccitt(&pkt[3], PAYLOAD);
  pkt[PAYLOAD + 3] = static_cast<std::uint8_t>(crc >> 8);
  pkt[PAYLOAD + 4] = static_cast<std::uint8_t>(crc & 0xFF);
  return pkt;
}

}  // namespace

std::uint16_t YmodemSender::crc16_ccitt(const std::uint8_t *data,
                                        std::size_t len) {
  std::uint16_t crc = 0;
  for (std::size_t i = 0; i < len; ++i) {
    crc ^= static_cast<std::uint16_t>(data[i]) << 8;
    for (int b = 0; b < 8; ++b) {
      crc = (crc & 0x8000) ? static_cast<std::uint16_t>((crc << 1) ^ 0x1021)
                           : static_cast<std::uint16_t>(crc << 1);
    }
  }
  return crc;
}

bool YmodemSender::send_file(const std::string &path,
                             const std::string &display_name, WriteFn write,
                             ReadFn read, ProgressCb progress,
                             std::string &err) {
  // ---- 读入整个固件（STM32 固件通常 < 512KB，一次性载入内存）----
  std::ifstream f(path, std::ios::binary);
  if (!f) {
    err = "cannot open firmware: " + path;
    return false;
  }
  std::vector<std::uint8_t> bytes((std::istreambuf_iterator<char>(f)),
                                  std::istreambuf_iterator<char>());
  f.close();
  if (bytes.empty()) {
    err = "empty firmware: " + path;
    return false;
  }
  const std::size_t total = bytes.size();

  // ---- 等对端 'C'（CRC 模式握手）----
  // 若 bootloader 已在等待数据（例如上次传输中断后残留），它收到触发帧
  // 会回 NAK，同样视为已就绪，继续发头块（后续重发逻辑会处理同步）。
  const int hand = wait_for_byte({C, NAK}, START_TIMEOUT_MS, read);
  if (hand != C && hand != NAK) {
    err = "timeout waiting receiver 'C'";
    return false;
  }

  // 发一包并等 ACK（NAK/超时重发；CAN 立即中止）
  auto send_packet_wait_ack = [&](const std::vector<std::uint8_t> &pkt) -> bool {
    for (int attempt = 0; attempt < RETRIES; ++attempt) {
      if (!write(pkt.data(), pkt.size())) {
        err = "write failed";
        continue;
      }
      const int r = wait_for_byte({ACK, NAK, CAN}, PKT_TIMEOUT_MS, read);
      if (r == ACK) return true;
      if (r == CAN) {
        err = "receiver cancelled (CAN)";
        return false;
      }
      // NAK / 超时：重发同一包
    }
    err = "ACK timeout after retries";
    return false;
  };

  // ---- 块 0：文件名 + 文件大小，填充 0x00 ----
  {
    std::uint8_t payload[PAYLOAD];
    std::memset(payload, 0, sizeof(payload));
    std::size_t off = 0;
    for (char ch : display_name) payload[off++] = static_cast<std::uint8_t>(ch);
    payload[off++] = 0;  // 文件名终止
    const std::string size_str = std::to_string(total);
    for (char ch : size_str) payload[off++] = static_cast<std::uint8_t>(ch);
    if (!send_packet_wait_ack(build_packet(0x00, payload))) return false;
  }

  // ---- 数据块 ----
  std::size_t sent = 0;
  std::uint8_t seq = 1;
  while (sent < total) {
    std::uint8_t payload[PAYLOAD];
    std::memset(payload, 0x1A, sizeof(payload));  // 不足 128B 以 SUB 填充
    const std::size_t chunk = std::min(static_cast<std::size_t>(PAYLOAD), total - sent);
    std::memcpy(payload, &bytes[sent], chunk);
    if (!send_packet_wait_ack(build_packet(seq, payload))) return false;
    sent += chunk;
    if (progress) progress(sent, total);
    seq++;
  }

  // ---- EOT：对端可能对第一个 EOT 回 NAK，标准做法是重发 EOT 等 ACK ----
  bool eot_ack = false;
  for (int i = 0; i < EOT_RETRIES && !eot_ack; ++i) {
    const std::uint8_t eot = EOT;
    if (!write(&eot, 1)) break;
    const int r = wait_for_byte({ACK, NAK}, EOT_TIMEOUT_MS, read);
    if (r == ACK) eot_ack = true;
  }
  if (!eot_ack) {
    err = "EOT not acked";
    return false;
  }

  // ---- 结束块：空文件名头块收尾 ----
  {
    std::uint8_t payload[PAYLOAD];
    std::memset(payload, 0, sizeof(payload));
    if (!send_packet_wait_ack(build_packet(0x00, payload))) return false;
  }
  return true;
}

}  // namespace driver_chassis_rs485
