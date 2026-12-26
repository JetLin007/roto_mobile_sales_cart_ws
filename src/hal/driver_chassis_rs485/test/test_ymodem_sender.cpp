// =============================================================================
// test_ymodem_sender.cpp — YmodemSender 协议契约单测（fake 对端回环）
// -----------------------------------------------------------------------------
// FakeReceiver 模拟 MCU bootloader 的最小行为：
//   持续发 'C' 等头块；头块 ACK 后再发 'C' 开传；数据块按 CRC 回 ACK/NAK；
//   EOT 回 ACK；结束块回 ACK。收集收到的文件字节用于比对。
// =============================================================================
#include "driver_chassis_rs485/core/ymodem_sender.hpp"

#include <gtest/gtest.h>

#include <cstring>
#include <fstream>
#include <string>
#include <vector>

namespace drv = driver_chassis_rs485;

namespace {

constexpr std::uint8_t SOH = 0x01;
constexpr std::uint8_t EOT = 0x04;
constexpr std::uint8_t ACK = 0x06;
constexpr std::uint8_t NAK = 0x15;
constexpr std::uint8_t C  = 0x43;

class FakeLink {
 public:
  // 由测试主动注入握手字符（替代直接访问私有 rx_）
  void queue_handshake() { rx_.push_back(C); }

  // ---- sender 侧注入的读写 ----
  drv::YmodemSender::WriteFn writer() {
    return [this](const std::uint8_t *data, std::size_t len) {
      tx_.insert(tx_.end(), data, data + len);
      pump();  // 每写一批就喂给 receiver 状态机
      return true;
    };
  }
  drv::YmodemSender::ReadFn reader() {
    return [this](std::uint8_t *buf, std::size_t max_len, int) {
      const std::size_t n = std::min(max_len, rx_.size());
      std::memcpy(buf, rx_.data(), n);
      rx_.erase(rx_.begin(), rx_.begin() + n);
      return static_cast<int>(n);
    };
  }

  // receiver 收集到的文件载荷（去块0/填充字节）
  std::vector<std::uint8_t> received_file;  // 测试断言入口，实际指向私有 received_file_
  bool corrupt_next_data = false;  // 置 true：下一个数据块回 NAK（测重发）
  int nak_count = 0;

 private:
  void pump() {
    // 把 tx_ 按字节喂给 receiver 状态机
    while (!tx_.empty()) {
      const std::uint8_t b = tx_.front();
      tx_.erase(tx_.begin());
      feed(b);
    }
  }

  void feed(std::uint8_t b) {
    if (expect_eot_) {
      if (b == EOT) {
        rx_.push_back(ACK);
        expect_eot_ = false;
      }
      return;
    }
    rx_buf_.push_back(b);
    // 收满一个完整包（133B）就处理
    while (rx_buf_.size() >= 133 && rx_buf_[0] == SOH) {
      std::vector<std::uint8_t> pkt(rx_buf_.begin(), rx_buf_.begin() + 133);
      rx_buf_.erase(rx_buf_.begin(), rx_buf_.begin() + 133);
      handle_packet(pkt);
    }
    // 非包垃圾：包以 SOH 开头，其他字节直接丢
    if (rx_buf_.size() > 2 && rx_buf_[0] != SOH) rx_buf_.erase(rx_buf_.begin());
  }

  void handle_packet(const std::vector<std::uint8_t> &pkt) {
    const std::uint8_t seq = pkt[1];
    const std::uint16_t crc = (pkt[131] << 8) | pkt[132];
    const bool crc_ok =
        crc == drv::YmodemSender::crc16_ccitt(&pkt[3], 128);
    if (seq == 0x00 && !header_done_) {
      // 头块：ACK 后发 'C' 开传
      if (crc_ok) {
        header_done_ = true;
        rx_.push_back(ACK);
        rx_.push_back(C);
      } else {
        rx_.push_back(NAK);
      }
      return;
    }
    if (seq == 0x00) {
      // 结束块：ACK
      rx_.push_back(crc_ok ? ACK : NAK);
      return;
    }
    // 数据块
    if (!crc_ok || (corrupt_next_data && seq == expect_seq_)) {
      corrupt_next_data = false;
      nak_count++;
      rx_.push_back(NAK);
      return;
    }
    EXPECT_EQ(seq, expect_seq_);
    // 提取有效载荷（去除 0x1A 填充尾）
    for (int i = 0; i < 128; ++i) {
      const std::uint8_t d = pkt[3 + i];
      if (d == 0x1A) break;
      received_file.push_back(d);
    }
    expect_seq_++;
    rx_.push_back(ACK);
    expect_eot_ = true;  // 最后一块 ACK 后，下一个期望字节就是 EOT
  }

  std::vector<std::uint8_t> tx_;      // master -> slave
  std::vector<std::uint8_t> rx_;      // slave -> master
  std::vector<std::uint8_t> rx_buf_;  // receiver 组包缓冲
  bool header_done_ = false;
  bool expect_eot_ = false;
  std::uint8_t expect_seq_ = 1;
};

// 写一个临时固件文件
std::string write_firmware(const std::string &path, const std::string &content) {
  std::ofstream f(path, std::ios::binary);
  f << content;
  f.close();
  return path;
}

}  // namespace

TEST(YmodemSender, SendWholeFileAndReceiverCollectsIt) {
  const std::string path = "/tmp/ymodem_test_fw.bin";
  const std::string content(300, 'A');  // 跨 3 个块
  write_firmware(path, content);

  FakeLink link;
  link.queue_handshake();  // receiver 启动：发 'C' 等头块

  std::string err;
  std::size_t last_sent = 0;
  const bool ok = drv::YmodemSender().send_file(
      path, "firmware.bin", link.writer(), link.reader(),
      [&](std::size_t sent, std::size_t) { last_sent = sent; }, err);

  EXPECT_TRUE(ok) << err;
  EXPECT_EQ(last_sent, content.size());
  ASSERT_EQ(link.received_file.size(), content.size());
  EXPECT_EQ(std::string(link.received_file.begin(), link.received_file.end()),
            content);
  EXPECT_EQ(link.nak_count, 0);
}

TEST(YmodemSender, RetryOnNakEventuallySucceeds) {
  const std::string path = "/tmp/ymodem_test_fw2.bin";
  const std::string content(128, 'B');  // 单块
  write_firmware(path, content);

  FakeLink link;
  link.queue_handshake();
  link.corrupt_next_data = true;  // 第一个数据块回 NAK

  std::string err;
  const bool ok = drv::YmodemSender().send_file(
      path, "firmware.bin", link.writer(), link.reader(),
      [](std::size_t, std::size_t) {}, err);

  EXPECT_TRUE(ok) << err;
  EXPECT_EQ(link.nak_count, 1);  // 重发一次后成功
  ASSERT_EQ(link.received_file.size(), content.size());
}
