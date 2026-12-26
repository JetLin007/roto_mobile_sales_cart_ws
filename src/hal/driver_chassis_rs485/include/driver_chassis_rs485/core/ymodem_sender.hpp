#ifndef DRIVER_CHASSIS_RS485_CORE_YMODEM_SENDER_HPP_
#define DRIVER_CHASSIS_RS485_CORE_YMODEM_SENDER_HPP_

// ============================================================================
// YmodemSender — YMODEM 发送端纯协议逻辑（D6 合规：不 include rclcpp）
// ----------------------------------------------------------------------------
// 对齐 scripts/test_ota.py 实测可用的参数：
//   - 128B 定长包（SOH），非 1K（STX）；
//   - CRC-CCITT（poly 0x1021，init 0x0000）模式，对端先发 'C' 握手；
//   - 数据块不足 128B 时以 0x1A(SUB) 填充；
//   - 结束块：EOT → 空文件名头块收尾。
// 通道抽象成 ReadFn/WriteFn，hw 层注入串口 fd，测试层注入 fake link。
// ============================================================================

#include <cstddef>
#include <cstdint>
#include <functional>
#include <string>

namespace driver_chassis_rs485 {

class YmodemSender {
 public:
  // 写：向总线写 len 字节，成功返回 true（hw 层内部已做 RS485 分块）
  using WriteFn = std::function<bool(const std::uint8_t *data, std::size_t len)>;
  // 读：在 timeout_ms 内读到的字节数（0=超时无数据，-1=通道错误）
  using ReadFn = std::function<int(std::uint8_t *buf, std::size_t max_len,
                                   int timeout_ms)>;
  // 进度：已发送字节 / 总字节
  using ProgressCb = std::function<void(std::size_t sent, std::size_t total)>;

  // XMODEM/YMODEM-CRC 校验（包尾 2 字节，大端）
  static std::uint16_t crc16_ccitt(const std::uint8_t *data, std::size_t len);

  // 发送 path 文件；display_name 放入协议块0的文件名域（仅占位，MCU 不解析）。
  // 成功返回 true；失败返回 false 并填 err。
  bool send_file(const std::string &path, const std::string &display_name,
                 WriteFn write, ReadFn read, ProgressCb progress,
                 std::string &err);
};

}  // namespace driver_chassis_rs485

#endif  // DRIVER_CHASSIS_RS485_CORE_YMODEM_SENDER_HPP_
