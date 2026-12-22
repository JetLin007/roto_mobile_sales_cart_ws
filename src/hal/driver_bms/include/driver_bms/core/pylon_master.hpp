#ifndef DRIVER_BMS_CORE_PYLON_MASTER_HPP_
#define DRIVER_BMS_CORE_PYLON_MASTER_HPP_

// ============================================================================
// pylon_master — PYLON BMS 同步主站（纯 C++，仅依赖 POSIX termios/poll）
// ----------------------------------------------------------------------------
// 职责：
//   1. RS485 串口 RAII（9600 8N1 无流控，与 cart_config.json BMS-01 对齐）
//   2. 请求/响应事务：build_frame → write_all → 帧头驱动收包 → parse_frame
//   3. 仅对“超时/收不齐”做有限重试；校验失败/RTN 错误立即返回（与 Python 一致）
//
// 线程模型：单个 worker 线程独占本对象，方法不做内部加锁。
// ============================================================================

#include <cstdint>
#include <string>

#include "driver_bms/core/bms_analog.hpp"
#include "driver_bms/core/pylon_codec.hpp"

namespace driver_bms {
namespace pylon {

struct PylonMasterConfig {
  std::string port = "/dev/cart_485_port4";  // udev 稳定别名=物理通道4（CH9344 重枚举致 tty 名漂移时不变）
  uint32_t baudrate = 9600;
  int timeout_ms = 3000;    // 单次响应整体超时（cart_config command_timeout_ms）
  int retries = 2;          // 超时后的额外重试次数（总尝试 = retries + 1）
  int retry_delay_ms = 300;
  uint8_t slave_id = 1;     // 2026-12-21 真机实测 BMS 地址=1（cart_config 旧值 2 误写）
  uint8_t ver = kDefaultVer;
};

class PylonMaster {
 public:
  explicit PylonMaster(PylonMasterConfig config);
  ~PylonMaster();

  PylonMaster(const PylonMaster &) = delete;
  PylonMaster & operator=(const PylonMaster &) = delete;

  // 打开并配置串口；失败返回 false 并填充 err（不抛异常，便于节点降级）
  bool open(std::string * err = nullptr);
  void close();
  bool is_open() const { return fd_ >= 0; }

  // 0x42 定点数遥测事务（INFO=0xFF 全量）。成功时 out 为解析后的模拟量。
  bool read_analog(bms::BmsAnalogData & out, std::string & err);

  // 通用事务：发送指定 CID2+INFO，收包并校验。成功时 resp 为解析帧且 RTN=0。
  // timeout 类失败会按配置重试；协议/RTN 错误不重试。
  bool transaction(uint8_t cid2, const Bytes & info, ParsedFrame & resp,
                   std::string & err, uint8_t cid1 = kCid1Battery);

 private:
  // 写满整帧（处理 EINTR/部分写）
  bool write_all(const Bytes & frame, std::string & err);

  // 帧头驱动收包：SOI → 12B 头 → 按 LENGTH 收 INFO+CHKSUM+EOI。
  // 收齐即返回完整原始帧；超时/不完整返回 false。
  bool read_response(Bytes & raw, std::string & err);

  // 在 deadline（steady_clock 毫秒时间戳）前读满 n 字节；超时返回 false，
  // out 追加实际读到的字节（可能短于 n）。
  bool read_exact(std::size_t n, Bytes & out, int64_t deadline_ms);

  PylonMasterConfig cfg_;
  int fd_ = -1;
};

}  // namespace pylon
}  // namespace driver_bms

#endif  // DRIVER_BMS_CORE_PYLON_MASTER_HPP_
