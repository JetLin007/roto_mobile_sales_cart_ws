#ifndef DRIVER_GPS_CORE_GPS_MASTER_HPP_
#define DRIVER_GPS_CORE_GPS_MASTER_HPP_

// ============================================================================
// gps_master — ZL-GPS-012 Modbus-RTU 同步主站（纯 C++，仅 POSIX termios/poll）
// ----------------------------------------------------------------------------
// 与 Python 参考实现 modbus_client.py / gps_module.py 对齐：
//   - 8N1 无流控 raw 模式，非阻塞打开 + poll 超时
//   - FC03 读保持寄存器；超时按 retries 重试，协议/异常响应不重试
//   - read_all 分 5 次事务读取 150..181 全部定位寄存器
//
// 线程模型：单个 worker 线程独占本对象，方法不做内部加锁。
// ============================================================================

#include <cstdint>
#include <string>
#include <vector>

#include "driver_gps/core/gps_codec.hpp"

namespace driver_gps {
namespace core {

struct GpsMasterConfig {
  std::string port = "/dev/cart_485_port6";
  uint32_t baudrate = 9600;
  uint8_t slave_id = 1;
  int timeout_ms = 1000;    // 单次响应超时
  int retries = 2;          // 超时后的额外重试次数（总尝试 = retries + 1）
  int retry_delay_ms = 200;
};

class GpsMaster {
 public:
  explicit GpsMaster(GpsMasterConfig config);
  ~GpsMaster();

  GpsMaster(const GpsMaster &) = delete;
  GpsMaster & operator=(const GpsMaster &) = delete;

  // 打开并配置串口；失败返回 false 并填充 err（不抛异常，便于节点降级）
  bool open(std::string * err = nullptr);
  void close();
  bool is_open() const { return fd_ >= 0; }

  const GpsMasterConfig & config() const { return cfg_; }

  // FC03 读保持寄存器
  bool read_holding_registers(uint16_t addr, uint16_t count,
                              std::vector<uint16_t> & out, std::string & err);

  // 一次性读取全部定位数据（分 5 块事务，与 Python read_all 一致）
  bool read_all(GpsSample & out, std::string & err);

 private:
  enum class ReadStatus { kOk, kTimeout, kProtocolError };

  bool write_all(const std::vector<uint8_t> & frame, std::string & err);
  ReadStatus read_response(uint16_t expected_count,
                           std::vector<uint16_t> & out, std::string & err);

  GpsMasterConfig cfg_;
  int fd_ = -1;
};

}  // namespace core
}  // namespace driver_gps

#endif  // DRIVER_GPS_CORE_GPS_MASTER_HPP_
