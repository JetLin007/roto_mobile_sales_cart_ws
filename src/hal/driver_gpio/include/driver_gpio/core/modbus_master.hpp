#ifndef DRIVER_GPIO_CORE_MODBUS_MASTER_HPP_
#define DRIVER_GPIO_CORE_MODBUS_MASTER_HPP_

#include <cstdint>
#include <string>
#include <vector>

namespace driver_gpio {
namespace core {

// ============================================================================
// modbus_master — 数字量 IO 模块 Modbus-RTU 同步主站（纯 C++，POSIX termios/poll）
// ----------------------------------------------------------------------------
// 线程模型：单线程节点（timer + service 同 executor）独占本对象。
// ============================================================================

struct ModbusMasterConfig {
  std::string port = "/dev/cart_485_port7";
  uint32_t baudrate = 38400;
  uint8_t slave_id = 1;
  int timeout_ms = 300;
  int retries = 1;
  int retry_delay_ms = 60;
  int frame_interval_ms = 20;
};

class ModbusMaster {
 public:
  explicit ModbusMaster(ModbusMasterConfig config);
  ~ModbusMaster();

  ModbusMaster(const ModbusMaster &) = delete;
  ModbusMaster & operator=(const ModbusMaster &) = delete;

  bool open(std::string * err = nullptr);
  void close();
  bool is_open() const { return fd_ >= 0; }

  bool read_holding(uint16_t addr, uint16_t count,
                    std::vector<uint16_t> & out, std::string & err);
  bool read_input(uint16_t addr, uint16_t count,
                  std::vector<uint16_t> & out, std::string & err);
  bool write_single(uint16_t addr, uint16_t value, std::string & err);

 private:
  bool transaction(const std::vector<uint8_t> & req, uint8_t expected_fc,
                   uint8_t expected_read_count, uint16_t expected_addr,
                   uint16_t expected_value, std::vector<uint16_t> & out,
                   std::string & err);

  ModbusMasterConfig cfg_;
  int fd_ = -1;
  int64_t last_tx_ms_ = 0;
};

}  // namespace core
}  // namespace driver_gpio

#endif  // DRIVER_GPIO_CORE_MODBUS_MASTER_HPP_
