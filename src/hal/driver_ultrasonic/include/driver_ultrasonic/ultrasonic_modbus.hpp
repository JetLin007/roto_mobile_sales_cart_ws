#ifndef DRIVER_ULTRASONIC_MODBUS_HPP_
#define DRIVER_ULTRASONIC_MODBUS_HPP_

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace driver_ultrasonic {

// ============================================================================
// 自包含 Modbus-RTU 同步主站（8N1 raw，poll 超时）
// 参考 driver_gpio 的 modbus_master 实现，独立于 driver_gpio 包
// 覆盖功能码：0x03 读保持寄存器（A05/E08 探头距离值）
// ============================================================================

constexpr uint8_t FC_READ_HOLDING = 0x03;

// Modbus CRC16（多项式 0xA001，初始 0xFFFF），返回低字节在前的 16 位值
uint16_t crc16_modbus(const uint8_t* data, std::size_t len);

// 构建读保持寄存器请求帧（已含 CRC）
std::vector<uint8_t> build_read_holding(uint8_t slave, uint16_t reg, uint16_t count);

// 解析读保持寄存器响应
enum class ModbusError {
  OK,
  TOO_SHORT,
  SLAVE_MISMATCH,
  FC_MISMATCH,
  BAD_CRC,
  BAD_LENGTH,
  EXCEPTION,
};

struct ModbusResponse {
  ModbusError error = ModbusError::OK;
  uint8_t slave = 0;
  uint8_t fc = 0;
  uint8_t exception_code = 0;
  std::vector<uint16_t> registers;
};

ModbusResponse parse_read_response(const uint8_t* data, std::size_t len,
                                   uint8_t expected_slave, uint8_t expected_fc);

std::string describe_error(ModbusError err, uint8_t exception_code = 0);

// ----------------------------------------------------------------------------
// ModbusMaster — 同步主站（单线程节点独占本对象）
// ----------------------------------------------------------------------------
struct ModbusMasterConfig {
  std::string port = "/dev/cart_485_us_front";
  uint32_t baudrate = 9600;
  uint8_t slave_id = 1;
  int timeout_ms = 500;       // A05 读 4 探头响应可达 400ms，留余量
  int retries = 1;
  int retry_delay_ms = 60;
  int frame_interval_ms = 20;
};

class ModbusMaster {
 public:
  explicit ModbusMaster(ModbusMasterConfig config);
  ~ModbusMaster();

  ModbusMaster(const ModbusMaster&) = delete;
  ModbusMaster& operator=(const ModbusMaster&) = delete;

  bool open(std::string* err = nullptr);
  void close();
  bool is_open() const { return fd_ >= 0; }

  // 读保持寄存器，返回寄存器值列表（高字节在前）
  bool read_holding(uint16_t addr, uint16_t count,
                    std::vector<uint16_t>& out, std::string& err);

 private:
  bool transaction(const std::vector<uint8_t>& req, uint8_t expected_fc,
                   uint8_t expected_read_count, std::vector<uint16_t>& out,
                   std::string& err);

  ModbusMasterConfig cfg_;
  int fd_ = -1;
  int64_t last_tx_ms_ = 0;
};

}  // namespace driver_ultrasonic

#endif  // DRIVER_ULTRASONIC_MODBUS_HPP_
