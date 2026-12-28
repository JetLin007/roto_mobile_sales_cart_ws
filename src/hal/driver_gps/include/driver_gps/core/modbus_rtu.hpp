#ifndef DRIVER_GPS_CORE_MODBUS_RTU_HPP_
#define DRIVER_GPS_CORE_MODBUS_RTU_HPP_

// ============================================================================
// Modbus-RTU 最小主站编解码（纯 C++，无 ROS 依赖）
// 与 Python 参考实现 crc.py / modbus_client.py 一致：
//   CRC16 多项式 0xA001，初值 0xFFFF，帧尾低字节在前
//   FC03 读保持寄存器：请求 [slave][0x03][addr_hi][addr_lo][cnt_hi][cnt_lo][crc_lo][crc_hi]
// ============================================================================

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace driver_gps {
namespace core {

constexpr uint8_t FC_READ_HOLDING = 0x03;

uint16_t crc16_modbus(const uint8_t * data, std::size_t len);

// 构建 FC03 读保持寄存器请求帧（含 CRC）
std::vector<uint8_t> build_read_holding_request(uint8_t slave, uint16_t addr,
                                                uint16_t count);

// 解析一帧完整的 FC03 正常响应：
//   [slave][0x03][byte_count][data...][crc_lo][crc_hi]
// 校验从站地址、功能码、字节数、CRC；成功时填充 regs 并返回 true。
bool parse_read_holding_response(const uint8_t * frame, std::size_t len,
                                 uint8_t slave, uint16_t expected_count,
                                 std::vector<uint16_t> & regs,
                                 std::string * err = nullptr);

// 异常响应描述（[slave][fc|0x80][exception_code][crc_lo][crc_hi]）
std::string describe_exception(uint8_t exception_code);

}  // namespace core
}  // namespace driver_gps

#endif  // DRIVER_GPS_CORE_MODBUS_RTU_HPP_
