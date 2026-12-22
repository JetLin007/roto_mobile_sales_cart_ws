#ifndef DRIVER_BMS_CORE_PYLON_CODEC_HPP_
#define DRIVER_BMS_CORE_PYLON_CODEC_HPP_

// ============================================================================
// pylon_codec — PYLON 派能 BMS V1.0.10 帧编解码（纯 C++，不依赖 rclcpp/串口）
// ----------------------------------------------------------------------------
// 帧结构（除 SOI/EOI 外全部为 HEX-ASCII）：
//   [SOI 0x3E][VER 2][ADR 2][CID1 2][CID2 2][LENGTH 4][INFO N*2][CHKSUM 4][EOI 0x0D]
//
// 两级校验：
//   LCHKSUM —— LENGTH 高 4bit；低 12bit LENID 拆 3 个 nibble 求和 mod16 取反 +1
//   CHKSUM  —— VER..INFO 所有 ASCII 字节累加 mod65536 取反 +1（帧尾 4 HEX 字符）
//
// 本文件与 PC 端 Python 参考实现 pylon_bms/checksum.py + pylon_client.py 逐函数对齐，
// 单测使用 Python 权威实现生成的字节金标准。
// ============================================================================

#include <cstdint>
#include <stdexcept>
#include <string>
#include <vector>

namespace driver_bms {
namespace pylon {

using Bytes = std::vector<uint8_t>;

// ---- 帧定界 / 版本 / 标识 ----
constexpr uint8_t kSoi = 0x3E;           // '>' 帧起始
constexpr uint8_t kEoi = 0x0D;           // CR 帧结束
constexpr uint8_t kDefaultVer = 0x22;    // V2.2 / V3.x 统一版本号
constexpr uint8_t kCid1Battery = 0x4A;  // 磷酸铁锂 BMS

// ---- CID2 命令码 ----
constexpr uint8_t kCid2AnalogFloat = 0x41;
constexpr uint8_t kCid2AnalogFixed = 0x42;  // 定点数遥测（本驱动主用）
constexpr uint8_t kCid2Alarm = 0x44;          // 旧版独立告警
constexpr uint8_t kCid2ProtocolVersion = 0x4F;
constexpr uint8_t kCid2DeviceAddress = 0x50;
constexpr uint8_t kCid2Manufacturer = 0x51;
constexpr uint8_t kCid2ChargeDischarge = 0x92;
constexpr uint8_t kCid2Sn = 0x93;
constexpr uint8_t kCid2SetChargeDischarge = 0x94;
constexpr uint8_t kCid2TurnOff = 0x95;
constexpr uint8_t kCid2Firmware = 0x96;

// ---- 响应 RTN 码（SM→SU 方向帧的 CID2 位置承载 RTN）----
constexpr uint8_t kRtnOk = 0x00;
constexpr uint8_t kRtnVerErr = 0x01;
constexpr uint8_t kRtnChksumErr = 0x02;
constexpr uint8_t kRtnLchksumErr = 0x03;
constexpr uint8_t kRtnCid2Invalid = 0x04;
constexpr uint8_t kRtnCmdFormatErr = 0x05;
constexpr uint8_t kRtnInfoInvalid = 0x06;
constexpr uint8_t kRtnAdrErr = 0x90;
constexpr uint8_t kRtnCommErr = 0x91;

// 协议/解析异常（串口超时由 pylon_master 单独表达）
class PylonError : public std::runtime_error {
 public:
  explicit PylonError(const std::string & msg) : std::runtime_error(msg) {}
};

// ---- HEX-ASCII 编解码 ----
// 二进制 → 大写 HEX-ASCII，如 {0x46,0x42} → "4642"
std::string hex_encode(const uint8_t * data, std::size_t len);
std::string hex_encode(const Bytes & data);
// HEX-ASCII → 二进制；奇数长度/非法字符抛 PylonError
Bytes hex_decode(const std::string & ascii);
Bytes hex_decode(const Bytes & ascii);

// ---- LENGTH / LCHKSUM ----
// LENID(0~4095) 三个 nibble 求和 mod16 取反加 1，返回 4bit LCHKSUM
uint8_t lchksum(uint16_t lenid);
// 组装 16bit LENGTH：高 4bit=LCHKSUM，低 12bit=LENID
uint16_t make_length(uint16_t lenid);
// 校验 LENGTH 字段高 4bit 是否等于低 12bit 对应的 LCHKSUM
bool verify_length(uint16_t length);

// ---- CHKSUM ----
// 对一段字节做 mod65536 取反加 1（即 PYLON 帧校验）
uint16_t checksum_neg_mod65536(const Bytes & data);
// 完整帧：累加区间为 [1, size-5)（剔除 SOI、CHKSUM 4B、EOI）
uint16_t frame_checksum(const Bytes & frame);

// ---- 帧组装 / 解析 ----
// 组装可直接写串口的完整帧（含 SOI/EOI）。info 为原始二进制（内部做 HEX 编码）。
Bytes build_frame(uint8_t ver, uint8_t adr, uint8_t cid1, uint8_t cid2,
                  const Bytes & info = {});

struct ParsedFrame {
  uint8_t ver = 0;
  uint8_t adr = 0;
  uint8_t cid1 = 0;
  uint8_t cid2 = 0;  // 响应帧中即 RTN
  uint16_t length = 0;
  bool lchksum_ok = false;
  bool chksum_ok = false;
  Bytes info_ascii;
  Bytes info_raw;
  Bytes raw;

  uint8_t rtn() const { return cid2; }
};

// 解析完整帧（必须含 SOI/EOI）；帧头损坏/HEX 非法抛 PylonError。
// INFO 区 HEX 解码失败时 info_raw 置空，由调用方结合 chksum_ok 决定。
ParsedFrame parse_frame(const Bytes & raw);

// RTN 码中文/英文描述（日志用）
const char * rtn_description(uint8_t rtn);

}  // namespace pylon
}  // namespace driver_bms

#endif  // DRIVER_BMS_CORE_PYLON_CODEC_HPP_
