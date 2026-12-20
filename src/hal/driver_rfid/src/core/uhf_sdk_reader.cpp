// =============================================================================
// uhf_sdk_reader.cpp — 厂家 libUHFReader.so RAII 封装实现
// =============================================================================
#include "driver_rfid/core/uhf_sdk_reader.hpp"

#include <chrono>
#include <cstring>
#include <sstream>
#include <thread>
#include <vector>

// 厂家头没有 extern "C"，但 .so 导出未修饰 C 符号（nm -D 已验证），
// 必须在 C++ 中以 C 链接包含，否则链接期 undefined reference to mangled name。
extern "C" {
#include "UHFReader.h"
}

namespace driver_rfid::core {

namespace {
// Inventory_G2 正常/可接受返回码（手册 §3.3.8 + 附录1）
bool inventory_ret_ok(int ret, bool has_data) {
  switch (ret) {
    case 0x00:  // 成功
    case 0x01:  // 询查时间结束前返回（有标签）
    case 0x02:  // 询查时间溢出强制退出（可能有部分标签）
    case 0xFB:  // 无电子标签（空场，业务正常）
      return true;
    default:
      // 个别固件版本在非标准返回码下仍回填了缓冲，有数据时保留解析结果，
      // 但交由调用方按 sdk_ret 记录告警。
      return has_data;
  }
}

std::string hex_code(int ret) {
  std::ostringstream os;
  os << "0x" << std::uppercase << std::hex << (ret & 0xFF);
  return os.str();
}

std::string fixed_buffer_string(const unsigned char * buf, size_t cap) {
  if (buf == nullptr || cap == 0) return {};
  size_t len = 0;
  while (len < cap && buf[len] != 0) ++len;
  return std::string(reinterpret_cast<const char *>(buf), len);
}
}  // namespace

UhfSdkReader::UhfSdkReader(Config cfg) : cfg_(std::move(cfg)) {}

UhfSdkReader::~UhfSdkReader() {
  close();
}

bool UhfSdkReader::open(std::string * error) {
  if (handle_ >= 0) return true;

  const int baud_code = baud_to_code(cfg_.baudrate);
  if (baud_code < 0) {
    if (error) *error = "unsupported baudrate: " + std::to_string(cfg_.baudrate);
    return false;
  }

  // 厂家签名为 char*（非 const），准备可写、以 '\0' 结尾的缓冲。
  std::vector<char> port(cfg_.device.begin(), cfg_.device.end());
  port.push_back('\0');

  address_ = cfg_.reader_address;
  int frame_handle = -1;
  const int ret = OpenComPort(port.data(), &address_,
                               static_cast<unsigned char>(baud_code),
                               &frame_handle);
  last_ret_ = ret;

  if (ret != 0 || frame_handle < 0) {
    handle_ = -1;
    if (error) {
      *error = "OpenComPort(" + cfg_.device + "," +
               std::to_string(cfg_.baudrate) + ") failed ret=" +
               hex_code(ret) + " (" + sdk_error_text(ret) + ")";
    }
    return false;
  }

  handle_ = frame_handle;

  // 手册 §3.7.18：单天线场景默认关闭盘存天线检测，避免 0xF8 误报中止整轮盘点。
  // 该命令失败不影响串口与基础盘点能力，仅记录、不使 open 失败。
  std::string ant_err;
  if (!set_antenna_check(cfg_.antenna_check, &ant_err)) {
    // 不向上返回致命错误；保留诊断线索（inventory 仍可尝试）。
    last_ant_check_error_ = ant_err;
  }
  return true;
}

void UhfSdkReader::close() {
  if (handle_ >= 0) {
    CloseSpecComPort(handle_);
    handle_ = -1;
  }
}

InventoryScan UhfSdkReader::inventory() {
  InventoryScan scan;
  if (handle_ < 0) {
    scan.ok = false;
    scan.error = "reader port is not open";
    return scan;
  }

  std::vector<unsigned char> epc_list(static_cast<size_t>(cfg_.epc_buffer_size), 0);
  std::vector<unsigned char> ant(256, 0);
  int total_len = 0;
  int card_num = 0;

  // 严格按 UHFReader.h 的 21 参签名（Linux ARM64 V1.5）。
  const int ret = ::Inventory_G2(
      &address_,
      static_cast<unsigned char>(cfg_.q_value),
      static_cast<unsigned char>(cfg_.session),
      0,            // MaskMem：不使用掩膜
      nullptr,      // MaskAdr
      0,            // MaskLen
      nullptr,      // MaskData
      0,            // MaskFlag
      0,            // AdrTID：不读 TID
      0,            // LenTID
      0,            // TIDFlag=0 读 EPC
      0,            // Target=A
      cfg_.antenna,
      cfg_.scantime_ds,
      1,            // FastFlag=1：显式启用 Target/InAnt/Scantime（手册 §3.2.1），
                    // 否则 InAnt=0x80 单天线与 3s 询查上限不生效，可能轮询空天线口触发 0xF8
      epc_list.data(),
      ant.data(),
      &total_len,
      &card_num,
      handle_);
  last_ret_ = ret;
  scan.sdk_ret = ret;

  if (total_len > 0 && card_num > 0) {
    // 防止厂家回填的长度超过调用缓冲
    const int safe_len = std::min(total_len, cfg_.epc_buffer_size);
    scan.tags = parse_epc_list(epc_list.data(), safe_len, card_num);
  }

  scan.ok = inventory_ret_ok(ret, !scan.tags.empty());
  if (!scan.ok) {
    scan.error = "Inventory_G2 ret=" + hex_code(ret) + " (" +
                 sdk_error_text(ret) + ")";
  }
  return scan;
}

bool UhfSdkReader::reset(std::string * error) {
  if (handle_ < 0) {
    if (error) *error = "reader port is not open";
    return false;
  }
  const int ret = ResetReader(&address_, handle_);
  last_ret_ = ret;
  if (ret != 0) {
    if (error) {
      *error = "ResetReader failed ret=" + hex_code(ret) + " (" +
               sdk_error_text(ret) + ")";
    }
    return false;
  }
  // 厂家手册：复位后等待 ≥300ms 再发下一命令。
  std::this_thread::sleep_for(std::chrono::milliseconds(300));
  return true;
}

bool UhfSdkReader::set_power(uint8_t dbm, std::string * error) {
  if (handle_ < 0) {
    if (error) *error = "reader port is not open";
    return false;
  }
  const int ret = SetRfPower(&address_, dbm, handle_);
  last_ret_ = ret;
  if (ret != 0) {
    if (error) {
      *error = "SetRfPower(" + std::to_string(dbm) + ") failed ret=" +
               hex_code(ret) + " (" + sdk_error_text(ret) + ")";
    }
    return false;
  }
  return true;
}

bool UhfSdkReader::set_antenna_check(bool enabled, std::string * error) {
  if (handle_ < 0) {
    if (error) *error = "set_antenna_check: port not open";
    return false;
  }
  int ret = SetCheckAnt(&address_, enabled ? 0x01 : 0x00, handle_);
  if (ret != 0) {
    if (error) {
      *error = "SetCheckAnt(" + std::string(enabled ? "on" : "off") +
               ") failed ret=" + hex_code(ret) + " (" + sdk_error_text(ret) + ")";
    }
    return false;
  }
  return true;
}

bool UhfSdkReader::read_info(ReaderInfo * out, std::string * error) {
  if (handle_ < 0) {
    if (error) *error = "reader port is not open";
    return false;
  }

  unsigned char version[64] = {0};
  unsigned char reader_type[64] = {0};
  unsigned char protocols[64] = {0};
  unsigned char dmaxfre = 0, dminfre = 0, power_dbm = 0;
  unsigned char scan_time = 0, ant = 0, beep = 0, output_rep = 0, check_ant = 0;

  const int ret = GetReaderInformation(
      &address_, version, reader_type, protocols,
      &dmaxfre, &dminfre, &power_dbm, &scan_time, &ant, &beep,
      &output_rep, &check_ant, handle_);
  last_ret_ = ret;
  if (ret != 0) {
    if (error) {
      *error = "GetReaderInformation failed ret=" + hex_code(ret) +
               " (" + sdk_error_text(ret) + ")";
    }
    return false;
  }

  if (out != nullptr) {
    out->version = fixed_buffer_string(version, sizeof(version));
    out->reader_type = fixed_buffer_string(reader_type, sizeof(reader_type));
    out->protocols = fixed_buffer_string(protocols, sizeof(protocols));
    out->power_dbm = static_cast<int>(power_dbm);
    out->antenna_bitmap = ant;
  }
  return true;
}

}  // namespace driver_rfid::core
