// =============================================================================
// uhf_sdk_reader.cpp — 厂家 libUHFReader.so RAII 封装实现
// =============================================================================
#include "driver_rfid/core/uhf_sdk_reader.hpp"

#include <arpa/inet.h>
#include <fcntl.h>
#include <netdb.h>
#include <poll.h>
#include <sys/socket.h>
#include <sys/types.h>
#include <unistd.h>

#include <cerrno>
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

std::string UhfSdkReader::active_target() const {
  std::ostringstream os;
  if (active_transport_ == RfidTransport::Tcp) {
    os << "tcp://" << cfg_.tcp_host << ":" << cfg_.tcp_port;
  } else {
    os << "serial:" << cfg_.device << "@" << cfg_.baudrate;
  }
  return os.str();
}

bool UhfSdkReader::open(std::string * error) {
  if (handle_ >= 0) return true;

  switch (cfg_.transport) {
    case RfidTransport::Serial:
      return open_serial(error);
    case RfidTransport::Tcp:
      return open_tcp(error);
    case RfidTransport::Auto: {
      // 现场策略：网口通道优先（布线/稳定性更好）；TCP 不可达或厂家库打开失败时，
      // 同一次 open() 内立即回退 USB 串口，保证 worker 的 5s 重试周期内可自愈。
      std::string tcp_error;
      if (open_tcp(&tcp_error)) return true;

      std::string serial_error;
      if (open_serial(&serial_error)) return true;

      if (error) {
        *error = "auto open failed; tcp=[" + tcp_error + "] serial=[" +
                 serial_error + "]";
      }
      return false;
    }
  }
  if (error) *error = "unknown transport";
  return false;
}

bool UhfSdkReader::open_serial(std::string * error) {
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
  active_transport_ = RfidTransport::Serial;
  apply_post_open_setup();
  return true;
}

bool UhfSdkReader::tcp_precheck(std::string * error) const {
  if (cfg_.tcp_port <= 0 || cfg_.tcp_port > 65535) {
    if (error) *error = "invalid tcp_port: " + std::to_string(cfg_.tcp_port);
    return false;
  }

  struct addrinfo hints;
  std::memset(&hints, 0, sizeof(hints));
  hints.ai_family = AF_UNSPEC;
  hints.ai_socktype = SOCK_STREAM;

  const std::string port_text = std::to_string(cfg_.tcp_port);
  struct addrinfo * results = nullptr;
  const int gai_ret = getaddrinfo(cfg_.tcp_host.c_str(), port_text.c_str(),
                                  &hints, &results);
  if (gai_ret != 0) {
    if (error) {
      *error = "resolve " + cfg_.tcp_host + ":" + port_text +
               " failed: " + gai_strerror(gai_ret);
    }
    return false;
  }

  bool reachable = false;
  std::string last_error;
  for (struct addrinfo * ai = results; ai != nullptr && !reachable;
       ai = ai->ai_next) {
    int fd = ::socket(ai->ai_family,
                      SOCK_STREAM | SOCK_NONBLOCK | SOCK_CLOEXEC,
                      ai->ai_protocol);
    if (fd < 0) {
      last_error = std::string("socket: ") + std::strerror(errno);
      continue;
    }

    const int cr = ::connect(fd, ai->ai_addr, ai->ai_addrlen);
    if (cr == 0) {
      reachable = true;
      // 主动发 FIN，避免探活连接在读写器侧残留会话，影响随后 OpenNetPort 的正式连接
      ::shutdown(fd, SHUT_RDWR);
      ::close(fd);
      break;
    }

    if (errno == EINPROGRESS) {
      struct pollfd pfd;
      pfd.fd = fd;
      pfd.events = POLLOUT;
      pfd.revents = 0;
      const int pr = ::poll(&pfd, 1, cfg_.tcp_connect_timeout_ms);
      if (pr > 0 && (pfd.revents & POLLOUT)) {
        int socket_error = 0;
        socklen_t opt_len = sizeof(socket_error);
        if (::getsockopt(fd, SOL_SOCKET, SO_ERROR, &socket_error, &opt_len) == 0 &&
            socket_error == 0) {
          reachable = true;
        } else {
          last_error = std::string("connect: ") + std::strerror(socket_error);
        }
      } else if (pr == 0) {
        last_error = "connect timeout after " +
                     std::to_string(cfg_.tcp_connect_timeout_ms) + "ms";
      } else {
        last_error = std::string("poll: ") + std::strerror(errno);
      }
    } else {
      last_error = std::string("connect: ") + std::strerror(errno);
    }
    ::close(fd);
  }

  freeaddrinfo(results);
  if (!reachable && error) *error = last_error;
  return reachable;
}

bool UhfSdkReader::open_tcp(std::string * error) {
  if (cfg_.tcp_host.empty()) {
    if (error) *error = "tcp_host is empty";
    return false;
  }

  // 快速失败：先自行探活，避免设备离线时阻塞在厂家库的连接实现里。
  if (cfg_.tcp_connect_timeout_ms > 0) {
    std::string precheck_error;
    if (!tcp_precheck(&precheck_error)) {
      last_ret_ = -1;
      if (error) {
        *error = "tcp precheck " + cfg_.tcp_host + ":" +
                 std::to_string(cfg_.tcp_port) + " failed: " + precheck_error;
      }
      return false;
    }
  }

  // 厂家签名为 char*（非 const），准备可写、以 '\0' 结尾的缓冲。
  std::vector<char> host(cfg_.tcp_host.begin(), cfg_.tcp_host.end());
  host.push_back('\0');

  address_ = cfg_.tcp_address;
  int frame_handle = -1;
  // 手册 §3.1.5：int OpenNetPort(int Port, char* IPaddr,
  //                             unsigned char* ComAdr, int* Frmhandle)
  const int ret = OpenNetPort(cfg_.tcp_port, host.data(), &address_,
                              &frame_handle);
  last_ret_ = ret;

  if (ret != 0 || frame_handle < 0) {
    handle_ = -1;
    if (error) {
      *error = "OpenNetPort(" + cfg_.tcp_host + "," +
               std::to_string(cfg_.tcp_port) + ") failed ret=" +
               hex_code(ret) + " (" + sdk_error_text(ret) + ")";
    }
    return false;
  }

  handle_ = frame_handle;
  active_transport_ = RfidTransport::Tcp;
  apply_post_open_setup();
  return true;
}

void UhfSdkReader::apply_post_open_setup() {
  // 手册 §3.7.18：单天线场景默认关闭盘存天线检测，避免 0xF8 误报中止整轮盘点。
  // 该命令失败不影响连接与基础盘点能力，仅记录、不使 open 失败。
  std::string ant_err;
  if (!set_antenna_check(cfg_.antenna_check, &ant_err)) {
    last_ant_check_error_ = ant_err;
  }
}

void UhfSdkReader::close() {
  if (handle_ >= 0) {
    // 网络句柄与串口句柄必须走各自的关闭 API（厂家手册 §3.1.3/§3.1.6）。
    if (active_transport_ == RfidTransport::Tcp) {
      CloseNetPort(handle_);
    } else {
      CloseSpecComPort(handle_);
    }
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
