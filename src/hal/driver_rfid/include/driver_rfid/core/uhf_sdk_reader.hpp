// =============================================================================
// uhf_sdk_reader.hpp — 厂家 libUHFReader.so（ARM64 V1.5）的 RAII C++ 封装
// -----------------------------------------------------------------------------
// 只暴露本工程实际使用的同步 API：
//   OpenComPort / CloseSpecComPort / Inventory_G2 / ResetReader / SetRfPower /
//   GetReaderInformation
// 不依赖 rclcpp，可在 gtest / 硬件探针中独立使用。
//
// ABI 注意：厂家头 UHFReader.h 内的函数声明没有 extern "C"，但 .so 导出的是
// 未修饰的 C 符号（已用 nm -D 验证），因此 uhf_sdk_reader.cpp 必须在
// extern "C" 块内包含 UHFReader.h，否则 C++ 编译出的 mangled 引用无法链接。
// =============================================================================
#pragma once

#include <cstdint>
#include <string>

#include "driver_rfid/core/rfid_types.hpp"

namespace driver_rfid::core {

class UhfSdkReader {
 public:
  struct Config {
    std::string device = "/dev/ttyUSB10";  // RS232 串口（RK3588，CH340 USB 转 RS232）
    // 现场实测（2026-12 RK3588 /dev/ttyUSB10）：该读写器当前固件工作在 115200，
    // 57600 下 OpenComPort 返回 0x30，115200 正常盘存。若确认某台车为 57600，
    // 可用节点参数 baudrate:=57600 或 launch 环境变量 RFID_BAUDRATE=57600 覆盖。
    int baudrate = 115200;
    uint8_t reader_address = 0x00;         // 读写器地址；0xFF 为广播，成功后回填真实地址
    uint8_t antenna = 0x80;                // 单口读写器固定天线1=0x80
    uint8_t q_value = 4;                   // Gen2 Q，标签密集场景可上调
    uint8_t session = 0;                   // Gen2 Session 0
    uint8_t scantime_ds = 30;              // 单轮最大询查 30×100ms=3.0s
    int epc_buffer_size = 4096;            // pEPCList 输出缓冲
    // 是否在盘存过程中开启天线检测（手册 §3.7.18 SetCheckAnt）。
    // 单天线/外接 RS232 场景检测电路易对未连接端口误报 0xF8 并中止整轮盘点
    // （不返回已读标签），故默认关闭；多天线固定口且接线可靠时可开启。
    bool antenna_check = false;
  };

  explicit UhfSdkReader(Config cfg);
  ~UhfSdkReader();

  UhfSdkReader(const UhfSdkReader &) = delete;
  UhfSdkReader & operator=(const UhfSdkReader &) = delete;

  // 打开串口并建立帧句柄。重复调用安全（已打开直接返回 true）。
  bool open(std::string * error = nullptr);
  void close();
  bool is_open() const { return handle_ >= 0; }

  // 同步盘存一轮（阻塞至多 scantime_ds*100ms）。
  // 空场（0xFB）与询查超时但有部分标签（0x02）都返回 ok=true。
  InventoryScan inventory();

  // 复位读写器；成功后厂家建议等待 ≥300ms 再发下一命令。
  bool reset(std::string * error = nullptr);

  // 设置发射功率 dBm（0~33，具体上限以读写器为准）。
  bool set_power(uint8_t dbm, std::string * error = nullptr);

  // 手册 §3.7.18：开关盘存过程中的天线检测（false=0x00 关闭，true=0x01 开启）
  bool set_antenna_check(bool enabled, std::string * error = nullptr);

  // 读读写器信息（版本/型号/功率等），用于启动日志；任一字段可为空。
  struct ReaderInfo {
    std::string version;
    std::string reader_type;
    std::string protocols;
    int power_dbm = -1;
    uint8_t antenna_bitmap = 0;
  };
  bool read_info(ReaderInfo * out, std::string * error = nullptr);

  int last_sdk_return() const { return last_ret_; }
  // open() 内关闭/开启天线检测若失败，此处保留厂家错误描述（空=成功或未调用）
  const std::string & last_antenna_check_error() const { return last_ant_check_error_; }

 private:
  Config cfg_;
  int handle_ = -1;       // 厂家 FrmHandle
  uint8_t address_ = 0;   // OpenComPort 后可能被读写器回填
  int last_ret_ = 0;
  std::string last_ant_check_error_;
};

}  // namespace driver_rfid::core
