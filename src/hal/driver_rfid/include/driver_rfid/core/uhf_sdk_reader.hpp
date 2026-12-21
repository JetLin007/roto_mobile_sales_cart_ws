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
    // 物理通道选择。Auto（默认）启动/重连时 TCP 优先，失败回退串口。
    RfidTransport transport = RfidTransport::Auto;

    // ---- 串口通道（厂家 OpenComPort）----
    std::string device = "/dev/ttyUSB10";  // RS232 串口（RK3588，CH340 USB 转 RS232）
    // 现场实测（2026-12 RK3588 /dev/ttyUSB10）：该读写器当前固件工作在 115200，
    // 57600 下 OpenComPort 返回 0x30，115200 正常盘存。若确认某台车为 57600，
    // 可用节点参数 baudrate:=57600 或 launch 环境变量 RFID_BAUDRATE=57600 覆盖。
    int baudrate = 115200;
    uint8_t reader_address = 0x00;         // 串口读写器地址；0xFF 为广播，成功后回填

    // ---- TCP 网络通道（厂家 OpenNetPort，手册 §3.1.5）----
    // 读写器网口默认参数（手册示例即 192.168.1.190:6000/ComAdr=255）。
    // 2026-12-21 真机：读写器实际接在 RK eth0（100M 口），设备 IP 已改为
    // 192.168.2.190；eth0 由 NetworkManager 配置 192.168.2.200/32 +
    // 192.168.2.190/32 主机路由（never-default），与 eth1 现场网 192.168.2.0/24 隔离。
    std::string tcp_host = "192.168.2.190";
    int tcp_port = 6000;                   // 手册 §3.1.5 固定示例端口
    uint8_t tcp_address = 0xFF;            // 广播地址，OpenNetPort 成功后回填真实地址
    // 调厂家 OpenNetPort 前先用非阻塞 connect 快速探活的超时（毫秒），默认关闭(0)。
    // 2026-12-21 真机实测：该读写器的单连接 TCP-串口桥在被预探连接快速 FIN 后，
    // 紧接的 OpenNetPort 会稳定返回 0x30（连续 6 次复现）；关闭预探后首次即
    // ret=0 并完成 19 标签 FINAL MATCH。厂家库自身在不可达时约 1s 返回 0x30，
    // 不会长时间阻塞 worker，故预探仅作为特殊网络下的可选项保留（>0 启用）。
    int tcp_connect_timeout_ms = 0;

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

  // 按 Config.transport 打开通道并建立帧句柄。重复调用安全（已打开直接返回 true）。
  // Auto 模式 TCP 优先，TCP 失败再尝试串口；两条都失败时 error 含各自原因。
  bool open(std::string * error = nullptr);
  void close();
  bool is_open() const { return handle_ >= 0; }

  // 当前/最近一次实际使用的通道目标描述，如 "tcp://192.168.2.190:6000"
  // 或 "serial:/dev/ttyUSB10@115200"，供启动日志与链路告警定位。
  std::string active_target() const;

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
  // 单通道打开尝试（成功后 active_transport_ 已更新并完成天线检测后置配置）
  bool open_serial(std::string * error);
  bool open_tcp(std::string * error);
  // 非阻塞 connect 探活，避免设备不可达时卡在厂家库内部连接数十秒
  bool tcp_precheck(std::string * error) const;
  // 打开成功后的公共后置配置（天线检测开关；失败仅记录不致命）
  void apply_post_open_setup();

  Config cfg_;
  int handle_ = -1;       // 厂家 FrmHandle
  uint8_t address_ = 0;   // OpenComPort/OpenNetPort 后可能被读写器回填
  RfidTransport active_transport_ = RfidTransport::Serial;
  int last_ret_ = 0;
  std::string last_ant_check_error_;
};

}  // namespace driver_rfid::core
