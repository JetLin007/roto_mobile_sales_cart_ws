// =============================================================================
// rfid_types.hpp — RFID 盘点纯逻辑类型与算法（不依赖 rclcpp / 厂家 SDK）
// -----------------------------------------------------------------------------
// 对应：协议 v1.3 §2.2.14 rfid/inventory
//   - EPCList 二进制解析（厂家 libUHFReader V1.5 手册 §3.3.8 Inventory_G2）
//   - baseline/current 集合 diff（TAKEN / ADDED）
//   - 授权清单核验判定（MATCH / PARTIAL_MATCH / MISMATCH，仅辅助、不触发退款）
// 本头文件是 driver_rfid 包唯一的算法单一来源，node 层只做 ROS 适配。
// =============================================================================
#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace driver_rfid::core {

// 一次盘存读到的单标签
struct TagReading {
  std::string epc;  // 大写 HEX，如 "E2000017221101462190ABCD"
  int rssi = 0;     // 厂家原始单字节值（0~255），与 Python 参考实现保持一致
};

// 一次 Inventory_G2 调用的结果
struct InventoryScan {
  bool ok = false;       // 通讯是否正常（0x00/0x01/0x02/0xFB 均视为正常，空场合法）
  int sdk_ret = 0;       // 厂家原始返回码（见手册附录1）
  std::string error;     // ok=false 时的可读描述
  std::vector<TagReading> tags;
};

// diff 状态，数值与 robot_msgs/RfidDiff.msg 的 STATUS_* 对齐
enum class DiffStatus : uint8_t {
  Taken = 0,  // baseline 有、current 无 → 被取走
  Added = 1,  // current 有、baseline 无 → 新增/混入/放回未登记标签
};

struct TagDiff {
  std::string epc;
  DiffStatus status = DiffStatus::Taken;
};

// 核验结果，数值与 robot_msgs/RfidInventory.msg 的 VR_* 对齐
enum class Verification : uint8_t {
  Match = 0,
  PartialMatch = 1,
  Mismatch = 2,
};

// EPC 归一化：去空白/冒号/0x 前缀并转大写（订单 authorized_rfid_list 与
// 读写器上报可能存在 "e200 0017" / "E200:0017" 等书写差异）
std::string normalize_epc(std::string raw);

// 字节缓冲 → 大写连续 HEX
std::string bytes_to_hex_upper(const unsigned char * data, int len);

// 解析 Inventory_G2 的 pEPCList 输出缓冲。
// 手册格式：若干段 [EPC/TID长度(1B)][EPC/TID(NB)][RSSI(1B)] 顺序排列；
// 长度字节 bit6=1 时 RSSI 后再附加 7 字节相位/频点信息（起始相位2+结束相位2+频点3）。
// 同一 EPC 重复上报只保留首次（Session 配置可能导致同标签多次返回）。
// data/total_len：SDK 缓冲与 Totallen；card_num：CardNum 段数上限。
std::vector<TagReading> parse_epc_list(const unsigned char * data, int total_len,
                                       int card_num);

// TagReading 列表 → 归一化、去重、排序的 EPC 集合
std::vector<std::string> to_epc_set(const std::vector<TagReading> & tags);

// 集合差异（入参无需预先排序，内部按集合处理）：
//   baseline - current = TAKEN；current - baseline = ADDED；输出按 epc 排序
std::vector<TagDiff> diff_sets(const std::vector<std::string> & baseline,
                               const std::vector<std::string> & current);

// 对照订单 authorized_rfid_list 的保守核验（协议 §4.7：RFID 结果仅辅助判定，
// 不虚报识别、不单独触发退款）：
//   - authorized 为空（云端未下发清单）→ MATCH，客观 diff 交给云端裁决
//   - current 相对 baseline 出现任何新增标签 → MISMATCH（混入/异常放回）
//   - 授权且开门前在场的标签全部被取走、且未多拿 → MATCH
//   - 部分取走/少拿 → PARTIAL_MATCH
//   - 取走了非授权的 baseline 标签 → MISMATCH
Verification judge_verification(const std::vector<std::string> & baseline,
                                const std::vector<std::string> & final_current,
                                const std::vector<std::string> & authorized);

const char * verification_name(Verification v);

// 厂家返回码 → 可读描述（手册附录1 常用码）
const char * sdk_error_text(int ret);

// 波特率 → 厂家 OpenComPort 的 baud 编码（手册 §3.1.2）：
// 0=9600 1=19200 2=38400 5=57600 6=115200 7=921600；不支持的值返回 -1
int baud_to_code(int baud);

// 读写器物理传输通道：
//   Serial = 厂家 OpenComPort（USB 转 RS232，/dev/ttyUSB10）
//   Tcp    = 厂家 OpenNetPort（读写器网口，手册 §3.1.5，默认 192.168.2.190:6000）
//   Auto   = 启动/重连时按固定优先级尝试（当前 TCP 优先，失败回退串口）
enum class RfidTransport : uint8_t {
  Auto = 0,
  Serial = 1,
  Tcp = 2,
};

// 字符串 → 传输枚举（大小写/空白不敏感）。合法值：auto/serial/tcp（兼容 uart/network）。
// 无法识别时返回 false，由调用方决定告警与回退（不静默改写用户配置）。
bool transport_from_string(const std::string & value, RfidTransport * out);
const char * transport_name(RfidTransport transport);

}  // namespace driver_rfid::core
