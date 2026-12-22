#ifndef DRIVER_BMS_CORE_BMS_ANALOG_HPP_
#define DRIVER_BMS_CORE_BMS_ANALOG_HPP_

// ============================================================================
// bms_analog — 0x42 GET_ANALOG_FIXED 响应 DATAINFO 解析（纯 C++）
// ----------------------------------------------------------------------------
// 严格移植 PC 端已在真实 US3000 固件上验证通过的 bms_module.py
// parse_analog_info()。关键兼容点：真实固件在 DATAFLAG 后可能多 1 字节
// COMMAND GROUP 回显（header_extra=1），解析前用 SOC/电压/串数/长度打分
// 自动探测 hx=0（协议文档）或 hx=1（真实固件）。
//
// 电流方向（与 ROS BatteryStatus.msg 相反，节点层负责取反）：
//   本结构 module_current 正 = 充电，负 = 放电（PYLON 协议口径）。
// ============================================================================

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "driver_bms/core/pylon_codec.hpp"

namespace driver_bms {
namespace bms {

struct BmsAnalogData {
  uint8_t dataflag = 0;
  int header_extra = 0;  // 0=协议文档布局, 1=DATAFLAG 后多 1B 回显

  // 基础模拟量
  std::optional<float> soc;               // %
  std::optional<float> module_voltage;    // V
  std::optional<float> module_current;    // A，正=充电 / 负=放电
  std::optional<uint16_t> soh;            // %
  std::optional<uint16_t> internal_resistance;  // mΩ
  std::optional<float> full_charge_capacity_ah;
  std::optional<float> remaining_capacity_ah;
  std::optional<uint16_t> cycle_count;

  // 单体
  uint8_t cell_count = 0;
  std::vector<float> cell_voltages;  // V

  // 温度（°C）
  std::optional<float> env_temp;
  std::optional<float> pack_temp;
  std::optional<float> pcba_temp;
  uint8_t temp_probe_count = 0;
  std::vector<float> cell_temperatures;

  // bitfield 原始状态字
  uint16_t voltage_state = 0;
  uint16_t current_state = 0;
  uint16_t temperature_state = 0;
  uint16_t alarm_state = 0;
  uint16_t fet_state = 0;

  // 聚合最高温度（env/pack/pcba + 全部探头），无任何温度时返回 nullopt
  std::optional<float> max_temperature() const;
};

// 解析 0x42 DATAINFO（parse_frame().info_raw）。数据截断时对应字段保持 nullopt，
// 不抛异常（与 Python 容错行为一致）。
BmsAnalogData parse_analog_info(const pylon::Bytes & raw);

// 与 robot_msgs/AlarmEvent.msg 的 LEVEL_* 数值保持一致
enum class AlarmGrade : uint8_t {
  kInfo = 0,
  kWarning = 1,
  kCritical = 2,
};

struct DecodedAlarm {
  std::string code;     // 稳定语义码，如 BMS_VOLT_CELL_UVP
  std::string message;  // 中文描述（与 Python 文案一致）
  AlarmGrade grade;
};

// 与 alarm_state bit7 的原生低电量码保持一致；BMS 未置位时节点可用 SOC 阈值合成。
inline constexpr const char * kLowSocAlarmCode = "BMS_SYS_LOW_SOC";

// SOC 阈值合成低电量告警的判定参数。迟滞用于避免 SOC 在阈值附近抖动导致 ACTIVE/CLEARED 风暴。
struct LowSocThresholdPolicy {
  float activate_percent = 10.0f;
  float clear_hysteresis_percent = 2.0f;
};

// 纯阈值判定：未激活时 SOC <= activate_percent 触发；已激活时需回升到
// activate_percent + clear_hysteresis_percent 才清除。非法 SOC/阈值返回 false。
bool low_soc_threshold_active(float soc_percent,
                              const LowSocThresholdPolicy & policy,
                              bool already_active);

// 若 BMS 原生 alarm_state 未给出 BMS_SYS_LOW_SOC，且 SOC 阈值策略命中，则追加一条
// 同码 WARNING。已有同码（含原生位）时不重复追加。
void append_synthetic_low_soc_alarm(std::vector<DecodedAlarm> * alarms,
                                    const BmsAnalogData & data,
                                    const LowSocThresholdPolicy & policy,
                                    bool already_active);

// 解码 voltage_state / current_state / alarm_state 中当前置位的全部告警。
// 信息位（充放电方向、电流倍率、电池状态机）不作为告警返回。
std::vector<DecodedAlarm> decode_active_alarms(const BmsAnalogData & data);

}  // namespace bms
}  // namespace driver_bms

#endif  // DRIVER_BMS_CORE_BMS_ANALOG_HPP_
