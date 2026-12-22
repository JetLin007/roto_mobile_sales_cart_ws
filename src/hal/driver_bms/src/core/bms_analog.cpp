#include "driver_bms/core/bms_analog.hpp"

#include <algorithm>
#include <cmath>

namespace driver_bms {
namespace bms {

namespace {

// 大端安全读取：越界返回 false（对应 Python 各字段的 `off + 2 <= len` 保护）
bool rd_u16(const pylon::Bytes & b, std::size_t off, uint16_t & out) {
  if (off + 2 > b.size()) return false;
  out = static_cast<uint16_t>((static_cast<uint16_t>(b[off]) << 8) | b[off + 1]);
  return true;
}

bool rd_i16(const pylon::Bytes & b, std::size_t off, int16_t & out) {
  uint16_t u = 0;
  if (!rd_u16(b, off, u)) return false;
  out = static_cast<int16_t>(u);  // 实现定义转换在 GCC/目标平台为补码
  return true;
}

// 与 bms_module.py _score() 完全一致：用 SOC/总电压/串数/长度匹配度判断
// DATAFLAG 后是否存在 1 字节 COMMAND GROUP 回显。
int score_header(const pylon::Bytes & b, int hx) {
  if (b.size() < 7) return -100;
  int score = 0;

  uint16_t soc = 0;
  if (rd_u16(b, static_cast<std::size_t>(1 + hx), soc) && soc > 0 && soc < 10000) {
    score += 10;
  } else {
    score -= 5;
  }

  uint16_t volt = 0;
  if (rd_u16(b, static_cast<std::size_t>(3 + hx), volt) && volt > 2000 && volt < 15000) {
    score += 10;
  } else {
    score -= 5;
  }

  int m = -1;
  const std::size_t m_off = static_cast<std::size_t>(5 + hx);
  if (m_off < b.size()) m = b[m_off];
  if (m >= 1 && m <= 64) {
    score += 10;
  } else {
    score -= 10;
  }

  if (m >= 1 && static_cast<int>(b.size()) >= 5 + hx + m * 2 + 20) {
    score += 5;
  }
  return score;
}

struct BitAlarmDef {
  uint16_t mask;
  const char * code;
  const char * message;
  AlarmGrade grade;
};

// voltage_state 解码（key 名与 Python _decode_voltage_state 对齐）
const BitAlarmDef kVoltageAlarms[] = {
    {0x0001, "BMS_VOLT_CELL_OVP", "电芯过压保护", AlarmGrade::kCritical},
    {0x0002, "BMS_VOLT_CELL_UVP", "电芯欠压保护", AlarmGrade::kCritical},
    {0x0004, "BMS_VOLT_PACK_OVP", "电池组过压保护", AlarmGrade::kCritical},
    {0x0008, "BMS_VOLT_PACK_UVP", "电池组欠压保护", AlarmGrade::kCritical},
    {0x0010, "BMS_VOLT_CELL_OV_ALARM", "电芯过压告警", AlarmGrade::kWarning},
    {0x0020, "BMS_VOLT_CELL_UV_ALARM", "电芯欠压告警", AlarmGrade::kWarning},
    {0x0040, "BMS_VOLT_PACK_OV_ALARM", "电池组过压告警", AlarmGrade::kWarning},
    {0x0080, "BMS_VOLT_PACK_UV_ALARM", "电池组欠压告警", AlarmGrade::kWarning},
    {0x0100, "BMS_VOLT_IMBALANCE", "电芯不均衡告警", AlarmGrade::kWarning},
    {0x0800, "BMS_VOLT_TEMP_DIFF", "温差过大告警", AlarmGrade::kWarning},
    {0x1000, "BMS_VOLT_CELL_FAULT", "电芯故障", AlarmGrade::kCritical},
    {0x2000, "BMS_VOLT_FUSE_BLOWN", "保险丝熔断", AlarmGrade::kCritical},
};

// current_state 解码（只取保护/告警位；充放电方向位与倍率位不是告警）
const BitAlarmDef kCurrentAlarms[] = {
    {0x0004, "BMS_CUR_CHARGE_OC_PROT", "充电过流保护", AlarmGrade::kCritical},
    {0x0008, "BMS_CUR_SHORT_CIRCUIT_PROT", "短路保护", AlarmGrade::kCritical},
    {0x0010, "BMS_CUR_DISCHARGE_OC1_PROT", "放电过流1保护", AlarmGrade::kCritical},
    {0x0020, "BMS_CUR_DISCHARGE_OC2_PROT", "放电过流2保护", AlarmGrade::kCritical},
    {0x0040, "BMS_CUR_CHARGE_OC_ALARM", "充电过流告警", AlarmGrade::kWarning},
    {0x0080, "BMS_CUR_DISCHARGE_OC_ALARM", "放电过流告警", AlarmGrade::kWarning},
};

// alarm_state 解码（文案严格照 Python _decode_alarm_state）
const BitAlarmDef kSystemAlarms[] = {
    {0x0002, "BMS_SYS_CHARGE_FET_FAULT", "充电FET损坏", AlarmGrade::kCritical},
    {0x0004, "BMS_SYS_SD_CARD_FAULT", "外部SD卡失效", AlarmGrade::kWarning},
    {0x0008, "BMS_SYS_SPI_FAULT", "SPI通信失效", AlarmGrade::kCritical},
    {0x0010, "BMS_SYS_EEPROM_FAULT", "EEPROM失效", AlarmGrade::kCritical},
    {0x0020, "BMS_SYS_LED_ALARM", "LED报警", AlarmGrade::kInfo},
    {0x0040, "BMS_SYS_BUZZER_ALARM", "Buzzer报警", AlarmGrade::kInfo},
    {0x0080, "BMS_SYS_LOW_SOC", "低电量报警", AlarmGrade::kWarning},
    {0x0100, "BMS_SYS_MOS_OVERTEMP_PROT", "MOS高温保护", AlarmGrade::kCritical},
    {0x0200, "BMS_SYS_HEATER_FAULT", "加热膜故障", AlarmGrade::kWarning},
    {0x0400, "BMS_SYS_CURRENT_LIMIT_FAULT", "限流板故障", AlarmGrade::kWarning},
    {0x0800, "BMS_SYS_SAMPLE_FAULT", "采样故障", AlarmGrade::kCritical},
    {0x1000, "BMS_SYS_CELL_FAULT", "电芯故障(报警位)", AlarmGrade::kCritical},
    {0x2000, "BMS_SYS_NTC_FAULT", "NTC故障", AlarmGrade::kCritical},
    {0x4000, "BMS_SYS_CHARGE_MOS_FAULT", "充电MOS故障", AlarmGrade::kCritical},
    {0x8000, "BMS_SYS_DISCHARGE_MOS_FAULT", "放电MOS故障", AlarmGrade::kCritical},
};

void append_set_bits(uint16_t state, const BitAlarmDef * defs, std::size_t n,
                     std::vector<DecodedAlarm> & out) {
  for (std::size_t i = 0; i < n; ++i) {
    if ((state & defs[i].mask) != 0) {
      out.push_back({defs[i].code, defs[i].message, defs[i].grade});
    }
  }
}

}  // namespace

std::optional<float> BmsAnalogData::max_temperature() const {
  std::optional<float> best;
  auto consider = [&](const std::optional<float> & v) {
    if (v.has_value() && (!best.has_value() || *v > *best)) best = v;
  };
  consider(env_temp);
  consider(pack_temp);
  consider(pcba_temp);
  for (float t : cell_temperatures) {
    if (!best.has_value() || t > *best) best = t;
  }
  return best;
}

BmsAnalogData parse_analog_info(const pylon::Bytes & info_raw) {
  BmsAnalogData d;
  // 与 bms_module.py parse_analog_info() 开头一致：不足 7 字节连
  // SOC(2)+总压(2)+m(1) 头部都容纳不下，直接返回默认结构（header_extra=0）。
  if (info_raw.size() < 7) return d;

  d.dataflag = info_raw[0];

  // ---- header_extra 自动探测：平局时按真实固件优先（hx=1），与 Python >= 一致 ----
  const int s0 = score_header(info_raw, 0);
  const int s1 = score_header(info_raw, 1);
  const int hx = (s1 >= s0) ? 1 : 0;
  d.header_extra = hx;

  // ---- 1. SOC（uint16 BE /100）----
  uint16_t u16 = 0;
  if (rd_u16(info_raw, static_cast<std::size_t>(1 + hx), u16)) {
    d.soc = u16 * 0.01f;
  }

  // ---- 2. 总电压（uint16 BE /100）----
  if (rd_u16(info_raw, static_cast<std::size_t>(3 + hx), u16)) {
    d.module_voltage = u16 * 0.01f;
  }

  // ---- 3. 单体串数 m ----
  const std::size_t m_off = static_cast<std::size_t>(5 + hx);
  int m = 0;
  if (m_off < info_raw.size()) {
    m = info_raw[m_off];
    d.cell_count = static_cast<uint8_t>(m);
  }

  // ---- 4. 单体电压（int16 BE /1000 V）----
  const std::size_t cell_start = static_cast<std::size_t>(6 + hx);
  for (int i = 0; i < m; ++i) {
    int16_t sv = 0;
    if (!rd_i16(info_raw, cell_start + static_cast<std::size_t>(i) * 2, sv)) break;
    d.cell_voltages.push_back(sv * 0.001f);
  }

  // ---- 5. 温度区 ----
  const std::size_t temp_base = cell_start + static_cast<std::size_t>(m) * 2;

  int16_t s16 = 0;
  if (rd_i16(info_raw, temp_base, s16)) d.env_temp = s16 * 0.1f;
  if (rd_i16(info_raw, temp_base + 2, s16)) d.pack_temp = s16 * 0.1f;
  if (rd_i16(info_raw, temp_base + 4, s16)) d.pcba_temp = s16 * 0.1f;

  const std::size_t n_off = temp_base + 6;
  int n = 0;
  if (n_off < info_raw.size()) {
    n = info_raw[n_off];
    d.temp_probe_count = static_cast<uint8_t>(n);
  }
  for (int i = 0; i < n; ++i) {
    int16_t tv = 0;
    if (!rd_i16(info_raw, n_off + 1 + static_cast<std::size_t>(i) * 2, tv)) break;
    d.cell_temperatures.push_back(tv * 0.1f);
  }

  // ---- 6. 模拟量区 ----
  const std::size_t analog_base = n_off + 1 + static_cast<std::size_t>(n) * 2;

  if (rd_i16(info_raw, analog_base, s16)) d.module_current = s16 * 0.01f;
  if (rd_u16(info_raw, analog_base + 2, u16)) d.internal_resistance = u16;
  if (rd_u16(info_raw, analog_base + 4, u16)) d.soh = u16;

  const std::size_t p_off = analog_base + 6;
  int p = 0;
  if (p_off < info_raw.size()) p = info_raw[p_off];

  const std::size_t cap_base = p_off + 1 + static_cast<std::size_t>(p) * 2;
  if (rd_u16(info_raw, cap_base, u16)) d.full_charge_capacity_ah = u16 * 0.01f;
  if (rd_u16(info_raw, cap_base + 2, u16)) d.remaining_capacity_ah = u16 * 0.01f;
  if (rd_u16(info_raw, cap_base + 4, u16)) d.cycle_count = u16;

  // ---- 7. bitfield 状态区 ----
  const std::size_t state_base = cap_base + 6;
  if (rd_u16(info_raw, state_base, u16)) d.voltage_state = u16;
  if (rd_u16(info_raw, state_base + 2, u16)) d.current_state = u16;
  if (rd_u16(info_raw, state_base + 4, u16)) d.temperature_state = u16;
  if (rd_u16(info_raw, state_base + 6, u16)) d.alarm_state = u16;
  if (rd_u16(info_raw, state_base + 8, u16)) d.fet_state = u16;

  return d;
}

bool low_soc_threshold_active(float soc_percent,
                              const LowSocThresholdPolicy & policy,
                              bool already_active) {
  if (!std::isfinite(soc_percent) ||
      !std::isfinite(policy.activate_percent) ||
      !std::isfinite(policy.clear_hysteresis_percent) ||
      policy.activate_percent <= 0.0f || policy.activate_percent > 100.0f) {
    return false;
  }

  const float hysteresis = std::max(0.0f, policy.clear_hysteresis_percent);
  const float clear_at = std::min(100.0f, policy.activate_percent + hysteresis);
  return already_active ? (soc_percent < clear_at)
                        : (soc_percent <= policy.activate_percent);
}

void append_synthetic_low_soc_alarm(std::vector<DecodedAlarm> * alarms,
                                    const BmsAnalogData & data,
                                    const LowSocThresholdPolicy & policy,
                                    bool already_active) {
  if (alarms == nullptr || !data.soc.has_value()) return;

  const bool already_has_code =
      std::any_of(alarms->begin(), alarms->end(),
                  [](const DecodedAlarm & alarm) {
                    return alarm.code == kLowSocAlarmCode;
                  });
  if (already_has_code) return;

  if (!low_soc_threshold_active(*data.soc, policy, already_active)) return;

  const int rounded_soc =
      std::clamp(static_cast<int>(std::lround(*data.soc)), 0, 100);
  alarms->push_back(DecodedAlarm{
      kLowSocAlarmCode,
      "低电量报警: SOC=" + std::to_string(rounded_soc) + "%",
      AlarmGrade::kWarning,
  });
}

std::vector<DecodedAlarm> decode_active_alarms(const BmsAnalogData & d) {
  std::vector<DecodedAlarm> out;
  append_set_bits(d.voltage_state, kVoltageAlarms,
                  sizeof(kVoltageAlarms) / sizeof(kVoltageAlarms[0]), out);
  append_set_bits(d.current_state, kCurrentAlarms,
                  sizeof(kCurrentAlarms) / sizeof(kCurrentAlarms[0]), out);
  append_set_bits(d.alarm_state, kSystemAlarms,
                  sizeof(kSystemAlarms) / sizeof(kSystemAlarms[0]), out);
  return out;
}

}  // namespace bms
}  // namespace driver_bms
