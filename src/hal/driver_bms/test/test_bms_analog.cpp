// ============================================================================
// test_bms_analog — 0x42 DATAINFO 解析 + header_extra 自动探测 + 告警解码
// 样本偏移与数值均先用 PC 端权威 bms_module.parse_analog_info() 运行核对。
// ============================================================================

#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "driver_bms/core/bms_analog.hpp"
#include "driver_bms/core/pylon_codec.hpp"

using driver_bms::bms::AlarmGrade;
using driver_bms::bms::BmsAnalogData;
using driver_bms::bms::LowSocThresholdPolicy;
using driver_bms::bms::append_synthetic_low_soc_alarm;
using driver_bms::bms::decode_active_alarms;
using driver_bms::bms::low_soc_threshold_active;
using driver_bms::bms::parse_analog_info;
using driver_bms::pylon::build_frame;
using driver_bms::pylon::Bytes;
using driver_bms::pylon::hex_decode;
using driver_bms::pylon::parse_frame;
using driver_bms::pylon::ParsedFrame;

namespace {

// 严格按 bms_module.py 偏移表构造的 42B 标准样本（hx=0）
Bytes standard_info() {
  return Bytes{
      0x01,                    // 0 DATAFLAG
      0x1F, 0x40,              // 1 SOC=8000 -> 80.00%
      0x14, 0x03,              // 3 总电压=5123 -> 51.23V
      0x02,                    // 5 m=2 串
      0x0C, 0xE4, 0x0C, 0xD8,  // 6 单体 3.300V / 3.288V
      0x00, 0xFA,              // 10 环境 25.0°C
      0x01, 0x04,              // 12 电池组 26.0°C
      0x01, 0x2C,              // 14 PCBA 30.0°C
      0x01,                    // 16 温度探头 n=1
      0x00, 0xF6,              // 17 探头温度 24.6°C
      0xFE, 0x0C,              // 19 电流=-500 -> -5.00A（PYLON：负=放电）
      0x04, 0xD2,              // 21 内阻 1234mΩ
      0x00, 0x63,              // 23 SOH=99
      0x00,                    // 25 用户区 p=0
      0x27, 0x10,              // 26 满充容量 100.00Ah
      0x1F, 0x40,              // 28 剩余容量 80.00Ah
      0x00, 0x2A,              // 30 循环 42
      0x00, 0x02,              // 32 voltage_state: bit1 电芯欠压保护
      0x00, 0x00,              // 34 current_state
      0x00, 0x00,              // 36 temperature_state
      0x00, 0x80,              // 38 alarm_state: bit7 低电量报警
      0x00, 0x00,              // 40 fet_state
  };
}

bool has_code(const std::vector<driver_bms::bms::DecodedAlarm> & alarms,
              const std::string & code) {
  for (const auto & a : alarms) {
    if (a.code == code) return true;
  }
  return false;
}

}  // namespace

TEST(BmsAnalog, ParsesStandardLayoutHx0) {
  BmsAnalogData d = parse_analog_info(standard_info());

  EXPECT_EQ(d.header_extra, 0);
  ASSERT_TRUE(d.soc.has_value());
  EXPECT_NEAR(*d.soc, 80.0f, 0.01f);
  ASSERT_TRUE(d.module_voltage.has_value());
  EXPECT_NEAR(*d.module_voltage, 51.23f, 0.001f);
  EXPECT_EQ(d.cell_count, 2);
  ASSERT_EQ(d.cell_voltages.size(), 2u);
  EXPECT_NEAR(d.cell_voltages[0], 3.300f, 0.0001f);
  EXPECT_NEAR(d.cell_voltages[1], 3.288f, 0.0001f);

  EXPECT_NEAR(d.env_temp.value(), 25.0f, 0.01f);
  EXPECT_NEAR(d.pack_temp.value(), 26.0f, 0.01f);
  EXPECT_NEAR(d.pcba_temp.value(), 30.0f, 0.01f);
  EXPECT_EQ(d.temp_probe_count, 1);
  ASSERT_EQ(d.cell_temperatures.size(), 1u);
  EXPECT_NEAR(d.cell_temperatures[0], 24.6f, 0.01f);
  EXPECT_NEAR(d.max_temperature().value(), 30.0f, 0.01f);

  // 电流保持 PYLON 口径（负=放电），节点层再取反给 ROS
  EXPECT_NEAR(d.module_current.value(), -5.0f, 0.001f);
  EXPECT_EQ(d.internal_resistance.value(), 1234);
  EXPECT_EQ(d.soh.value(), 99);
  EXPECT_NEAR(d.full_charge_capacity_ah.value(), 100.0f, 0.01f);
  EXPECT_NEAR(d.remaining_capacity_ah.value(), 80.0f, 0.01f);
  EXPECT_EQ(d.cycle_count.value(), 42);

  EXPECT_EQ(d.voltage_state, 0x0002);
  EXPECT_EQ(d.alarm_state, 0x0080);
}

TEST(BmsAnalog, AutoDetectsHeaderExtraHx1) {
  Bytes info1;
  info1.push_back(0x01);
  info1.push_back(0x46);  // US3000 真实固件多出的 COMMAND GROUP 回显
  const Bytes std_info = standard_info();
  info1.insert(info1.end(), std_info.begin() + 1, std_info.end());

  BmsAnalogData d = parse_analog_info(info1);
  EXPECT_EQ(d.header_extra, 1);
  EXPECT_NEAR(*d.soc, 80.0f, 0.01f);
  EXPECT_NEAR(*d.module_voltage, 51.23f, 0.001f);
  EXPECT_EQ(d.cell_count, 2);
  ASSERT_EQ(d.cell_voltages.size(), 2u);
  EXPECT_NEAR(d.cell_voltages[0], 3.300f, 0.0001f);
  EXPECT_NEAR(d.cell_temperatures[0], 24.6f, 0.01f);
  EXPECT_NEAR(*d.module_current, -5.0f, 0.001f);
  EXPECT_EQ(d.soh.value(), 99);
  EXPECT_EQ(d.cycle_count.value(), 42);
  EXPECT_EQ(d.voltage_state, 0x0002);
  EXPECT_EQ(d.alarm_state, 0x0080);
}

TEST(BmsAnalog, DecodesNativeAlarms) {
  BmsAnalogData d = parse_analog_info(standard_info());
  auto alarms = decode_active_alarms(d);

  EXPECT_TRUE(has_code(alarms, "BMS_VOLT_CELL_UVP"));   // voltage bit1
  EXPECT_TRUE(has_code(alarms, "BMS_SYS_LOW_SOC"));     // alarm bit7
  // 未置位的不应出现
  EXPECT_FALSE(has_code(alarms, "BMS_VOLT_CELL_OVP"));
  EXPECT_FALSE(has_code(alarms, "BMS_CUR_SHORT_CIRCUIT_PROT"));

  // 严重级别：保护位=CRITICAL，低电报警=WARNING
  for (const auto & a : alarms) {
    if (a.code == "BMS_VOLT_CELL_UVP") {
      EXPECT_EQ(a.grade, AlarmGrade::kCritical);
      EXPECT_EQ(a.message, "电芯欠压保护");
    }
    if (a.code == "BMS_SYS_LOW_SOC") {
      EXPECT_EQ(a.grade, AlarmGrade::kWarning);
    }
  }
}

TEST(BmsAnalog, DecodesCurrentProtectionBits) {
  BmsAnalogData d;
  d.current_state = 0x0008 | 0x0010;  // 短路保护 + 放电过流1
  auto alarms = decode_active_alarms(d);
  EXPECT_TRUE(has_code(alarms, "BMS_CUR_SHORT_CIRCUIT_PROT"));
  EXPECT_TRUE(has_code(alarms, "BMS_CUR_DISCHARGE_OC1_PROT"));
  EXPECT_FALSE(has_code(alarms, "BMS_CUR_CHARGE_OC_PROT"));
}

TEST(BmsAnalog, LowSocThresholdUsesHysteresis) {
  constexpr LowSocThresholdPolicy kPolicy{10.0f, 2.0f};

  EXPECT_FALSE(low_soc_threshold_active(10.01f, kPolicy, false));
  EXPECT_TRUE(low_soc_threshold_active(10.0f, kPolicy, false));
  EXPECT_TRUE(low_soc_threshold_active(8.23f, kPolicy, false));

  // 已激活后，SOC 在 [10, 12) 区间保持 ACTIVE，达到 12% 才允许 CLEARED。
  EXPECT_TRUE(low_soc_threshold_active(11.99f, kPolicy, true));
  EXPECT_FALSE(low_soc_threshold_active(12.0f, kPolicy, true));

  EXPECT_FALSE(low_soc_threshold_active(9.0f, LowSocThresholdPolicy{0.0f, 2.0f}, false));
  EXPECT_FALSE(low_soc_threshold_active(std::nanf(""), kPolicy, false));
}

TEST(BmsAnalog, AppendsSyntheticLowSocWithoutDuplicatingNativeCode) {
  constexpr LowSocThresholdPolicy kPolicy{10.0f, 2.0f};

  BmsAnalogData low_without_native_bit;
  low_without_native_bit.soc = 8.23f;
  low_without_native_bit.alarm_state = 0x0023;  // 真机快照：UVP 来自 voltage_state，低 SOC bit7=0
  auto alarms = decode_active_alarms(low_without_native_bit);
  const std::size_t native_count = alarms.size();
  append_synthetic_low_soc_alarm(&alarms, low_without_native_bit, kPolicy, false);

  ASSERT_EQ(alarms.size(), native_count + 1);
  const auto & synthetic = alarms.back();
  EXPECT_EQ(synthetic.code, "BMS_SYS_LOW_SOC");
  EXPECT_EQ(synthetic.grade, AlarmGrade::kWarning);
  EXPECT_NE(synthetic.message.find("SOC=8%"), std::string::npos);

  // 原生 alarm_state.bit7 已给同码时，不重复追加。
  BmsAnalogData native_low_soc;
  native_low_soc.soc = 8.0f;
  native_low_soc.alarm_state = 0x0080;
  auto native_alarms = decode_active_alarms(native_low_soc);
  const std::size_t count_with_native = native_alarms.size();
  append_synthetic_low_soc_alarm(&native_alarms, native_low_soc, kPolicy, false);
  EXPECT_EQ(native_alarms.size(), count_with_native);

  // 高于阈值且未激活时不追加；无 SOC 数据时保持未知，不合成。
  BmsAnalogData high_soc;
  high_soc.soc = 11.0f;
  auto high_alarms = decode_active_alarms(high_soc);
  append_synthetic_low_soc_alarm(&high_alarms, high_soc, kPolicy, false);
  EXPECT_FALSE(has_code(high_alarms, "BMS_SYS_LOW_SOC"));

  BmsAnalogData unknown_soc;
  auto unknown_alarms = decode_active_alarms(unknown_soc);
  append_synthetic_low_soc_alarm(&unknown_alarms, unknown_soc, kPolicy, false);
  EXPECT_FALSE(has_code(unknown_alarms, "BMS_SYS_LOW_SOC"));
}

TEST(BmsAnalog, ToleratesTruncatedAndEmpty) {
  BmsAnalogData empty = parse_analog_info(Bytes{});
  EXPECT_FALSE(empty.soc.has_value());
  EXPECT_FALSE(empty.max_temperature().has_value());
  EXPECT_TRUE(decode_active_alarms(empty).empty());

  // 只有 DATAFLAG + 部分 SOC，与 Python len<7 早退一致：默认结构，不越界
  BmsAnalogData tiny = parse_analog_info(Bytes{0x01, 0x1F});
  EXPECT_EQ(tiny.header_extra, 0);
  EXPECT_EQ(tiny.dataflag, 0);  // len<7 早退，首字节 0x01 未写入
  EXPECT_FALSE(tiny.soc.has_value());
}

TEST(BmsAnalog, EndToEndFrameThenParse) {
  // 完整链路：INFO → build_frame(响应 RTN=0x00) → parse_frame → parse_analog
  const Bytes info = standard_info();
  const Bytes frame = build_frame(0x22, 0x02, 0x4A, 0x00, info);
  ParsedFrame pf = parse_frame(frame);
  ASSERT_TRUE(pf.chksum_ok);
  ASSERT_TRUE(pf.lchksum_ok);
  EXPECT_EQ(pf.rtn(), 0x00);

  BmsAnalogData d = parse_analog_info(pf.info_raw);
  EXPECT_NEAR(*d.soc, 80.0f, 0.01f);
  EXPECT_NEAR(*d.module_voltage, 51.23f, 0.001f);
  EXPECT_EQ(d.cycle_count.value(), 42);
}

// ============================================================================
// 真机金标准（2026-12-22 08:56 于 RK 车机直抓 PYLON 总线，slave=1）：
// 探针打印 rtn=0x00 length=49352(0xC0C8) lchksum_ok=1 chksum_ok=1，INFO=100B
// （下列恰好 200 个 HEX 字符，由探针输出直接落盘校验，勿手工拆分/重排）。
// 派能 US3000 兼容固件，hx=1，16 串 + 4 温度探头；抓取时电池正以 -51.05A 放电，
// 故 current=-51.05、voltage_state=0x0002（电芯欠压保护）、alarm_state=0x0023。
// 同一解析布局当天早些时候已与 PC 权威 Python bms_module 背对背逐字段核对一致。
// ============================================================================
constexpr const char * kRealUs3000InfoHex =
    "00010E561424100C970C9C0C9A0C8E0C8F0C9D0C9B0C8E0C840C9B0C9C0C910C8E0C980C9E0CA80096009100A0040092008F00930093EC0F00000064017AA82D050004000000020000000000230000000000000000000000000000000000000000010000";

TEST(BmsAnalog, RealUs3000GoldenFrameHx1) {
  const Bytes info = hex_decode(kRealUs3000InfoHex);
  ASSERT_EQ(info.size(), 100u);

  BmsAnalogData d = parse_analog_info(info);
  EXPECT_EQ(d.header_extra, 1);
  EXPECT_EQ(d.dataflag, 0);

  ASSERT_TRUE(d.soc.has_value());
  EXPECT_NEAR(*d.soc, 36.70f, 0.005f);
  ASSERT_TRUE(d.module_voltage.has_value());
  EXPECT_NEAR(*d.module_voltage, 51.560f, 0.001f);
  ASSERT_TRUE(d.module_current.has_value());
  EXPECT_NEAR(*d.module_current, -51.050f, 0.001f);  // PYLON：负=放电
  ASSERT_TRUE(d.soh.has_value());
  EXPECT_EQ(*d.soh, 100);
  ASSERT_TRUE(d.internal_resistance.has_value());
  EXPECT_EQ(*d.internal_resistance, 0);
  ASSERT_TRUE(d.full_charge_capacity_ah.has_value());
  EXPECT_NEAR(*d.full_charge_capacity_ah, 115.25f, 0.01f);
  ASSERT_TRUE(d.remaining_capacity_ah.has_value());
  EXPECT_NEAR(*d.remaining_capacity_ah, 0.04f, 0.01f);
  ASSERT_TRUE(d.cycle_count.has_value());
  EXPECT_EQ(*d.cycle_count, 0);

  ASSERT_EQ(d.cell_count, 16);
  ASSERT_EQ(d.cell_voltages.size(), 16u);
  const float kCells[16] = {
      3.223f, 3.228f, 3.226f, 3.214f, 3.215f, 3.229f, 3.227f, 3.214f,
      3.204f, 3.227f, 3.228f, 3.217f, 3.214f, 3.224f, 3.230f, 3.240f};
  for (int i = 0; i < 16; ++i) {
    EXPECT_NEAR(d.cell_voltages[static_cast<size_t>(i)], kCells[i], 0.0005f)
        << "cell index " << i;
  }

  ASSERT_TRUE(d.env_temp.has_value());
  EXPECT_NEAR(*d.env_temp, 15.0f, 0.01f);
  ASSERT_TRUE(d.pack_temp.has_value());
  EXPECT_NEAR(*d.pack_temp, 14.5f, 0.01f);
  ASSERT_TRUE(d.pcba_temp.has_value());
  EXPECT_NEAR(*d.pcba_temp, 16.0f, 0.01f);
  EXPECT_EQ(d.temp_probe_count, 4);
  ASSERT_EQ(d.cell_temperatures.size(), 4u);
  const float kProbes[4] = {14.6f, 14.3f, 14.7f, 14.7f};
  for (int i = 0; i < 4; ++i) {
    EXPECT_NEAR(d.cell_temperatures[static_cast<size_t>(i)], kProbes[i], 0.01f)
        << "temp probe index " << i;
  }

  EXPECT_EQ(d.voltage_state, 0x0002);  // bit1 电芯欠压保护
  EXPECT_EQ(d.current_state, 0x0000);
  EXPECT_EQ(d.temperature_state, 0x0000);
  EXPECT_EQ(d.alarm_state, 0x0023);
  EXPECT_EQ(d.fet_state, 0x0000);

  // voltage bit1 -> UVP；alarm 0x0023 -> 充电FET损坏 + LED报警，共 3 条
  std::vector<driver_bms::bms::DecodedAlarm> alarms = decode_active_alarms(d);
  ASSERT_EQ(alarms.size(), 3u);
  EXPECT_TRUE(has_code(alarms, "BMS_VOLT_CELL_UVP"));
  EXPECT_TRUE(has_code(alarms, "BMS_SYS_CHARGE_FET_FAULT"));
  EXPECT_TRUE(has_code(alarms, "BMS_SYS_LED_ALARM"));
  for (const auto & a : alarms) {
    if (a.code == "BMS_VOLT_CELL_UVP") {
      EXPECT_EQ(a.grade, AlarmGrade::kCritical);
      EXPECT_EQ(a.message, "电芯欠压保护");
    } else if (a.code == "BMS_SYS_CHARGE_FET_FAULT") {
      EXPECT_EQ(a.grade, AlarmGrade::kCritical);
      EXPECT_EQ(a.message, "充电FET损坏");
    } else if (a.code == "BMS_SYS_LED_ALARM") {
      EXPECT_EQ(a.grade, AlarmGrade::kInfo);
      EXPECT_EQ(a.message, "LED报警");
    }
  }
}

TEST(BmsAnalog, RealGoldenInfoRoundTripsThroughFrame) {
  const Bytes info = hex_decode(kRealUs3000InfoHex);
  // 真机响应头：VER=22 ADR=01 CID2(命令回显)=42 RTN=00。INFO=100B -> LENID=200
  // (0x0C8)，三 nibble 求和 0+C+8=20 mod16=4，取反+1=C -> LENGTH=0xC0C8，
  // 与探针实抓帧头一致；同时钉住大载荷下的两级校验。
  const Bytes frame = build_frame(0x22, 0x01, 0x42, 0x00, info);
  ParsedFrame pf = parse_frame(frame);
  EXPECT_TRUE(pf.lchksum_ok);
  EXPECT_TRUE(pf.chksum_ok);
  EXPECT_EQ(pf.rtn(), 0x00);
  EXPECT_EQ(pf.length, 0xC0C8);
  ASSERT_EQ(pf.info_raw.size(), info.size());
  EXPECT_TRUE(pf.info_raw == info);

  BmsAnalogData d = parse_analog_info(pf.info_raw);
  EXPECT_NEAR(*d.soc, 36.70f, 0.005f);
  EXPECT_NEAR(*d.module_current, -51.05f, 0.001f);
  EXPECT_EQ(d.cell_count, 16);
  EXPECT_EQ(d.voltage_state, 0x0002);
  EXPECT_EQ(d.alarm_state, 0x0023);
}
