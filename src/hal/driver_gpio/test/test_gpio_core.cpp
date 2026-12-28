// =============================================================================
// test_gpio_core.cpp — 数字量 IO 门锁驱动核心契约单测（纯 C++，无硬件/ROS）
// -----------------------------------------------------------------------------
// 钉住：手册示例帧 CRC/编解码、响应解析异常、module_id/通道映射、
//       软件脉冲到期关闭与重复触发续期。
// =============================================================================
#include <gtest/gtest.h>

#include <cstdint>
#include <string>
#include <vector>

#include "driver_gpio/core/gpio_lock_controller.hpp"
#include "driver_gpio/core/modbus_rtu.hpp"

namespace driver_gpio {
namespace core {
namespace {

std::vector<uint8_t> hex(const char * s) {
  // 解析 "01 04 00 00 00 01 31 CA" 便于对齐手册示例
  std::vector<uint8_t> out;
  unsigned v = 0;
  int chars = 0;
  for (const char * p = s; *p; ++p) {
    if ((*p >= '0' && *p <= '9') || (*p >= 'a' && *p <= 'f') ||
        (*p >= 'A' && *p <= 'F')) {
      v = v * 16 + static_cast<unsigned>(*p <= '9' ? *p - '0'
                                                   : (*p | 0x20) - 'a' + 10);
      if (++chars == 2) { out.push_back(static_cast<uint8_t>(v)); v = 0; chars = 0; }
    }
  }
  return out;
}

}  // namespace

// ---- 手册示例：读输入寄存器 01 04 00 00 00 01 31 CA ----
TEST(ModbusRtu, BuildReadInputMatchesManualExample) {
  EXPECT_EQ(build_read_input(1, 0x0000, 1), hex("01 04 00 00 00 01 31 CA"));
}

// ---- 手册示例：写单保持寄存器（通道1 开）01 06 00 00 00 01 48 0A ----
TEST(ModbusRtu, BuildWriteSingleMatchesManualExample) {
  EXPECT_EQ(build_write_single(1, 0x0000, 1), hex("01 06 00 00 00 01 48 0A"));
}

// ---- 手册示例：FC04 响应（已触发）01 04 02 00 01 78 F0 ----
TEST(ModbusRtu, ParseReadResponseTriggered) {
  const auto f = hex("01 04 02 00 01 78 F0");
  auto r = parse_read_response(f.data(), f.size(), 1, FC_READ_INPUT);
  ASSERT_EQ(r.error, ModbusError::OK);
  ASSERT_EQ(r.registers.size(), 1u);
  EXPECT_EQ(r.registers[0], 1);
}

// ---- 真机探针：FC03 读 0x0032 从站地址返回 01 03 02 00 01 79 84 ----
TEST(ModbusRtu, ParseReadHoldingSlaveAddr) {
  const auto f = hex("01 03 02 00 01 79 84");
  auto r = parse_read_response(f.data(), f.size(), 1, FC_READ_HOLDING);
  ASSERT_EQ(r.error, ModbusError::OK);
  ASSERT_EQ(r.registers.size(), 1u);
  EXPECT_EQ(r.registers[0], 1);
}

// ---- 写单寄存器回显 01 06 00 00 00 01 48 0A ----
TEST(ModbusRtu, ParseWriteSingleEcho) {
  const auto f = hex("01 06 00 00 00 01 48 0A");
  auto r = parse_write_single_response(f.data(), f.size(), 1);
  ASSERT_EQ(r.error, ModbusError::OK);
  ASSERT_EQ(r.registers.size(), 2u);
  EXPECT_EQ(r.registers[0], 0);
  EXPECT_EQ(r.registers[1], 1);
}

TEST(ModbusRtu, ParseRejectsBadCrcAndSlaveMismatch) {
  auto f = hex("01 04 02 00 01 78 F0");
  f.back() ^= 0xFF;  // 破坏 CRC
  auto r = parse_read_response(f.data(), f.size(), 1, FC_READ_INPUT);
  EXPECT_EQ(r.error, ModbusError::BAD_CRC);

  auto g = hex("01 04 02 00 01 78 F0");
  auto r2 = parse_read_response(g.data(), g.size(), 2, FC_READ_INPUT);
  EXPECT_EQ(r2.error, ModbusError::SLAVE_MISMATCH);
}

// ---- 门锁映射 + 软件脉冲 ----
TEST(GpioLockController, ResolveByModuleAndChannel) {
  GpioLockConfig cfg;
  cfg.channel_count = 4;
  cfg.channel_modules = {"MERCH-01", "FRIDGE-01", "ICE-01", "COFFEE-01"};
  GpioLockController c(cfg);

  uint8_t ch = 0;
  std::string code, msg;
  ASSERT_TRUE(c.resolve_channel("MERCH-01", 0, ch, code, msg));
  EXPECT_EQ(ch, 1u);
  ASSERT_TRUE(c.resolve_channel("COFFEE-01", 0, ch, code, msg));
  EXPECT_EQ(ch, 4u);
  ASSERT_TRUE(c.resolve_channel("", 3, ch, code, msg));
  EXPECT_EQ(ch, 3u);

  EXPECT_FALSE(c.resolve_channel("UNKNOWN-01", 0, ch, code, msg));
  EXPECT_EQ(code, "E_MAP");
  EXPECT_FALSE(c.resolve_channel("", 5, ch, code, msg));
  EXPECT_EQ(code, "E_ARGS");
  EXPECT_FALSE(c.resolve_channel("", 0, ch, code, msg));
  EXPECT_EQ(code, "E_ARGS");
}

TEST(GpioLockController, PulseTurnsOffAfterHold) {
  GpioLockConfig cfg;
  cfg.channel_count = 4;
  cfg.pulse_ms = 1000;
  cfg.channel_modules = {"MERCH-01", "FRIDGE-01", "ICE-01", "COFFEE-01"};
  GpioLockController c(cfg);

  c.trigger(2, 10'000, 0);  // 默认 1000ms
  EXPECT_TRUE(c.is_active(2));
  EXPECT_EQ(c.active_mask(), 0x0002u);
  EXPECT_TRUE(c.collect_due_off(10'999).empty());
  auto due = c.collect_due_off(11'000);
  ASSERT_EQ(due.size(), 1u);
  EXPECT_EQ(due[0], 2u);
  EXPECT_FALSE(c.is_active(2));
  EXPECT_EQ(c.active_mask(), 0u);
}

TEST(GpioLockController, RetriggerExtendsDeadline) {
  GpioLockConfig cfg;
  cfg.channel_count = 4;
  cfg.pulse_ms = 1000;
  GpioLockController c(cfg);

  c.trigger(1, 0, 500);      // off at 500
  c.trigger(1, 300, 1000);   // 续期到 1300
  EXPECT_TRUE(c.collect_due_off(600).empty());
  auto due = c.collect_due_off(1300);
  ASSERT_EQ(due.size(), 1u);
  EXPECT_EQ(due[0], 1u);
}

TEST(GpioLockController, CustomHoldClamped) {
  GpioLockConfig cfg;
  cfg.channel_count = 4;
  GpioLockController c(cfg);
  c.trigger(1, 0, 5);  // 夹到 50ms
  EXPECT_TRUE(c.collect_due_off(49).empty());
  EXPECT_EQ(c.collect_due_off(50).size(), 1u);
}

}  // namespace core
}  // namespace driver_gpio
