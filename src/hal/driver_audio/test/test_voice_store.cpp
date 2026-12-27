// =============================================================================
// test_voice_store.cpp — VoiceStore UPDATE 部分字段合并契约单测
// -----------------------------------------------------------------------------
// 覆盖：
//   1) 云端只更新 enabled 时（如 UI 勾选），scene/text/device_index/sort_order 不被清空；
//   2) 掩码只含 text 时只改 text；
//   3) 掩码为 0（旧调用方）保持全量覆盖语义；
//   4) merge_device_update：只改掩码字段，port/baudrate 永不被覆盖。
// =============================================================================
#include "driver_audio/core/voice_store.hpp"

#include <gtest/gtest.h>

#include <cstdio>
#include <string>
#include <unistd.h>

namespace core = driver_audio::core;

namespace {

std::string tmp_db_path(const char * tag) {
  return std::string("/tmp/driver_audio_test_") + std::to_string(getpid()) + "_" + tag + ".db";
}

void remove_db(const std::string & p) {
  std::remove(p.c_str());
  std::remove((p + "-wal").c_str());
  std::remove((p + "-shm").c_str());
}

}  // namespace

TEST(VoiceStoreUpdate, PartialEnabledToggleKeepsOtherFields) {
  const auto path = tmp_db_path("partial_enabled");
  remove_db(path);
  core::VoiceStore store;
  ASSERT_TRUE(store.open(path));

  core::VoiceLibraryDevice dev;
  dev.device_index = 1;
  dev.port = "/dev/cart_485_port3";
  dev.enabled = true;
  ASSERT_TRUE(store.insert_device(dev));

  core::VoiceLibraryItem item;
  item.device_index = 1;
  item.scene = "pickup";
  item.text = "您的餐品已制作完成，请取餐，谢谢惠顾";
  item.sort_order = 6;
  item.enabled = true;
  const int id = store.insert_item(item);
  ASSERT_GT(id, 0);

  // 模拟云端只下发 {id, enabled:false}（其余字段为默认值）
  core::VoiceLibraryItem existing;
  ASSERT_TRUE(store.find_item(id, existing));
  core::VoiceLibraryItem patch;
  patch.id = id;
  patch.enabled = false;
  const auto merged = core::VoiceStore::merge_item_update(
      existing, patch, core::item_field::kEnabled);

  EXPECT_FALSE(merged.enabled);
  EXPECT_EQ(merged.device_index, 1);
  EXPECT_EQ(merged.scene, "pickup");
  EXPECT_EQ(merged.text, "您的餐品已制作完成，请取餐，谢谢惠顾");
  EXPECT_EQ(merged.sort_order, 6);

  ASSERT_TRUE(store.update_item(merged));
  core::VoiceLibraryItem after;
  ASSERT_TRUE(store.find_item(id, after));
  EXPECT_FALSE(after.enabled);
  EXPECT_EQ(after.device_index, 1);
  EXPECT_EQ(after.scene, "pickup");
  EXPECT_EQ(after.text, "您的餐品已制作完成，请取餐，谢谢惠顾");
  EXPECT_EQ(after.sort_order, 6);

  store.close();
  remove_db(path);
}

TEST(VoiceStoreUpdate, PartialTextOnlyKeepsDeviceAndScene) {
  core::VoiceLibraryItem base;
  base.id = 7;
  base.device_index = 1;
  base.scene = "boot";
  base.text = "旧文案";
  base.speaker = 3;
  base.volume = 5;
  base.enabled = true;
  base.sort_order = 2;

  core::VoiceLibraryItem patch;
  patch.id = 7;
  patch.text = "新文案";  // 其余字段均为默认值
  const auto merged = core::VoiceStore::merge_item_update(
      base, patch, core::item_field::kText);
  EXPECT_EQ(merged.device_index, 1);
  EXPECT_EQ(merged.scene, "boot");
  EXPECT_EQ(merged.text, "新文案");
  EXPECT_EQ(merged.sort_order, 2);
  EXPECT_EQ(merged.speaker, 3);
  EXPECT_EQ(merged.volume, 5);
  EXPECT_TRUE(merged.enabled);
}

TEST(VoiceStoreUpdate, ZeroMaskFallsBackToFullOverwrite) {
  core::VoiceLibraryItem base;
  base.id = 7;
  base.device_index = 1;
  base.scene = "boot";
  base.text = "旧文案";
  base.sort_order = 2;

  core::VoiceLibraryItem patch;
  patch.id = 7;
  patch.device_index = 0;
  patch.scene = "welcome";
  patch.text = "新文案";
  patch.sort_order = 3;
  const auto merged = core::VoiceStore::merge_item_update(base, patch, 0);
  EXPECT_EQ(merged.device_index, 0);
  EXPECT_EQ(merged.scene, "welcome");
  EXPECT_EQ(merged.text, "新文案");
  EXPECT_EQ(merged.sort_order, 3);
}

TEST(VoiceStoreDeviceUpdate, PartialEnabledToggleKeepsOtherConfig) {
  core::VoiceLibraryDevice base;
  base.device_index = 0;
  base.name = "语音模块1";
  base.port = "/dev/cart_485_port2";
  base.baudrate = 9600;
  base.default_speaker = 3;
  base.default_volume = 7;
  base.timeout = 2.0f;
  base.inter_msg_ms = 300;
  base.enabled = true;

  core::VoiceLibraryDevice patch;  // 只给 enabled=false，其余为默认值
  patch.device_index = 0;
  patch.enabled = false;
  const auto merged = core::VoiceStore::merge_device_update(
      base, patch, core::device_field::kEnabled);
  EXPECT_FALSE(merged.enabled);
  EXPECT_EQ(merged.name, "语音模块1");
  EXPECT_EQ(merged.default_speaker, 3);
  EXPECT_EQ(merged.default_volume, 7);
  EXPECT_FLOAT_EQ(merged.timeout, 2.0f);
  EXPECT_EQ(merged.inter_msg_ms, 300);
  EXPECT_EQ(merged.port, "/dev/cart_485_port2");
  EXPECT_EQ(merged.baudrate, 9600u);
}

TEST(VoiceStoreDeviceUpdate, ZeroMaskKeepsHardwarePortAndBaudrate) {
  core::VoiceLibraryDevice base;
  base.device_index = 1;
  base.name = "old";
  base.port = "/dev/cart_485_port3";
  base.baudrate = 9600;
  base.default_speaker = 3;
  base.default_volume = 5;
  base.timeout = 2.0f;
  base.inter_msg_ms = 300;
  base.enabled = true;

  core::VoiceLibraryDevice patch;
  patch.device_index = 1;
  patch.name = "new";
  patch.port = "/dev/whatever";  // 云端不可改
  patch.baudrate = 115200;       // 云端不可改
  patch.default_speaker = 51;
  patch.default_volume = 9;
  patch.timeout = 1.5f;
  patch.inter_msg_ms = 200;
  patch.enabled = false;
  const auto merged = core::VoiceStore::merge_device_update(base, patch, 0);
  EXPECT_EQ(merged.name, "new");
  EXPECT_EQ(merged.default_speaker, 51);
  EXPECT_EQ(merged.default_volume, 9);
  EXPECT_FLOAT_EQ(merged.timeout, 1.5f);
  EXPECT_EQ(merged.inter_msg_ms, 200);
  EXPECT_FALSE(merged.enabled);
  EXPECT_EQ(merged.port, "/dev/cart_485_port3");
  EXPECT_EQ(merged.baudrate, 9600u);
}
