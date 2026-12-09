// =============================================================================
// test_config_manager.cpp — 配置热更新核心单测（架构 §9 / 协议 2.2.6）
// -----------------------------------------------------------------------------
// 钉住：UPDATE 写盘、幂等去重、字段校验拒绝、ROLLBACK 从备份恢复、
//       reload 校验/切换、extract_version 解析。纯 C++，用临时目录。
// =============================================================================
#include <cstdio>
#include <string>
#include <unistd.h>
#include <gtest/gtest.h>

#include "service_config/core/config_manager.hpp"

using CM = service_config::core::ConfigManager;

namespace {
std::string tmp_dir() {
  static int n = 0;
  char buf[64];
  std::snprintf(buf, sizeof(buf), "/tmp/sc_test_%d_%d", (int)getpid(), n++);
  // 清理可能残留
  std::string d = buf;
  std::remove((d + "/cart_config.json").c_str());
  std::remove((d + "/cart_config.json.bak").c_str());
  std::remove((d + "/cart_config.json.tmp").c_str());
  return d;
}
std::string valid_payload(const std::string & ver) {
  return "{\"config_id\":\"cart\",\"version\":\"" + ver +
         "\",\"items\":[1,2,3]}";
}
}  // namespace

TEST(ConfigManager, ApplyUpdateWritesFile) {
  CM mgr(tmp_dir());
  auto out = mgr.apply_update("cart", "1.0.0", 0 /*UPDATE*/,
                              valid_payload("1.0.0"), "sha256:abc");
  EXPECT_EQ(out.result, CM::Result::APPLIED);
  EXPECT_EQ(out.version, "1.0.0");
  EXPECT_EQ(mgr.current_version(), "1.0.0");

  // 文件确实写了
  std::string content;
  EXPECT_TRUE(CM::read_file(mgr.current_file(), content));
  EXPECT_NE(content.find("1.0.0"), std::string::npos);
}

TEST(ConfigManager, IdempotentDuplicate) {
  CM mgr(tmp_dir());
  auto o1 = mgr.apply_update("cart", "1.0.0", 0, valid_payload("1.0.0"), "ck");
  ASSERT_EQ(o1.result, CM::Result::APPLIED);
  auto o2 = mgr.apply_update("cart", "1.0.0", 0, valid_payload("1.0.0"), "ck");
  EXPECT_EQ(o2.result, CM::Result::ALREADY_CURRENT);
  EXPECT_EQ(o2.version, "1.0.0");
}

TEST(ConfigManager, RejectsMissingFields) {
  CM mgr(tmp_dir());
  // 缺 checksum
  auto o = mgr.apply_update("cart", "1.0.0", 0, valid_payload("1.0.0"), "");
  EXPECT_EQ(o.result, CM::Result::INVALID);
  EXPECT_EQ(o.error_code, "MISSING_FIELD");
  // 坏 payload
  auto o2 = mgr.apply_update("cart", "1.0.0", 0, "not json", "ck");
  EXPECT_EQ(o2.result, CM::Result::INVALID);
  EXPECT_EQ(o2.error_code, "BAD_PAYLOAD");
}

TEST(ConfigManager, RollbackRestoresBackup) {
  CM mgr(tmp_dir());
  // v1
  ASSERT_EQ(mgr.apply_update("cart", "1.0.0", 0, valid_payload("1.0.0"), "ck").result,
            CM::Result::APPLIED);
  // v2 → 备份里应是 v1
  ASSERT_EQ(mgr.apply_update("cart", "2.0.0", 0, valid_payload("2.0.0"), "ck").result,
            CM::Result::APPLIED);
  EXPECT_EQ(mgr.current_version(), "2.0.0");
  // ROLLBACK → 应恢复 v1
  auto rb = mgr.apply_update("cart", "1.0.0", 1 /*ROLLBACK*/, "", "ck");
  EXPECT_EQ(rb.result, CM::Result::APPLIED);
  EXPECT_EQ(rb.version, "1.0.0");
  std::string content;
  ASSERT_TRUE(CM::read_file(mgr.current_file(), content));
  EXPECT_NE(content.find("1.0.0"), std::string::npos);
}

TEST(ConfigManager, RollbackWithoutBackupFails) {
  CM mgr(tmp_dir());
  auto rb = mgr.apply_update("cart", "1.0.0", 1 /*ROLLBACK*/, "", "ck");
  EXPECT_EQ(rb.result, CM::Result::ROLLBACK_FAILED);
  EXPECT_EQ(rb.error_code, "NO_BACKUP");
}

TEST(ConfigManager, ReloadValidateOnly) {
  CM mgr(tmp_dir());
  // 先写一个外部文件
  std::string path = mgr.base_dir() + "/external.json";
  CM::atomic_write_file(path, valid_payload("9.9.9"));

  auto v = mgr.reload(path, true /*validate_only*/);
  EXPECT_TRUE(v.accepted);
  EXPECT_EQ(v.config_version, "9.9.9");
  // validate_only 不应切换当前版本
  EXPECT_NE(mgr.current_version(), "9.9.9");
}

TEST(ConfigManager, ReloadSwitchesCurrent) {
  CM mgr(tmp_dir());
  std::string path = mgr.base_dir() + "/external.json";
  CM::atomic_write_file(path, valid_payload("9.9.9"));

  auto v = mgr.reload(path, false);
  EXPECT_TRUE(v.accepted);
  EXPECT_EQ(mgr.current_version(), "9.9.9");
}

TEST(ConfigManager, ReloadMissingFile) {
  CM mgr(tmp_dir());
  auto v = mgr.reload("/no/such/file.json", false);
  EXPECT_FALSE(v.accepted);
  EXPECT_EQ(v.error_code, "FILE_NOT_FOUND");
}

TEST(ConfigManager, ExtractVersion) {
  EXPECT_EQ(CM::extract_version("{\"version\":\"1.2.3\"}"), "1.2.3");
  EXPECT_EQ(CM::extract_version("{\"version\": \"4.5\"}"), "4.5");
  EXPECT_EQ(CM::extract_version("{\"other\":1}"), "");
}
