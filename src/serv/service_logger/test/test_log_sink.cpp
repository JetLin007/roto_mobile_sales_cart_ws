// =============================================================================
// test_log_sink.cpp — 分级落盘 + 轮转单测（架构 §9.3 / 50MB 限制）
// -----------------------------------------------------------------------------
// 钉住：写盘内容、级别过滤、超过 max_size 触发轮转并保留备份、时间戳注入。
// 纯 C++，用临时目录。
// =============================================================================
#include <fstream>
#include <sstream>
#include <string>
#include <unistd.h>
#include <gtest/gtest.h>

#include "service_logger/core/log_sink.hpp"

using service_logger::core::LogLevel;
using service_logger::core::LogSink;

namespace {
std::string tmp_dir() {
  static int n = 0;
  char buf[64];
  std::snprintf(buf, sizeof(buf), "/tmp/sl_test_%d_%d", (int)getpid(), n++);
  return buf;
}
std::string read_all(const std::string & p) {
  std::ifstream f(p, std::ios::binary);
  if (!f) return "";
  std::ostringstream ss;
  ss << f.rdbuf();
  return ss.str();
}
bool file_exists(const std::string & p) {
  std::ifstream f(p);
  return f.good();
}
}  // namespace

TEST(LogSink, WritesFormattedLine) {
  LogSink s(tmp_dir(), "t.log", 1024, 2, LogLevel::DEBUG);
  ASSERT_TRUE(s.log_with_time(LogLevel::INFO, "modA", "hello world", 1700000000000LL));
  std::string c = read_all(s.current_file());
  EXPECT_NE(c.find("[INFO]"), std::string::npos);
  EXPECT_NE(c.find("[modA]"), std::string::npos);
  EXPECT_NE(c.find("hello world"), std::string::npos);
  EXPECT_NE(c.find("2023-11-14"), std::string::npos);  // 1700000000 = 2023-11-14T22:13:20Z
}

TEST(LogSink, FiltersBelowMinLevel) {
  LogSink s(tmp_dir(), "t.log", 1024, 2, LogLevel::WARNING);
  // INFO < WARNING → 丢弃
  EXPECT_FALSE(s.log_with_time(LogLevel::INFO, "m", "should not appear", 1));
  // WARNING 通过
  EXPECT_TRUE(s.log_with_time(LogLevel::WARNING, "m", "should appear", 1));
  std::string c = read_all(s.current_file());
  EXPECT_EQ(c.find("should not appear"), std::string::npos);
  EXPECT_NE(c.find("should appear"), std::string::npos);
}

TEST(LogSink, RotatesWhenSizeExceeded) {
  std::string d = tmp_dir();
  // max_size=64 字节，单条约 30+ 字节 → 第 2 条触发轮转
  LogSink s(d, "t.log", 64, 2, LogLevel::DEBUG);
  ASSERT_TRUE(s.log_with_time(LogLevel::INFO, "m", "line-one-payload", 1000));
  ASSERT_TRUE(s.log_with_time(LogLevel::INFO, "m", "line-two-payload", 2000));

  // 轮转后 .1 备份存在，内容含第一条
  EXPECT_TRUE(file_exists(d + "/t.log.1"));
  std::string bak = read_all(d + "/t.log.1");
  EXPECT_NE(bak.find("line-one-payload"), std::string::npos);
  // 当前文件含第二条
  std::string cur = read_all(d + "/t.log");
  EXPECT_NE(cur.find("line-two-payload"), std::string::npos);
}

TEST(LogSink, DropsOldestBeyondMaxFiles) {
  std::string d = tmp_dir();
  LogSink s(d, "t.log", 40, 1, LogLevel::DEBUG);  // 只保留 1 个备份
  for (int i = 0; i < 6; ++i) {
    s.log_with_time(LogLevel::INFO, "m", "payload-" + std::to_string(i),
                    1000LL * (i + 1));
  }
  // 轮转多次后，.2 不应存在（超过 max_files=1）
  EXPECT_FALSE(file_exists(d + "/t.log.2"));
  EXPECT_TRUE(file_exists(d + "/t.log.1"));
}
