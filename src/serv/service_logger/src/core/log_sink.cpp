// =============================================================================
// log_sink.cpp — 分级落盘 + 轮转实现（架构 §9.3）
// -----------------------------------------------------------------------------
// 纯 C++（接口裁决 D6）。写盘用 O_APPEND（追加），单进程内用 cur_size_ 缓存
// 避免每次 stat；启动时 stat 一次当前文件对齐真实大小。
// =============================================================================
#include "service_logger/core/log_sink.hpp"

#include <cstdio>
#include <ctime>
#include <fstream>
#include <sys/stat.h>
#include <sys/types.h>

namespace service_logger {
namespace core {

namespace {
void mkdir_p(const std::string & dir) {
  std::string cur;
  for (size_t i = 0; i < dir.size(); ++i) {
    cur += dir[i];
    if (dir[i] == '/' || i + 1 == dir.size()) {
      if (!cur.empty() && cur != "/") mkdir(cur.c_str(), 0755);
    }
  }
}
uint64_t file_size(const std::string & path) {
  struct stat st;
  if (stat(path.c_str(), &st) != 0) return 0;
  return static_cast<uint64_t>(st.st_size);
}
}  // namespace

LogSink::LogSink(std::string dir, std::string file_name, uint64_t max_size_bytes,
                 int max_files, LogLevel min_level)
    : dir_(std::move(dir)),
      file_name_(std::move(file_name)),
      max_size_bytes_(max_size_bytes),
      max_files_(max_files < 0 ? 0 : max_files),
      min_level_(min_level) {
  if (!dir_.empty()) mkdir_p(dir_);
  cur_size_ = file_size(current_file());  // 重启时对齐真实大小
}

std::string LogSink::current_file() const { return dir_ + "/" + file_name_; }

std::string LogSink::level_name(LogLevel l) {
  switch (l) {
    case LogLevel::DEBUG: return "DEBUG";
    case LogLevel::INFO: return "INFO";
    case LogLevel::WARNING: return "WARNING";
    case LogLevel::ERROR: return "ERROR";
  }
  return "UNKNOWN";
}

std::string LogSink::format_ts(int64_t now_ms) {
  std::time_t sec = static_cast<std::time_t>(now_ms / 1000);
  int ms = static_cast<int>(now_ms % 1000);
  std::tm tm{};
  gmtime_r(&sec, &tm);  // UTC
  char buf[32];
  std::snprintf(buf, sizeof(buf), "%04d-%02d-%02dT%02d:%02d:%02d.%03dZ",
                tm.tm_year + 1900, tm.tm_mon + 1, tm.tm_mday, tm.tm_hour,
                tm.tm_min, tm.tm_sec, ms);
  return buf;
}

bool LogSink::log(LogLevel level, const std::string & module,
                  const std::string & message) {
  // 用系统时钟（生产路径）；测试走 log_with_time 注入时间
  using namespace std::chrono;
  int64_t now_ms = duration_cast<milliseconds>(
                       system_clock::now().time_since_epoch())
                       .count();
  return log_with_time(level, module, message, now_ms);
}

bool LogSink::log_with_time(LogLevel level, const std::string & module,
                            const std::string & message, int64_t now_ms) {
  if (static_cast<uint8_t>(level) < static_cast<uint8_t>(min_level_)) return false;

  std::string line = "[" + format_ts(now_ms) + "] [" + level_name(level) +
                     "] [" + module + "] " + message + "\n";

  std::lock_guard<std::mutex> lk(mtx_);
  // 轮转：当前文件 + 新行将超限
  if (max_files_ > 0 && cur_size_ + line.size() > max_size_bytes_) {
    rotate_locked();
  }
  std::ofstream f(current_file(), std::ios::binary | std::ios::app);
  if (!f) return false;
  f.write(line.data(), static_cast<std::streamsize>(line.size()));
  if (!f) return false;
  cur_size_ += line.size();
  return true;
}

// 轮转：file → file.1 → file.2 → … → 超过 max_files 丢弃
void LogSink::rotate_locked() {
  const std::string base = current_file();
  // 先删最旧的 .{max_files}
  std::remove((base + "." + std::to_string(max_files_)).c_str());
  // 从高到低搬移：.i → .(i+1)
  for (int i = max_files_ - 1; i >= 1; --i) {
    std::rename((base + "." + std::to_string(i)).c_str(),
                (base + "." + std::to_string(i + 1)).c_str());
  }
  // 当前 → .1
  std::rename(base.c_str(), (base + ".1").c_str());
  cur_size_ = 0;
}

}  // namespace core
}  // namespace service_logger
