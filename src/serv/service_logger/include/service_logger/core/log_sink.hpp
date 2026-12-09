#ifndef SERVICE_LOGGER_CORE_LOG_SINK_HPP_
#define SERVICE_LOGGER_CORE_LOG_SINK_HPP_

#include <cstdint>
#include <mutex>
#include <string>

// =============================================================================
// LogSink：分级落盘 + 按大小轮转（架构 §9.3 / 日志限制 50MB）
// -----------------------------------------------------------------------------
// 纯 C++，不含 ROS 运行时（接口裁决 D6：core 层不依赖 rclcpp）。
// 线程安全（内部 mutex）。节点崩溃只丢未落盘的最后一行（O_APPEND 写）。
//
// 行为：
//   - 低于 min_level 的日志直接丢弃（不写盘）
//   - 单文件超过 max_size_bytes 时轮转：当前 → .1，旧 .1 → .2 …，超过
//     max_files 的最旧备份被删除
//   - 每行格式：[UTC时间] [LEVEL] [module] message
//   - max_files=0 表示不轮转（仅截断重写，生产勿用）
// =============================================================================
namespace service_logger {
namespace core {

enum class LogLevel : uint8_t {
  DEBUG = 0,
  INFO = 1,
  WARNING = 2,
  ERROR = 3,
};

class LogSink {
 public:
  // dir：日志目录（会自动 mkdir -p）；file_name：主日志文件名（如 cart.log）
  LogSink(std::string dir, std::string file_name = "cart.log",
          uint64_t max_size_bytes = 50ULL * 1024 * 1024,  // 50MB
          int max_files = 5, LogLevel min_level = LogLevel::INFO);

  // 写一条日志；返回是否真正落盘（被级别过滤/写失败返回 false）
  bool log(LogLevel level, const std::string & module, const std::string & message);

  // 注入时间戳（测试用，避免依赖系统时钟）；now_ms = UTC epoch ms
  bool log_with_time(LogLevel level, const std::string & module,
                     const std::string & message, int64_t now_ms);

  void set_min_level(LogLevel l) { min_level_ = l; }
  LogLevel min_level() const { return min_level_; }

  std::string current_file() const;  // {dir}/{file_name}

 private:
  static std::string level_name(LogLevel l);
  static std::string format_ts(int64_t now_ms);  // UTC ISO-ish
  void rotate_locked();  // 调用方已持锁

  std::string dir_;
  std::string file_name_;
  uint64_t max_size_bytes_;
  int max_files_;
  LogLevel min_level_;
  mutable std::mutex mtx_;
  uint64_t cur_size_{0};  // 当前文件已写字节数（缓存，避免每次 stat）
};

}  // namespace core
}  // namespace service_logger

#endif  // SERVICE_LOGGER_CORE_LOG_SINK_HPP_
