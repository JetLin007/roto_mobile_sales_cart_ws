// =============================================================================
// config_manager.cpp — 配置热更新核心实现（架构 §9 / 协议 2.2.6）
// -----------------------------------------------------------------------------
// 纯 C++（不含 ROS 运行时，接口裁决 D6）。文件操作用 POSIX：
//   - atomic_write_file：先写 .tmp 再 rename，保证崩溃不写坏当前配置
//   - mkdir -p base_dir
// =============================================================================
#include "service_config/core/config_manager.hpp"

#include <cstdio>
#include <cstring>
#include <fstream>
#include <sstream>
#include <sys/stat.h>
#include <sys/types.h>

namespace service_config {
namespace core {

namespace {
// 把路径里所有目录 mkdir -p（忽略已存在）
void mkdir_p(const std::string & dir) {
  std::string cur;
  for (size_t i = 0; i < dir.size(); ++i) {
    cur += dir[i];
    if (dir[i] == '/' || i + 1 == dir.size()) {
      if (!cur.empty() && cur != "/") {
        mkdir(cur.c_str(), 0755);  // 忽略 EEXIST
      }
    }
  }
}

// 去掉首尾空白
std::string trim(const std::string & s) {
  size_t a = s.find_first_not_of(" \t\r\n");
  if (a == std::string::npos) return "";
  size_t b = s.find_last_not_of(" \t\r\n");
  return s.substr(a, b - a + 1);
}
}  // namespace

ConfigManager::ConfigManager(std::string base_dir) : base_dir_(std::move(base_dir)) {
  if (!base_dir_.empty()) mkdir_p(base_dir_);
}

std::string ConfigManager::current_file() const {
  return base_dir_ + "/cart_config.json";
}
std::string ConfigManager::backup_file() const {
  return base_dir_ + "/cart_config.json.bak";
}

bool ConfigManager::is_valid_json_object(const std::string & s) {
  std::string t = trim(s);
  return t.size() >= 2 && t.front() == '{' && t.back() == '}';
}

bool ConfigManager::read_file(const std::string & path, std::string & out) {
  std::ifstream f(path, std::ios::binary);
  if (!f) return false;
  std::ostringstream ss;
  ss << f.rdbuf();
  out = ss.str();
  return true;
}

bool ConfigManager::atomic_write_file(const std::string & path,
                                      const std::string & content) {
  const std::string tmp = path + ".tmp";
  {
    std::ofstream f(tmp, std::ios::binary | std::ios::trunc);
    if (!f) return false;
    f.write(content.data(), static_cast<std::streamsize>(content.size()));
    if (!f) return false;
  }
  return std::rename(tmp.c_str(), path.c_str()) == 0;
}

// 从 payload_json 里找 "version" : "xxx"（容忍空格）
std::string ConfigManager::extract_version(const std::string & payload_json) {
  size_t p = payload_json.find("\"version\"");
  if (p == std::string::npos) return "";
  p += 9;  // strlen("\"version\"")
  p = payload_json.find(':', p);
  if (p == std::string::npos) return "";
  ++p;
  while (p < payload_json.size() &&
         (payload_json[p] == ' ' || payload_json[p] == '\t')) ++p;
  if (p >= payload_json.size() || payload_json[p] != '"') return "";
  ++p;
  size_t end = payload_json.find('"', p);
  if (end == std::string::npos) return "";
  return payload_json.substr(p, end - p);
}

std::string ConfigManager::current_config_id() const {
  std::lock_guard<std::mutex> lk(mtx_);
  return config_id_;
}
std::string ConfigManager::current_version() const {
  std::lock_guard<std::mutex> lk(mtx_);
  return version_;
}

// =============================================================================
// apply_update
// =============================================================================
ConfigManager::ApplyOutcome ConfigManager::apply_update(
    const std::string & config_id, const std::string & version, uint8_t action,
    const std::string & payload_json, const std::string & checksum) {
  std::lock_guard<std::mutex> lk(mtx_);
  ApplyOutcome out;

  // 公共校验：config_id / version / checksum 必填；UPDATE 时 payload 必须是合法 JSON 对象
  if (config_id.empty() || version.empty() || checksum.empty()) {
    out.result = Result::INVALID;
    out.error_code = "MISSING_FIELD";
    return out;
  }

  constexpr uint8_t kUpdate = 0;    // ConfigUpdate::ACTION_UPDATE
  constexpr uint8_t kRollback = 1;  // ConfigUpdate::ACTION_ROLLBACK

  if (action == kUpdate) {
    if (!is_valid_json_object(payload_json)) {
      out.result = Result::INVALID;
      out.error_code = "BAD_PAYLOAD";
      return out;
    }
    // 幂等：同 config_id + version 重复下发 → 不重复写盘
    if (config_id == config_id_ && version == version_) {
      out.result = Result::ALREADY_CURRENT;
      out.version = version_;
      return out;
    }
    // 把当前版本备份到 .bak（若存在），再原子写入新版本
    std::string cur;
    if (read_file(current_file(), cur) && !cur.empty()) {
      atomic_write_file(backup_file(), cur);
    }
    if (!atomic_write_file(current_file(), payload_json)) {
      out.result = Result::INVALID;
      out.error_code = "WRITE_FAILED";
      return out;
    }
    config_id_ = config_id;
    version_ = version;
    out.result = Result::APPLIED;
    out.version = version_;
    return out;
  }

  if (action == kRollback) {
    std::string bak;
    if (!read_file(backup_file(), bak) || bak.empty()) {
      out.result = Result::ROLLBACK_FAILED;
      out.error_code = "NO_BACKUP";
      out.version = version_;
      return out;
    }
    // 当前版本存入 .bak 以便"回滚的回滚"，再用备份覆盖当前
    std::string cur;
    if (read_file(current_file(), cur) && !cur.empty()) {
      atomic_write_file(backup_file(), cur);
    }
    if (!atomic_write_file(current_file(), bak)) {
      out.result = Result::ROLLBACK_FAILED;
      out.error_code = "WRITE_FAILED";
      out.version = version_;
      return out;
    }
    config_id_ = config_id;
    version_ = version;  // 云端告知回滚到的目标版本
    out.result = Result::APPLIED;
    out.version = version_;
    return out;
  }

  out.result = Result::INVALID;
  out.error_code = "BAD_ACTION";
  return out;
}

// =============================================================================
// reload（/config/reload 服务）
// =============================================================================
ConfigManager::ReloadOutcome ConfigManager::reload(const std::string & config_path,
                                                   bool validate_only) {
  std::lock_guard<std::mutex> lk(mtx_);
  ReloadOutcome out;
  std::string content;
  if (!read_file(config_path, content)) {
    out.accepted = false;
    out.error_code = "FILE_NOT_FOUND";
    return out;
  }
  if (!is_valid_json_object(content)) {
    out.accepted = false;
    out.error_code = "BAD_PAYLOAD";
    return out;
  }
  out.config_version = extract_version(content);
  if (validate_only) {
    out.accepted = true;  // 只校验通过
    return out;
  }
  // 非 validate_only：把该文件内容拷贝为当前配置（原子写）
  if (!atomic_write_file(current_file(), content)) {
    out.accepted = false;
    out.error_code = "WRITE_FAILED";
    return out;
  }
  version_ = out.config_version;
  out.accepted = true;
  return out;
}

}  // namespace core
}  // namespace service_config
