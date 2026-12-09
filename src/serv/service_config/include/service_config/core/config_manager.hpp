#ifndef SERVICE_CONFIG_CORE_CONFIG_MANAGER_HPP_
#define SERVICE_CONFIG_CORE_CONFIG_MANAGER_HPP_

#include <mutex>
#include <string>

// =============================================================================
// ConfigManager：配置热更新核心（架构 §9 / 协议 2.2.6 config/update）
// -----------------------------------------------------------------------------
// 纯 C++，不含 ROS 运行时（接口裁决 D6：core 层不依赖 rclcpp）。
// 职责：
//   - 校验 config/update（config_id/version/checksum/payload 非空）
//   - UPDATE：把 payload_json 持久化到当前配置文件，旧版本存 .bak 供回滚
//   - ROLLBACK：从 .bak 恢复上一版本
//   - reload(path, validate_only)：从指定路径加载并校验，返回当前版本
//   - 持久化路径默认 /opt/roto_ws/config（可由 node 注入覆盖）
//
// 注意：payload_json 是云端自由结构，这里只做"非空 + 花括号包裹"的轻量校验，
// 真正的业务字段解析由各消费节点按各自 schema 完成（协议 2.2.6：校验后由
// service_config 解析，但字段口径联调确认——本阶段不侵入各节点 schema）。
// checksum 校验方式联调确认，本阶段要求非空即视为已校验（拒绝空 checksum）。
// =============================================================================
namespace service_config {
namespace core {

class ConfigManager {
 public:
  // apply_update 的裁决结果
  enum class Result {
    APPLIED,           // 成功写入
    ALREADY_CURRENT,   // 同版本重复下发，幂等忽略
    INVALID,           // 字段缺失 / checksum 空 / payload 非法
    ROLLBACK_FAILED    // ROLLBACK 时无备份可用
  };
  struct ApplyOutcome {
    Result result{Result::INVALID};
    std::string error_code;   // INVALID 时填原因
    std::string version;      // 应用后的当前版本
  };

  explicit ConfigManager(std::string base_dir = "/opt/roto_ws/config");

  // 处理一条 config/update（action = UPDATE 或 ROLLBACK）
  ApplyOutcome apply_update(const std::string & config_id,
                            const std::string & version,
                            uint8_t action,        // ConfigUpdate::ACTION_*
                            const std::string & payload_json,
                            const std::string & checksum);

  // 处理 /config/reload 服务：从 config_path 加载校验
  // validate_only=true 只校验不切换；返回 accepted/error_code/config_version
  struct ReloadOutcome {
    bool accepted{false};
    std::string error_code;
    std::string config_version;
  };
  ReloadOutcome reload(const std::string & config_path, bool validate_only);

  // ---- 只读访问（测试/上报用）----
  std::string current_config_id() const;
  std::string current_version() const;
  std::string base_dir() const { return base_dir_; }
  std::string current_file() const;   // {base_dir}/cart_config.json
  std::string backup_file() const;    // {base_dir}/cart_config.json.bak

  // ---- 公开纯工具（无状态，供 node / 测试复用）----
  static bool read_file(const std::string & path, std::string & out);
  static bool atomic_write_file(const std::string & path, const std::string & content);
  static std::string extract_version(const std::string & payload_json);

 private:
  // 轻量校验 payload_json：非空、去空白后以 { 开头 } 结尾
  static bool is_valid_json_object(const std::string & s);

  std::string base_dir_;
  mutable std::mutex mtx_;
  std::string config_id_;
  std::string version_;
};

}  // namespace core
}  // namespace service_config

#endif  // SERVICE_CONFIG_CORE_CONFIG_MANAGER_HPP_
