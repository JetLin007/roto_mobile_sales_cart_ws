#include "service_cloud_comm/core/cloud_codec.hpp"

#include <cstdint>
#include <string>  // std::stoi（command 兼容数字字符串下发）

namespace service_cloud_comm {
namespace core {

namespace {

using json = nlohmann::json;

// 协议公共字段 protocol_version 固定值（同主版本兼容）
constexpr const char * kProtocolVersion = "1.3";

// ---------------------------------------------------------------------------
// 通用 JSON 取值辅助
// ---------------------------------------------------------------------------
bool is_obj(const json & j, std::string & err) {
  if (!j.is_object()) { err = "payload not a json object"; return false; }
  return true;
}

bool get_str(const json & j, const char * key, std::string & out, std::string & err) {
  auto it = j.find(key);
  if (it == j.end() || it->is_null()) { err = std::string("missing field: ") + key; return false; }
  if (!it->is_string()) { err = std::string("field not string: ") + key; return false; }
  out = it->get<std::string>();
  if (out.empty()) { err = std::string("empty field: ") + key; return false; }
  return true;
}

bool get_i64(const json & j, const char * key, int64_t & out, std::string & err) {
  auto it = j.find(key);
  if (it == j.end() || it->is_null()) { err = std::string("missing field: ") + key; return false; }
  if (!it->is_number_integer()) { err = std::string("field not integer: ") + key; return false; }
  out = it->get<int64_t>();
  return true;
}

bool get_u32(const json & j, const char * key, uint32_t & out, std::string & err) {
  int64_t v = 0;
  if (!get_i64(j, key, v, err)) return false;
  if (v < 0) { err = std::string("field negative: ") + key; return false; }
  out = static_cast<uint32_t>(v);
  return true;
}

bool get_bool(const json & j, const char * key, bool & out, std::string & err) {
  auto it = j.find(key);
  if (it == j.end() || it->is_null()) { err = std::string("missing field: ") + key; return false; }
  if (!it->is_boolean()) { err = std::string("field not bool: ") + key; return false; }
  out = it->get<bool>();
  return true;
}

// 可选字段：缺省/null → 空串
std::string opt_str(const json & j, const char * key) {
  auto it = j.find(key);
  if (it == j.end() || it->is_null() || !it->is_string()) return std::string();
  return it->get<std::string>();
}

// 可选字段：缺省/null → 默认值
int64_t opt_i64(const json & j, const char * key, int64_t def) {
  auto it = j.find(key);
  if (it == j.end() || it->is_null() || !it->is_number_integer()) return def;
  return it->get<int64_t>();
}

// 空串 → JSON null；否则字符串（协议 "空=null" 统一语义）
json str_or_null(const std::string & s) {
  return s.empty() ? json(nullptr) : json(s);
}

// ---------------------------------------------------------------------------
// 枚举 <-> 字符串 映射
// ---------------------------------------------------------------------------
const char * target_to_str(uint8_t t) {
  using O = robot_msgs::msg::OrderAction;
  switch (t) {
    case O::TARGET_COFFEE_MACHINE:      return "COFFEE_MACHINE";
    case O::TARGET_MERCHANDISE_CABINET: return "MERCHANDISE_CABINET";
    case O::TARGET_ICE_CREAM_CABINET:   return "ICE_CREAM_CABINET";
    case O::TARGET_DRINK_FRIDGE:        return "DRINK_FRIDGE";
    default: return "";
  }
}
bool parse_target(const std::string & s, uint8_t & out) {
  using O = robot_msgs::msg::OrderAction;
  if (s == "COFFEE_MACHINE")      { out = O::TARGET_COFFEE_MACHINE; return true; }
  if (s == "MERCHANDISE_CABINET") { out = O::TARGET_MERCHANDISE_CABINET; return true; }
  if (s == "ICE_CREAM_CABINET")   { out = O::TARGET_ICE_CREAM_CABINET; return true; }
  if (s == "DRINK_FRIDGE")        { out = O::TARGET_DRINK_FRIDGE; return true; }
  return false;
}

const char * action_type_to_str(uint8_t t) {
  using O = robot_msgs::msg::OrderAction;
  return t == O::ACTION_MAKE ? "MAKE" : "UNLOCK";
}
bool parse_action_type(const std::string & s, uint8_t & out) {
  using O = robot_msgs::msg::OrderAction;
  if (s == "MAKE")   { out = O::ACTION_MAKE; return true; }
  if (s == "UNLOCK") { out = O::ACTION_UNLOCK; return true; }
  return false;
}

const char * ice_to_str(uint8_t v) {
  using A = robot_msgs::msg::ActionParams;
  switch (v) {
    case A::ICE_NORMAL: return "NORMAL";
    case A::ICE_LESS:   return "LESS";
    case A::ICE_NO_ICE: return "NO_ICE";
    default: return "";
  }
}
uint8_t parse_ice(const std::string & s) {
  using A = robot_msgs::msg::ActionParams;
  if (s == "NORMAL") return A::ICE_NORMAL;
  if (s == "LESS")   return A::ICE_LESS;
  if (s == "NO_ICE") return A::ICE_NO_ICE;
  return A::ICE_NORMAL;
}

const char * temp_mode_to_str(uint8_t v) {
  using A = robot_msgs::msg::ActionParams;
  return v == A::TEMP_HOT ? "HOT" : "COLD";
}
uint8_t parse_temp_mode(const std::string & s) {
  using A = robot_msgs::msg::ActionParams;
  return s == "HOT" ? A::TEMP_HOT : A::TEMP_COLD;
}

const char * task_status_to_str(uint8_t s) {
  using T = robot_msgs::msg::TaskAction;
  switch (s) {
    case T::ST_QUEUED:     return "QUEUED";
    case T::ST_EXECUTING:  return "EXECUTING";
    case T::ST_PRODUCED:   return "PRODUCED";
    case T::ST_UNLOCKED:   return "UNLOCKED";
    case T::ST_DOOR_CLOSED:return "DOOR_CLOSED";
    case T::ST_PICKED_UP:  return "PICKED_UP";
    case T::ST_FAILED:     return "FAILED";
    case T::ST_CANCELLED:  return "CANCELLED";
    case T::ST_EXPIRED:    return "EXPIRED";
    default:               return "UNKNOWN";
  }
}

const char * ack_status_to_str(uint8_t s) {
  using A = robot_msgs::msg::CommandAck;
  switch (s) {
    case A::ACK_RECEIVED:  return "RECEIVED";
    case A::ACK_EXECUTING: return "EXECUTING";
    case A::ACK_SUCCESS:   return "SUCCESS";
    case A::ACK_FAILED:    return "FAILED";
    default:               return "FAILED";
  }
}

const char * query_result_to_str(uint8_t q) {
  using A = robot_msgs::msg::CommandAck;
  switch (q) {
    case A::QR_FOUND:       return "FOUND";
    case A::QR_NOT_FOUND:   return "NOT_FOUND";
    case A::QR_UNAVAILABLE: return "UNAVAILABLE";
    default: return "";
  }
}

const char * cancel_result_to_str(uint8_t r) {
  using C = robot_msgs::msg::CancelResult;
  switch (r) {
    case C::RESULT_CANCELLED:        return "CANCELLED";
    case C::RESULT_ALREADY_CANCELLED:return "ALREADY_CANCELLED";
    case C::RESULT_TOO_LATE:         return "TOO_LATE";
    case C::RESULT_UNKNOWN:          return "UNKNOWN";
    case C::RESULT_TOMBSTONED:       return "TOMBSTONED";
    default: return "UNKNOWN";
  }
}

const char * system_state_to_str(uint8_t s) {
  using C = robot_msgs::msg::CartState;
  switch (s) {
    case C::STATE_INIT:        return "INIT";
    case C::STATE_IDLE:        return "IDLE";
    case C::STATE_ORDERING:    return "ORDERING";
    case C::STATE_MAKING:      return "MAKING";
    case C::STATE_REMOTE_DRIVE:return "REMOTE_DRIVE";
    case C::STATE_OTA:         return "OTA";
    case C::STATE_FAULT:       return "FAULT";
    case C::STATE_OFFLINE:     return "OFFLINE";
    default: return "FAULT";
  }
}

const char * rfid_verify_to_str(uint8_t v) {
  using R = robot_msgs::msg::RfidInventory;
  switch (v) {
    case R::VR_MATCH:         return "MATCH";
    case R::VR_PARTIAL_MATCH: return "PARTIAL_MATCH";
    case R::VR_MISMATCH:      return "MISMATCH";
    default: return "MISMATCH";
  }
}
const char * rfid_diff_status_to_str(uint8_t s) {
  using R = robot_msgs::msg::RfidDiff;
  return s == R::STATUS_TAKEN ? "TAKEN" : "ADDED";
}

const char * alarm_level_to_str(uint8_t l) {
  using A = robot_msgs::msg::AlarmEvent;
  switch (l) {
    case A::LEVEL_INFO:     return "INFO";
    case A::LEVEL_WARNING:  return "WARNING";
    case A::LEVEL_CRITICAL: return "CRITICAL";
    default: return "INFO";
  }
}
const char * alarm_status_to_str(uint8_t s) {
  using A = robot_msgs::msg::AlarmEvent;
  return s == A::STATUS_ACTIVE ? "ACTIVE" : "CLEARED";
}

const char * device_cmd_to_str(uint8_t c) {
  using D = robot_msgs::msg::DeviceCommand;
  switch (c) {
    case D::CMD_SET_TEMPERATURE: return "SET_TEMPERATURE";
    case D::CMD_FORCE_UNLOCK:    return "FORCE_UNLOCK";
    case D::CMD_STOP:            return "STOP";
    case D::CMD_ENTER_REMOTE:    return "ENTER_REMOTE";
    case D::CMD_EXIT_REMOTE:     return "EXIT_REMOTE";
    case D::CMD_PARKING_BRAKE:   return "PARKING_BRAKE";
    case D::CMD_PARKING_RELEASE: return "PARKING_RELEASE";
    default: return "STOP";
  }
}
bool parse_device_cmd(const std::string & s, uint8_t & out) {
  using D = robot_msgs::msg::DeviceCommand;
  if (s == "SET_TEMPERATURE") { out = D::CMD_SET_TEMPERATURE; return true; }
  if (s == "FORCE_UNLOCK")    { out = D::CMD_FORCE_UNLOCK; return true; }
  if (s == "STOP")            { out = D::CMD_STOP; return true; }
  if (s == "ENTER_REMOTE")    { out = D::CMD_ENTER_REMOTE; return true; }
  if (s == "EXIT_REMOTE")     { out = D::CMD_EXIT_REMOTE; return true; }
  if (s == "SIM_ALARM_ON")    { out = D::CMD_SIM_ALARM_ON; return true; }
  if (s == "SIM_ALARM_OFF")   { out = D::CMD_SIM_ALARM_OFF; return true; }
  if (s == "PARKING_BRAKE")   { out = D::CMD_PARKING_BRAKE; return true; }
  if (s == "PARKING_RELEASE") { out = D::CMD_PARKING_RELEASE; return true; }
  return false;
}

const char * source_to_str(uint8_t s) {
  using P = robot_msgs::msg::PeripheralMaterial;
  switch (s) {
    case P::SOURCE_SENSOR:    return "SENSOR";
    case P::SOURCE_ESTIMATED: return "ESTIMATED";
    case P::SOURCE_RFID:      return "RFID";
    case P::SOURCE_MANUAL:    return "MANUAL";
    default: return "ESTIMATED";
  }
}

// 填充公共 header（cart_id 由调用方注入）
void fill_header(robot_msgs::msg::ProtocolHeader & h,
                 const std::string & msg_id, int64_t ts, const std::string & cart_id) {
  h.msg_id = msg_id;
  h.timestamp_ms = ts;
  h.protocol_version = kProtocolVersion;
  h.cart_id = cart_id;
}

// 解析单个 action.params（协议 2.2.1）
bool decode_action_params(const json & p, robot_msgs::msg::ActionParams & out, std::string & err) {
  using A = robot_msgs::msg::ActionParams;
  if (!p.is_object()) { err = "params not object"; return false; }
  // qty 必填 >=1
  int64_t qty = 0;
  if (!get_i64(p, "qty", qty, err)) return false;
  if (qty < 1) { err = "params.qty must be >= 1"; return false; }
  out.qty = static_cast<uint16_t>(qty);

  out.recipe_version = opt_str(p, "recipe_version");
  out.pickup_code = opt_str(p, "pickup_code");
  out.sugar = static_cast<uint8_t>(opt_i64(p, "sugar", 0));
  out.ice = parse_ice(opt_str(p, "ice"));
  out.cup_ml = static_cast<uint16_t>(opt_i64(p, "cup_ml", 0));
  out.temperature_mode = parse_temp_mode(opt_str(p, "temperature_mode"));
  out.duration_sec = static_cast<uint16_t>(opt_i64(p, "duration_sec", 0));
  out.transaction_id = opt_str(p, "transaction_id");

  auto it = p.find("authorized_rfid_list");
  if (it != p.end() && it->is_array()) {
    out.authorized_rfid_list.clear();
    for (const auto & e : *it) {
      if (e.is_string()) out.authorized_rfid_list.push_back(e.get<std::string>());
    }
  }
  return true;
}

}  // namespace

// ===========================================================================
// 下行解码
// ===========================================================================
bool decode_order_command(const json & j, const std::string & cart_id,
                          robot_msgs::msg::OrderCommand & out, std::string & err) {
  using O = robot_msgs::msg::OrderAction;
  if (!is_obj(j, err)) return false;

  std::string msg_id; int64_t ts = 0;
  if (!get_str(j, "msg_id", msg_id, err)) return false;
  if (!get_i64(j, "timestamp", ts, err)) return false;
  if (!get_str(j, "order_id", out.order_id, err)) return false;
  if (!get_str(j, "task_id", out.task_id, err)) return false;
  if (!get_i64(j, "expire_at", out.expire_at_ms, err)) return false;
  if (!get_str(j, "pickup_code", out.pickup_code, err)) return false;
  fill_header(out.header, msg_id, ts, cart_id);

  auto ait = j.find("actions");
  if (ait == j.end() || !ait->is_array() || ait->empty()) {
    err = "missing/empty field: actions"; return false;
  }
  out.actions.clear();
  for (const auto & a : *ait) {
    if (!a.is_object()) { err = "action item not object"; return false; }
    robot_msgs::msg::OrderAction act;
    if (!get_str(a, "action_id", act.action_id, err)) return false;
    if (!get_str(a, "order_item_id", act.order_item_id, err)) return false;
    if (!get_str(a, "sku", act.sku, err)) return false;
    std::string tgt;
    if (!get_str(a, "target", tgt, err)) return false;
    if (!parse_target(tgt, act.target)) { err = "invalid target: " + tgt; return false; }
    std::string atype;
    if (!get_str(a, "action_type", atype, err)) return false;
    if (!parse_action_type(atype, act.action_type)) { err = "invalid action_type: " + atype; return false; }
    act.module_id = opt_str(a, "module_id");
    act.cabinet_id = opt_str(a, "cabinet_id");
    auto pit = a.find("params");
    if (pit == a.end() || !pit->is_object()) { err = "missing field: params"; return false; }
    if (!decode_action_params(*pit, act.params, err)) return false;

    // 条件必填（协议 2.2.1 allOf）：咖啡机要 module_id；柜体类要 cabinet_id
    if (act.target == O::TARGET_COFFEE_MACHINE && act.module_id.empty()) {
      err = "coffee action missing module_id"; return false;
    }
    if ((act.target == O::TARGET_MERCHANDISE_CABINET ||
         act.target == O::TARGET_ICE_CREAM_CABINET ||
         act.target == O::TARGET_DRINK_FRIDGE) && act.cabinet_id.empty()) {
      err = "cabinet action missing cabinet_id"; return false;
    }
    out.actions.push_back(std::move(act));
  }
  return true;
}

bool decode_order_cancel(const json & j, const std::string & cart_id,
                         robot_msgs::msg::OrderCancel & out, std::string & err) {
  if (!is_obj(j, err)) return false;
  std::string msg_id; int64_t ts = 0;
  if (!get_str(j, "msg_id", msg_id, err)) return false;
  if (!get_i64(j, "timestamp", ts, err)) return false;
  if (!get_str(j, "task_id", out.task_id, err)) return false;
  std::string reason;
  if (!get_str(j, "reason", reason, err)) return false;
  if (reason == "CLOUD_CANCEL") out.reason = robot_msgs::msg::OrderCancel::REASON_CLOUD_CANCEL;
  else if (reason == "USER_CANCEL") out.reason = robot_msgs::msg::OrderCancel::REASON_USER_CANCEL;
  else { err = "invalid reason: " + reason; return false; }
  fill_header(out.header, msg_id, ts, cart_id);

  out.action_ids.clear();
  auto it = j.find("action_ids");
  if (it != j.end() && it->is_array()) {
    for (const auto & e : *it) {
      if (e.is_string()) out.action_ids.push_back(e.get<std::string>());
    }
  }
  return true;
}

bool decode_task_query(const json & j, const std::string & cart_id,
                       robot_msgs::msg::TaskQuery & out, std::string & err) {
  if (!is_obj(j, err)) return false;
  std::string msg_id; int64_t ts = 0;
  if (!get_str(j, "msg_id", msg_id, err)) return false;
  if (!get_i64(j, "timestamp", ts, err)) return false;
  if (!get_str(j, "task_id", out.task_id, err)) return false;
  fill_header(out.header, msg_id, ts, cart_id);
  return true;
}

bool decode_motion_command(const json & j, const std::string & cart_id,
                           robot_msgs::msg::MotionCommand & out, std::string & err) {
  if (!is_obj(j, err)) return false;
  std::string msg_id; int64_t ts = 0;
  if (!get_str(j, "msg_id", msg_id, err)) return false;
  if (!get_i64(j, "timestamp", ts, err)) return false;
  if (!get_str(j, "control_session_id", out.control_session_id, err)) return false;
  if (!get_u32(j, "seq", out.seq, err)) return false;
  if (out.seq < 1) { err = "seq must be >= 1"; return false; }
  if (!get_i64(j, "expire_at", out.expire_at_ms, err)) return false;
  // 速度：JSON number → float32
  auto lx = j.find("linear_x"), az = j.find("angular_z");
  if (lx == j.end() || lx->is_null() || !lx->is_number()) { err = "missing field: linear_x"; return false; }
  if (az == j.end() || az->is_null() || !az->is_number()) { err = "missing field: angular_z"; return false; }
  out.linear_x = lx->get<float>();
  out.angular_z = az->get<float>();
  if (out.linear_x < -1.39f || out.linear_x > 1.39f) { err = "linear_x out of range [-1.39,1.39]"; return false; }
  if (!get_bool(j, "enable", out.enable, err)) return false;
  fill_header(out.header, msg_id, ts, cart_id);
  return true;
}

bool decode_device_command(const json & j, const std::string & cart_id,
                           robot_msgs::msg::DeviceCommand & out, std::string & err) {
  using D = robot_msgs::msg::DeviceCommand;
  if (!is_obj(j, err)) return false;
  std::string msg_id; int64_t ts = 0;
  if (!get_str(j, "msg_id", msg_id, err)) return false;
  if (!get_i64(j, "timestamp", ts, err)) return false;
  if (!get_str(j, "operator_id", out.operator_id, err)) return false;
  if (!get_str(j, "target", out.target, err)) return false;
  if (!get_str(j, "module_id", out.module_id, err)) return false;
  // command 兼容两种下发格式：数字（如 5）或字符串名（如 "SIM_ALARM_ON" / "5"）。
  // 云端模拟器通常发数字，旧客户端/脚本可能发字符串名，两者都要支持。
  auto cit = j.find("command");
  if (cit == j.end() || cit->is_null()) { err = "missing field: command"; return false; }
  if (cit->is_number()) {
    out.command = static_cast<uint8_t>(cit->get<int>());
  } else if (cit->is_string()) {
    std::string cmd = cit->get<std::string>();
    if (!parse_device_cmd(cmd, out.command)) {
      try { out.command = static_cast<uint8_t>(std::stoi(cmd)); }  // 兼容 "5"
      catch (...) { err = "invalid command: " + cmd; return false; }
    }
  } else {
    err = "field not string or number: command"; return false;
  }
  // enable：UI 下发的目标状态（可选）。UI 每次操作连发 ON(5)+OFF(6) 一对，两条 enable 相同，
  // 设备端须以 enable 为准判断开/关。优先顶层 enable，其次 params.enable（模拟器
  // PARKING_BRAKE/PARKING_RELEASE 把 enable 放在 params 内）。均缺失时按 command 推导默认值。
  bool enable_present = false;
  auto eit = j.find("enable");
  if (eit != j.end() && eit->is_boolean()) {
    out.enable = eit->get<bool>();
    enable_present = true;
  }
  out.expire_at_ms = opt_i64(j, "expire_at", 0);
  fill_header(out.header, msg_id, ts, cart_id);

  auto pit = j.find("params");
  if (pit != j.end() && pit->is_object()) {
    const json & p = *pit;
    out.control_session_id = opt_str(p, "control_session_id");
    out.auth_ref = opt_str(p, "auth_ref");
    auto tt = p.find("target_temp");
    if (tt != p.end() && tt->is_number()) out.target_temp = tt->get<float>();
    std::string unit = opt_str(p, "unit");
    out.unit = (unit == "F") ? D::UNIT_F : D::UNIT_C;
    if (!enable_present) {
      auto pe = p.find("enable");
      if (pe != p.end() && pe->is_boolean()) {
        out.enable = pe->get<bool>();
        enable_present = true;
      }
    }
  }
  if (!enable_present) {
    out.enable = (out.command == D::CMD_SIM_ALARM_ON ||
                  out.command == D::CMD_PARKING_BRAKE);
  }
  // ENTER_REMOTE 条件必填（协议 2.2.5 allOf）
  if (out.command == D::CMD_ENTER_REMOTE) {
    if (out.expire_at_ms <= 0) { err = "ENTER_REMOTE missing expire_at"; return false; }
    if (out.control_session_id.empty()) { err = "ENTER_REMOTE missing params.control_session_id"; return false; }
    if (out.auth_ref.empty()) { err = "ENTER_REMOTE missing params.auth_ref"; return false; }
  }
  return true;
}

bool decode_voice_command(const json & j, const std::string & cart_id,
                          robot_msgs::msg::VoicePlay & out, std::string & err) {
  using V = robot_msgs::msg::VoicePlay;
  if (!is_obj(j, err)) return false;
  std::string msg_id; int64_t ts = 0;
  if (!get_str(j, "msg_id", msg_id, err)) return false;
  if (!get_i64(j, "timestamp", ts, err)) return false;
  // text 必填且非空：云端自定义语音走 TTS
  if (!get_str(j, "text", out.text, err)) return false;
  if (out.text.empty()) { err = "text must not be empty"; return false; }
  // priority：可选字符串 HIGH/NORMAL/ALARM，缺失默认 NORMAL
  std::string pri = opt_str(j, "priority");
  if (pri == "HIGH") out.priority = V::PRIORITY_HIGH;
  else if (pri == "ALARM") out.priority = V::PRIORITY_ALARM;
  else out.priority = V::PRIORITY_NORMAL;
  // volume / speaker：可选，0 表示未设置（车端 driver_audio 用默认）
  out.volume = static_cast<uint8_t>(opt_i64(j, "volume", 0));
  out.speaker = static_cast<int32_t>(opt_i64(j, "speaker", 0));
  // device_index：可选，双语音设备路由；缺失默认 0（旧单设备行为兼容）
  out.device_index = static_cast<uint8_t>(opt_i64(j, "device_index", 0));
  out.audio_uri.clear();
  fill_header(out.header, msg_id, ts, cart_id);
  return true;
}

// =============================================================================
// cmd/voice_config — 语音库 CRUD + 设备管理（8 种大写 action，协议 §2.2.5.5）
// =============================================================================
bool decode_voice_library_command(const json & j, const std::string & cart_id,
                                  robot_msgs::msg::VoiceLibraryCommand & out,
                                  std::string & err) {
  using V = robot_msgs::msg::VoiceLibraryCommand;
  using Item = robot_msgs::msg::VoiceLibraryItem;
  using Dev = robot_msgs::msg::VoiceLibraryDevice;

  if (!is_obj(j, err)) return false;
  std::string msg_id; int64_t ts = 0;
  if (!get_str(j, "msg_id", msg_id, err)) return false;
  if (!get_i64(j, "timestamp", ts, err)) return false;
  std::string action;
  if (!get_str(j, "action", action, err)) return false;

  // ---- action → msg 常量映射 ----
  auto & m = out;
  if      (action == V::ACTION_QUERY)         m.action = V::ACTION_QUERY;
  else if (action == V::ACTION_ADD)           m.action = V::ACTION_ADD;
  else if (action == V::ACTION_UPDATE)        m.action = V::ACTION_UPDATE;
  else if (action == V::ACTION_DELETE)        m.action = V::ACTION_DELETE;
  else if (action == V::ACTION_REPLACE)       m.action = V::ACTION_REPLACE;
  else if (action == V::ACTION_ADD_DEVICE)    m.action = V::ACTION_ADD_DEVICE;
  else if (action == V::ACTION_UPDATE_DEVICE)  m.action = V::ACTION_UPDATE_DEVICE;
  else if (action == V::ACTION_DELETE_DEVICE)  m.action = V::ACTION_DELETE_DEVICE;
  else { err = "invalid action: " + action; return false; }

  m.operator_id = opt_str(j, "operator_id");
  m.device_index = static_cast<uint8_t>(opt_i64(j, "device_index", 0));

  // ---- 解析 item（ADD/UPDATE/DELETE）----
  // mask：记录 JSON 中显式提供的字段（UPDATE 部分更新用，避免未传字段被默认值清空）
  auto parse_item = [](const json & p, std::string & e, Item & out2, uint32_t & mask) -> bool {
    mask = 0;
    if (!p.is_object()) { e = "item not object"; return false; }
    auto it_id = p.find("id");
    if (it_id != p.end() && !it_id->is_null() && it_id->is_number_integer())
      out2.id = it_id->get<int>();
    auto di_it = p.find("device_index");
    if (di_it != p.end() && !di_it->is_null() && di_it->is_number_integer()) {
      out2.device_index = static_cast<uint8_t>(di_it->get<int64_t>());
      mask |= V::ITEM_FIELD_DEVICE_INDEX;
    }
    auto sc_it = p.find("scene");
    if (sc_it != p.end() && !sc_it->is_null() && sc_it->is_string()) {
      out2.scene = sc_it->get<std::string>();
      mask |= V::ITEM_FIELD_SCENE;
    }
    auto tx_it = p.find("text");
    if (tx_it != p.end() && !tx_it->is_null() && tx_it->is_string()) {
      out2.text = tx_it->get<std::string>();
      mask |= V::ITEM_FIELD_TEXT;
    }
    auto sp_it = p.find("speaker");
    if (sp_it != p.end() && !sp_it->is_null() && sp_it->is_number_integer()) {
      out2.speaker = static_cast<int32_t>(sp_it->get<int64_t>());
      mask |= V::ITEM_FIELD_SPEAKER;
    }
    auto vo_it = p.find("volume");
    if (vo_it != p.end() && !vo_it->is_null() && vo_it->is_number_integer()) {
      out2.volume = static_cast<uint8_t>(vo_it->get<int64_t>());
      mask |= V::ITEM_FIELD_VOLUME;
    }
    auto en_it = p.find("enabled");
    if (en_it != p.end() && !en_it->is_null() && en_it->is_boolean()) {
      out2.enabled = en_it->get<bool>();
      mask |= V::ITEM_FIELD_ENABLED;
    }
    auto so_it = p.find("sort_order");
    if (so_it != p.end() && !so_it->is_null() && so_it->is_number_integer()) {
      out2.sort_order = static_cast<int32_t>(so_it->get<int64_t>());
      mask |= V::ITEM_FIELD_SORT_ORDER;
    }
    return true;
  };

  // ---- 解析 device（ADD_DEVICE/UPDATE_DEVICE/DELETE_DEVICE）----
  auto parse_device = [](const json & p, std::string & e, Dev & out2, uint32_t & mask) -> bool {
    mask = 0;
    if (!p.is_object()) { e = "device not object"; return false; }
    auto di_it = p.find("device_index");
    if (di_it != p.end() && !di_it->is_null() && di_it->is_number_integer())
      out2.device_index = static_cast<uint8_t>(di_it->get<int64_t>());
    auto nm_it = p.find("name");
    if (nm_it != p.end() && !nm_it->is_null() && nm_it->is_string()) {
      out2.name = nm_it->get<std::string>();
      mask |= V::DEVICE_FIELD_NAME;
    }
    // port / baudrate 是硬件固定映射（port=device_index→cart_485_port(idx+2)，baudrate=9600），云端不可配置
    auto sp_it = p.find("default_speaker");
    if (sp_it != p.end() && !sp_it->is_null() && sp_it->is_number_integer()) {
      out2.default_speaker = static_cast<int32_t>(sp_it->get<int64_t>());
      mask |= V::DEVICE_FIELD_DEFAULT_SPEAKER;
    }
    auto vo_it = p.find("default_volume");
    if (vo_it != p.end() && !vo_it->is_null() && vo_it->is_number_integer()) {
      out2.default_volume = static_cast<uint8_t>(vo_it->get<int64_t>());
      mask |= V::DEVICE_FIELD_DEFAULT_VOLUME;
    }
    auto tm_it = p.find("timeout");
    if (tm_it != p.end() && !tm_it->is_null() && tm_it->is_number()) {
      out2.timeout = tm_it->get<float>();
      mask |= V::DEVICE_FIELD_TIMEOUT;
    }
    auto im_it = p.find("inter_msg_ms");
    if (im_it != p.end() && !im_it->is_null() && im_it->is_number_integer()) {
      out2.inter_msg_ms = static_cast<int32_t>(im_it->get<int64_t>());
      mask |= V::DEVICE_FIELD_INTER_MSG_MS;
    }
    auto en_it = p.find("enabled");
    if (en_it != p.end() && !en_it->is_null() && en_it->is_boolean()) {
      out2.enabled = en_it->get<bool>();
      mask |= V::DEVICE_FIELD_ENABLED;
    }
    return true;
  };

  // ---- 按 action 解析 payload（action 是 string，不能 switch）----
  if (m.action == V::ACTION_ADD) {
    auto pit = j.find("item");
    if (pit == j.end() || pit->is_null()) { err = "ADD: missing item"; return false; }
    uint32_t mask = 0;
    Item it; if (!parse_item(*pit, err, it, mask)) return false;
    if (it.scene.empty() || it.text.empty()) { err = "ADD: item.scene/text required"; return false; }
    out.item = it;
  } else if (m.action == V::ACTION_UPDATE) {
    auto pit = j.find("item");
    if (pit == j.end() || pit->is_null()) { err = "UPDATE: missing item"; return false; }
    uint32_t mask = 0;
    Item it; if (!parse_item(*pit, err, it, mask)) return false;
    if (it.id <= 0) { err = "UPDATE: item.id required"; return false; }
    out.item = it;
    out.item_fields_mask = mask;  // 部分字段掩码：driver_audio 只覆盖显式提供的字段
  } else if (m.action == V::ACTION_DELETE) {
    auto pit = j.find("item");
    if (pit == j.end() || pit->is_null()) { err = "DELETE: missing item"; return false; }
    uint32_t mask = 0;
    Item it; if (!parse_item(*pit, err, it, mask)) return false;
    if (it.id <= 0) { err = "DELETE: item.id required"; return false; }
    out.item = it;
  } else if (m.action == V::ACTION_REPLACE) {
    auto ait = j.find("items");
    if (ait == j.end() || ait->is_null() || !ait->is_array()) {
      err = "REPLACE: items[] required (even empty)"; return false;
    }
    for (const auto & e : *ait) {
      uint32_t mask = 0;
      Item it; if (!parse_item(e, err, it, mask)) return false;
      out.items.push_back(std::move(it));
    }
  } else if (m.action == V::ACTION_ADD_DEVICE) {
    auto dit = j.find("device");
    if (dit == j.end() || dit->is_null()) { err = "ADD_DEVICE: missing device"; return false; }
    uint32_t dmask = 0;
    Dev d; if (!parse_device(*dit, err, d, dmask)) return false;
    out.device = d;
  } else if (m.action == V::ACTION_UPDATE_DEVICE) { auto dit = j.find("device");
    if (dit == j.end() || dit->is_null()) { err = "UPDATE_DEVICE: missing device"; return false; }
    uint32_t dmask = 0;
    Dev d; if (!parse_device(*dit, err, d, dmask)) return false;
    out.device = d;
    out.device_fields_mask = dmask;
  } else if (m.action == V::ACTION_DELETE_DEVICE) {
    auto dit = j.find("device");
    if (dit == j.end() || dit->is_null()) { err = "DELETE_DEVICE: missing device"; return false; }
    uint32_t dmask = 0;
    Dev d; if (!parse_device(*dit, err, d, dmask)) return false;
    out.device = d;
  }
  // ACTION_QUERY 无额外字段，无需解析

  fill_header(out.header, msg_id, ts, cart_id);
  return true;
}

bool decode_config_update(const json & j, const std::string & cart_id,
                          robot_msgs::msg::ConfigUpdate & out, std::string & err) {
  if (!is_obj(j, err)) return false;
  std::string msg_id; int64_t ts = 0;
  if (!get_str(j, "msg_id", msg_id, err)) return false;
  if (!get_i64(j, "timestamp", ts, err)) return false;
  if (!get_str(j, "config_id", out.config_id, err)) return false;
  if (!get_str(j, "version", out.version, err)) return false;
  std::string action;
  if (!get_str(j, "action", action, err)) return false;
  if (action == "UPDATE") out.action = robot_msgs::msg::ConfigUpdate::ACTION_UPDATE;
  else if (action == "ROLLBACK") out.action = robot_msgs::msg::ConfigUpdate::ACTION_ROLLBACK;
  else { err = "invalid action: " + action; return false; }
  auto pit = j.find("payload");
  if (pit == j.end() || pit->is_null() || !pit->is_object()) { err = "missing field: payload"; return false; }
  out.payload_json = pit->dump();
  if (!get_str(j, "checksum", out.checksum, err)) return false;
  fill_header(out.header, msg_id, ts, cart_id);
  return true;
}

bool decode_time_sync_response(const json & j, const std::string & cart_id,
                               robot_msgs::msg::TimeSyncResponse & out, std::string & err) {
  if (!is_obj(j, err)) return false;
  std::string msg_id;
  if (!get_str(j, "msg_id", msg_id, err)) return false;
  if (!get_i64(j, "t1", out.t1, err)) return false;
  if (!get_i64(j, "t2", out.t2, err)) return false;
  if (!get_i64(j, "t3", out.t3, err)) return false;
  if (!get_i64(j, "server_time_utc", out.server_time_utc, err)) return false;
  if (!get_str(j, "timezone_offset", out.timezone_offset, err)) return false;
  if (!get_str(j, "timezone_id", out.timezone_id, err)) return false;
  // t4 由 L3 节点在收到响应的瞬间回填（车端接收时刻）
  out.t4 = 0;
  fill_header(out.header, msg_id, 0, cart_id);  // timestamp 留空，由节点填接收时刻
  return true;
}

// ===========================================================================
// 上行编码
// ===========================================================================
json encode_command_ack(const robot_msgs::msg::CommandAck & a) {
  json j;
  j["msg_id"] = a.header.msg_id;
  j["timestamp"] = a.header.timestamp_ms;
  j["ack_msg_id"] = a.ack_msg_id;
  j["ack_topic"] = a.ack_topic;
  j["status"] = ack_status_to_str(a.status);
  j["error_code"] = str_or_null(a.error_code);
  if (!a.task_id.empty()) j["task_id"] = a.task_id;
  if (a.query_result != robot_msgs::msg::CommandAck::QR_NONE)
    j["query_result"] = query_result_to_str(a.query_result);
  if (a.retryable) j["retryable"] = true;
  if (a.unexecuted) j["unexecuted"] = true;
  // cancel_results：仅取消场景携带；空数组也按协议示例输出（取消 ACK）
  if (a.ack_topic == "cmd/cancel" || !a.cancel_results.empty()) {
    json arr = json::array();
    for (const auto & cr : a.cancel_results) {
      json o;
      o["action_id"] = str_or_null(cr.action_id);
      o["result"] = cancel_result_to_str(cr.result);
      o["unexecuted"] = cr.unexecuted;
      arr.push_back(std::move(o));
    }
    j["cancel_results"] = std::move(arr);
  }
  return j;
}

json encode_task_event(const robot_msgs::msg::TaskEvent & e) {
  json j;
  j["msg_id"] = e.header.msg_id;
  j["timestamp"] = e.header.timestamp_ms;
  j["task_id"] = e.task_id;
  j["event_version"] = e.event_version;
  if (!e.order_id.empty()) j["order_id"] = e.order_id;
  if (!e.query_msg_id.empty()) j["query_msg_id"] = e.query_msg_id;
  json actions = json::array();
  for (const auto & a : e.actions) {
    json o;
    o["action_id"] = a.action_id;
    o["order_item_id"] = a.order_item_id;
    o["sku"] = a.sku;
    o["status"] = task_status_to_str(a.status);
    o["requested_qty"] = a.requested_qty;
    o["success_qty"] = a.success_qty;
    o["failed_qty"] = a.failed_qty;
    o["cancelled_qty"] = a.cancelled_qty;
    o["pending_qty"] = a.pending_qty;
    o["unknown_qty"] = a.unknown_qty;
    o["is_final"] = a.is_final;
    o["unexecuted"] = a.unexecuted;
    o["pickup_code"] = str_or_null(a.pickup_code);
    o["cabinet_id"] = str_or_null(a.cabinet_id);
    o["cabinet_label"] = str_or_null(a.cabinet_label);
    o["assigned_slot"] = str_or_null(a.assigned_slot);
    o["transaction_id"] = str_or_null(a.transaction_id);
    o["progress"] = (a.progress < 0) ? json(nullptr) : json(a.progress);
    o["stage"] = str_or_null(a.stage);
    o["estimated_remaining_sec"] = (a.estimated_remaining_sec < 0) ? json(nullptr) : json(a.estimated_remaining_sec);
    o["error_code"] = str_or_null(a.error_code);
    actions.push_back(std::move(o));
  }
  j["actions"] = std::move(actions);
  return j;
}

json encode_cart_state(const robot_msgs::msg::CartState & s) {
  using C = robot_msgs::msg::CartState;
  // LWT 小报文：OFFLINE 只输出 4 个字段（协议 2.2.13）
  if (s.system_state == C::STATE_OFFLINE) {
    json j;
    j["msg_id"] = s.header.msg_id;
    j["timestamp"] = s.header.timestamp_ms;
    j["cart_id"] = s.cart_id;
    j["system_state"] = "OFFLINE";
    return j;
  }

  json j;
  j["msg_id"] = s.header.msg_id;
  j["timestamp"] = s.header.timestamp_ms;
  j["cart_id"] = s.cart_id;
  j["system_state"] = system_state_to_str(s.system_state);

  json bat;
  bat["soc"] = s.battery.soc;
  bat["voltage"] = s.battery.voltage;
  bat["current_a"] = s.battery.current_a;
  bat["temperature"] = s.battery.temperature;
  bat["is_charging"] = s.battery.is_charging;
  bat["health"] = s.battery.health;
  bat["source"] = s.battery.source;
  j["battery"] = std::move(bat);

  json inv = json::array();
  for (const auto & m : s.inventory) {
    json o;
    o["module_id"] = m.module_id;
    json mats = json::array();
    for (const auto & mat : m.materials) {
      json mo;
      mo["material_id"] = mat.material_id;
      mo["qty"] = mat.qty;
      mo["unit"] = mat.unit;
      mo["source"] = source_to_str(mat.source);
      mats.push_back(std::move(mo));
    }
    if (!mats.empty()) o["materials"] = std::move(mats);
    if (m.temperature > -127.0f) o["temperature"] = m.temperature;
    if (!m.door_status.empty()) o["door_status"] = m.door_status;
    o["online"] = m.online;
    json skus = json::array();
    for (const auto & sk : m.sku_stock) {
      json so;
      so["sku"] = sk.sku;
      so["qty"] = sk.qty;
      so["source"] = source_to_str(sk.source);
      skus.push_back(std::move(so));
    }
    if (!skus.empty()) o["sku_stock"] = std::move(skus);
    inv.push_back(std::move(o));
  }
  j["inventory"] = std::move(inv);

  if (s.location.valid) {
    json loc;
    loc["latitude"] = s.location.latitude;
    loc["longitude"] = s.location.longitude;
    j["location"] = std::move(loc);
  } else {
    j["location"] = nullptr;
  }

  json ch;
  ch["online"] = s.chassis.online;
  ch["estop"] = s.chassis.estop;
  j["chassis"] = std::move(ch);

  json per = json::array();
  for (const auto & p : s.peripherals) {
    json o;
    o["module_id"] = p.module_id;
    o["online"] = p.online;
    per.push_back(std::move(o));
  }
  j["peripherals"] = std::move(per);
  return j;
}

json encode_rfid_inventory(const robot_msgs::msg::RfidInventory & r) {
  json j;
  j["msg_id"] = r.header.msg_id;
  j["timestamp"] = r.header.timestamp_ms;
  j["task_id"] = r.task_id;
  j["action_id"] = r.action_id;
  j["transaction_id"] = r.transaction_id;
  j["cabinet_id"] = r.cabinet_id;
  j["baseline_tags"] = r.baseline_tags;
  j["current_tags"] = r.current_tags;
  json diffs = json::array();
  for (const auto & d : r.diff_tags) {
    json o;
    o["rfid_code"] = d.rfid_code;
    o["status"] = rfid_diff_status_to_str(d.status);
    diffs.push_back(std::move(o));
  }
  j["diff_tags"] = std::move(diffs);
  j["verification_result"] = rfid_verify_to_str(r.verification_result);
  // 协议 JSON Schema 要求 action_ids minItems=1 且每项 minLength=1；
  // 语义上 action_ids 列出同柜全部关联动作，action_id 是组内主动作（应包含其中）。
  // 这里统一：过滤空串、去重，并保证主动作在集合内；上游（旧 mock/异常聚合）
  // 给空数组时用 action_id 兜底，保证云端报文始终通过 Schema 校验。
  json action_ids = json::array();
  auto append_aid = [&action_ids](const std::string & aid) {
    if (aid.empty()) return;
    for (const auto & existing : action_ids) {
      if (existing.get<std::string>() == aid) return;
    }
    action_ids.push_back(aid);
  };
  for (const auto & aid : r.action_ids) append_aid(aid);
  append_aid(r.action_id);
  j["action_ids"] = std::move(action_ids);
  j["is_final"] = r.is_final;
  return j;
}

json encode_alarm_event(const robot_msgs::msg::AlarmEvent & a) {
  json j;
  j["msg_id"] = a.header.msg_id;
  j["timestamp"] = a.header.timestamp_ms;
  j["alarm_id"] = a.alarm_id;
  j["module_id"] = a.module_id;
  j["level"] = alarm_level_to_str(a.level);
  j["code"] = a.code;
  j["status"] = alarm_status_to_str(a.status);
  j["message"] = a.message;
  return j;
}

json encode_time_sync_request(const robot_msgs::msg::TimeSyncRequest & r) {
  json j;
  j["msg_id"] = r.header.msg_id;
  j["t1"] = r.t1;
  return j;
}

// ===========================================================================
// voice/library 上行：车端语音库全量上报（devices[] + items[]，协议 §3.3.4）
// ===========================================================================
json encode_voice_library_report(const robot_msgs::msg::VoiceLibraryReport & r) {
  json j;
  j["msg_id"] = r.header.msg_id;
  j["timestamp"] = r.header.timestamp_ms;
  j["cart_id"] = r.header.cart_id;
  j["devices"] = json::array();
  for (const auto & d : r.devices) {
    json dj;
    dj["device_index"] = d.device_index;
    dj["name"] = str_or_null(d.name);
    // port / baudrate 硬编码映射，不上报云端
    dj["default_speaker"] = d.default_speaker;
    dj["default_volume"] = d.default_volume;
    dj["timeout"] = d.timeout;
    dj["inter_msg_ms"] = d.inter_msg_ms;
    dj["enabled"] = d.enabled;
    j["devices"].push_back(std::move(dj));
  }
  j["items"] = json::array();
  for (const auto & it : r.items) {
    json ij;
    ij["id"] = it.id;
    ij["device_index"] = it.device_index;
    ij["scene"] = it.scene;
    ij["text"] = it.text;
    ij["speaker"] = (it.speaker == 0) ? json(nullptr) : json(it.speaker);
    ij["volume"] = (it.volume == 0) ? json(nullptr) : json(static_cast<int>(it.volume));
    ij["enabled"] = it.enabled;
    ij["sort_order"] = it.sort_order;
    ij["updated_at"] = it.updated_at;
    j["items"].push_back(std::move(ij));
  }
  return j;
}

// ===========================================================================
// 局域网 local/* 编解码（协议 v1.3 §3）
// ===========================================================================
static const char * localui_state_to_str(uint8_t s) {
  using L = robot_msgs::msg::LocalUiStatus;
  switch (s) {
    case L::STATE_INIT:         return "INIT";
    case L::STATE_IDLE:         return "IDLE";
    case L::STATE_ORDERING:     return "ORDERING";
    case L::STATE_MAKING:       return "MAKING";
    case L::STATE_REMOTE_DRIVE: return "REMOTE_DRIVE";
    case L::STATE_OTA:          return "OTA";
    case L::STATE_FAULT:        return "FAULT";
    default: return "IDLE";
  }
}

json encode_local_cart_status(const robot_msgs::msg::LocalUiStatus & s) {
  json j;
  j["msg_id"] = s.header.msg_id;
  j["timestamp"] = s.header.timestamp_ms;
  j["state"] = localui_state_to_str(s.state);
  j["message"] = s.message;
  return j;
}

// local/time/sync：复用 TimeSyncResponse，只输出展示所需的 5 个字段（协议 3.2.6）
json encode_local_time_sync(const robot_msgs::msg::TimeSyncResponse & r) {
  json j;
  j["msg_id"] = r.header.msg_id;
  j["timestamp"] = r.header.timestamp_ms;
  j["server_time_utc"] = r.server_time_utc;
  j["timezone_offset"] = r.timezone_offset;
  j["timezone_id"] = r.timezone_id;
  return j;
}

bool decode_local_order_start(const json & j,
                              robot_msgs::msg::LocalOrderStart & out, std::string & err) {
  if (!is_obj(j, err)) return false;
  std::string msg_id; int64_t ts = 0;
  if (!get_str(j, "msg_id", msg_id, err)) return false;
  if (!get_i64(j, "timestamp", ts, err)) return false;
  if (!get_str(j, "session_id", out.session_id, err)) return false;
  fill_header(out.header, msg_id, ts, "");
  return true;
}

bool decode_local_order_cancel(const json & j,
                               robot_msgs::msg::LocalOrderCancel & out, std::string & err) {
  if (!is_obj(j, err)) return false;
  std::string msg_id; int64_t ts = 0;
  if (!get_str(j, "msg_id", msg_id, err)) return false;
  if (!get_i64(j, "timestamp", ts, err)) return false;
  if (!get_str(j, "session_id", out.session_id, err)) return false;
  out.order_id = opt_str(j, "order_id");
  std::string reason;
  if (!get_str(j, "reason", reason, err)) return false;
  using L = robot_msgs::msg::LocalOrderCancel;
  if (reason == "USER_CANCEL") out.reason = L::REASON_USER_CANCEL;
  else if (reason == "TIMEOUT") out.reason = L::REASON_TIMEOUT;
  else { err = "invalid reason: " + reason; return false; }
  fill_header(out.header, msg_id, ts, "");
  return true;
}

bool decode_local_ui_heartbeat(const json & j,
                               robot_msgs::msg::LocalUiHeartbeat & out, std::string & err) {
  if (!is_obj(j, err)) return false;
  std::string msg_id; int64_t ts = 0;
  if (!get_str(j, "msg_id", msg_id, err)) return false;
  if (!get_i64(j, "timestamp", ts, err)) return false;
  std::string status;
  if (!get_str(j, "status", status, err)) return false;
  if (status != "ALIVE") { err = "invalid heartbeat status: " + status; return false; }
  out.status = status;
  fill_header(out.header, msg_id, ts, "");
  return true;
}

}  // namespace core
}  // namespace service_cloud_comm
