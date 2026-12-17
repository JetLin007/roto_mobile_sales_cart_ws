#ifndef SERVICE_CLOUD_COMM_CORE_CLOUD_CODEC_HPP_
#define SERVICE_CLOUD_COMM_CORE_CLOUD_CODEC_HPP_

#include <string>

#include <nlohmann/json.hpp>

#include "robot_msgs/msg/order_command.hpp"
#include "robot_msgs/msg/order_cancel.hpp"
#include "robot_msgs/msg/task_query.hpp"
#include "robot_msgs/msg/motion_command.hpp"
#include "robot_msgs/msg/device_command.hpp"
#include "robot_msgs/msg/voice_play.hpp"
#include "robot_msgs/msg/config_update.hpp"
#include "robot_msgs/msg/time_sync_response.hpp"
#include "robot_msgs/msg/time_sync_request.hpp"
#include "robot_msgs/msg/command_ack.hpp"
#include "robot_msgs/msg/task_event.hpp"
#include "robot_msgs/msg/cart_state.hpp"
#include "robot_msgs/msg/rfid_inventory.hpp"
#include "robot_msgs/msg/alarm_event.hpp"
#include "robot_msgs/msg/local_ui_status.hpp"
#include "robot_msgs/msg/local_order_start.hpp"
#include "robot_msgs/msg/local_order_cancel.hpp"
#include "robot_msgs/msg/local_ui_heartbeat.hpp"
#include "robot_msgs/msg/voice_library_command.hpp"
#include "robot_msgs/msg/voice_library_report.hpp"

namespace service_cloud_comm {
namespace core {

// =============================================================================
// 云端协议编解码（协议 v1.3 §2.2 全部主题）
// -----------------------------------------------------------------------------
// 纯 C++17 + robot_msgs（不含 rclcpp），可脱离 ROS 单测。
// 与 ota_codec 并列：ota_codec 只管 OTA；本模块覆盖订单/查询/取消/运动/
// 设备/配置/对时/ACK/任务事件/状态/RFID/告警 的 JSON <-> robot_msgs 转换，
// 是 L3 通信层唯一的字段口径入口。
//
// 公共约定：
//   - 所有时间戳为 UTC 毫秒（架构 P10），JSON 字段名 "timestamp"。
//   - 下行 payload 不含整车标识，cart_id 由 L3 节点注入 header.cart_id。
//   - 解码返回 false 时 err 说明缺失/非法字段，调用方应丢弃该条并记日志，
//     不得把半成品指令下发给业务节点。
//   - "空=null" 语义：ROS 侧用空字符串表示 null；编码时空串→JSON null，
//     解码时 JSON null/缺省→空串。
// =============================================================================

// -----------------------------------------------------------------------------
// 下行（Cloud → RK）：JSON -> robot_msgs
// -----------------------------------------------------------------------------
bool decode_order_command(const nlohmann::json & j, const std::string & cart_id,
                          robot_msgs::msg::OrderCommand & out, std::string & err);

bool decode_order_cancel(const nlohmann::json & j, const std::string & cart_id,
                         robot_msgs::msg::OrderCancel & out, std::string & err);

bool decode_task_query(const nlohmann::json & j, const std::string & cart_id,
                       robot_msgs::msg::TaskQuery & out, std::string & err);

bool decode_motion_command(const nlohmann::json & j, const std::string & cart_id,
                           robot_msgs::msg::MotionCommand & out, std::string & err);

bool decode_device_command(const nlohmann::json & j, const std::string & cart_id,
                           robot_msgs::msg::DeviceCommand & out, std::string & err);

bool decode_voice_command(const nlohmann::json & j, const std::string & cart_id,
                          robot_msgs::msg::VoicePlay & out, std::string & err);

// cmd/voice_config 下行：语音库 CRUD + 设备管理（8 种大写 action）
bool decode_voice_library_command(const nlohmann::json & j, const std::string & cart_id,
                                  robot_msgs::msg::VoiceLibraryCommand & out, std::string & err);

bool decode_config_update(const nlohmann::json & j, const std::string & cart_id,
                          robot_msgs::msg::ConfigUpdate & out, std::string & err);

bool decode_time_sync_response(const nlohmann::json & j, const std::string & cart_id,
                               robot_msgs::msg::TimeSyncResponse & out, std::string & err);

// -----------------------------------------------------------------------------
// 上行（RK → Cloud）：robot_msgs -> JSON
// -----------------------------------------------------------------------------
nlohmann::json encode_command_ack(const robot_msgs::msg::CommandAck & a);

// task/event 与 local/task/event 共用同一结构（协议 §3.2.2）
nlohmann::json encode_task_event(const robot_msgs::msg::TaskEvent & e);

// state/report：system_state==OFFLINE 时只输出 LWT 小 JSON
// （msg_id/timestamp/cart_id/system_state），其余字段一律不输出。
nlohmann::json encode_cart_state(const robot_msgs::msg::CartState & s);

nlohmann::json encode_rfid_inventory(const robot_msgs::msg::RfidInventory & r);

nlohmann::json encode_alarm_event(const robot_msgs::msg::AlarmEvent & a);

nlohmann::json encode_time_sync_request(const robot_msgs::msg::TimeSyncRequest & r);

// voice/library 上行：车端语音库全量上报（devices[] + items[]）
nlohmann::json encode_voice_library_report(const robot_msgs::msg::VoiceLibraryReport & r);

// =============================================================================
// 局域网协议编解码（协议 v1.3 §3 六条 local/* 主题）
// -----------------------------------------------------------------------------
// 上行（主控 → APK）：
//   encode_local_cart_status  -> local/cart/status（裁剪版，仅 state/message）
//   encode_task_event         -> local/task/event（与 WAN 同构，复用上面函数）
//   encode_local_time_sync    -> local/time/sync
// 下行（APK → 主控）：
//   decode_local_order_start  <- local/order/start
//   decode_local_order_cancel <- local/order/cancel
//   decode_local_ui_heartbeat <- local/ui/heartbeat
// =============================================================================
nlohmann::json encode_local_cart_status(const robot_msgs::msg::LocalUiStatus & s);
nlohmann::json encode_local_time_sync(const robot_msgs::msg::TimeSyncResponse & r);

bool decode_local_order_start(const nlohmann::json & j,
                              robot_msgs::msg::LocalOrderStart & out, std::string & err);
bool decode_local_order_cancel(const nlohmann::json & j,
                               robot_msgs::msg::LocalOrderCancel & out, std::string & err);
bool decode_local_ui_heartbeat(const nlohmann::json & j,
                               robot_msgs::msg::LocalUiHeartbeat & out, std::string & err);

}  // namespace core
}  // namespace service_cloud_comm

#endif  // SERVICE_CLOUD_COMM_CORE_CLOUD_CODEC_HPP_
