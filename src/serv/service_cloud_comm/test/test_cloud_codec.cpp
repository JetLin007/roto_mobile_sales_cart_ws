// 契约单测：钉住 v1.3 非 OTA 主题的 JSON <-> robot_msgs 字段口径。
// 覆盖：下行解码的必填/枚举/条件必填校验，上行编码的 null 语义与 LWT 裁剪。
#include <gtest/gtest.h>

#include <nlohmann/json.hpp>

#include "service_cloud_comm/core/cloud_codec.hpp"

using nlohmann::json;
using namespace service_cloud_comm::core;

namespace {
constexpr const char * kCart = "cart-0000001";
}  // namespace

// ===========================================================================
// 下行解码
// ===========================================================================
TEST(CloudCodecDecode, OrderCommandValidMultiAction) {
  json j = json::parse(R"({
    "msg_id": "m1", "timestamp": 1794535200000,
    "order_id": "ORD-001", "task_id": "TASK-001",
    "expire_at": 1794535260000, "pickup_code": "0088",
    "actions": [
      {"action_id":"ACT-001","order_item_id":"ITEM-001","sku":"COFFEE_LATTE_L_HOT",
       "target":"COFFEE_MACHINE","module_id":"COFFEE-01","action_type":"MAKE",
       "params":{"recipe_version":"v2.1","pickup_code":"0088","qty":1,"sugar":1,"ice":"LESS","cup_ml":400}},
      {"action_id":"ACT-002","order_item_id":"ITEM-002","sku":"MERCH_CUP_01",
       "target":"MERCHANDISE_CABINET","cabinet_id":"MERCH-01","action_type":"UNLOCK",
       "params":{"qty":1,"duration_sec":30,"transaction_id":"TXN-001","authorized_rfid_list":["RFID_01"]}}
    ]
  })");

  robot_msgs::msg::OrderCommand out;
  std::string err;
  ASSERT_TRUE(decode_order_command(j, kCart, out, err)) << err;
  EXPECT_EQ(out.order_id, "ORD-001");
  EXPECT_EQ(out.task_id, "TASK-001");
  EXPECT_EQ(out.pickup_code, "0088");
  EXPECT_EQ(out.expire_at_ms, 1794535260000);
  EXPECT_EQ(out.header.msg_id, "m1");
  EXPECT_EQ(out.header.cart_id, kCart);
  ASSERT_EQ(out.actions.size(), 2u);
  EXPECT_EQ(out.actions[0].target, robot_msgs::msg::OrderAction::TARGET_COFFEE_MACHINE);
  EXPECT_EQ(out.actions[0].action_type, robot_msgs::msg::OrderAction::ACTION_MAKE);
  EXPECT_EQ(out.actions[0].module_id, "COFFEE-01");
  EXPECT_EQ(out.actions[0].params.qty, 1);
  EXPECT_EQ(out.actions[0].params.ice, robot_msgs::msg::ActionParams::ICE_LESS);
  EXPECT_EQ(out.actions[1].target, robot_msgs::msg::OrderAction::TARGET_MERCHANDISE_CABINET);
  EXPECT_EQ(out.actions[1].cabinet_id, "MERCH-01");
  EXPECT_EQ(out.actions[1].params.transaction_id, "TXN-001");
  ASSERT_EQ(out.actions[1].params.authorized_rfid_list.size(), 1u);
}

TEST(CloudCodecDecode, OrderCommandRejectsMissingActions) {
  json j = json::parse(R"({"msg_id":"m1","timestamp":1,"order_id":"O","task_id":"T","expire_at":1,"pickup_code":"0000"})");
  robot_msgs::msg::OrderCommand out; std::string err;
  EXPECT_FALSE(decode_order_command(j, kCart, out, err));
  EXPECT_FALSE(err.empty());
}

TEST(CloudCodecDecode, OrderCommandRejectsCoffeeWithoutModule) {
  json j = json::parse(R"({
    "msg_id":"m1","timestamp":1,"order_id":"O","task_id":"T","expire_at":1,"pickup_code":"0000",
    "actions":[{"action_id":"A","order_item_id":"I","sku":"S","target":"COFFEE_MACHINE",
                "action_type":"MAKE","params":{"qty":1}}]
  })");
  robot_msgs::msg::OrderCommand out; std::string err;
  EXPECT_FALSE(decode_order_command(j, kCart, out, err));
}

TEST(CloudCodecDecode, OrderCommandRejectsQtyLessThanOne) {
  json j = json::parse(R"({
    "msg_id":"m1","timestamp":1,"order_id":"O","task_id":"T","expire_at":1,"pickup_code":"0000",
    "actions":[{"action_id":"A","order_item_id":"I","sku":"S","target":"DRINK_FRIDGE",
                "cabinet_id":"F-1","action_type":"UNLOCK","params":{"qty":0}}]
  })");
  robot_msgs::msg::OrderCommand out; std::string err;
  EXPECT_FALSE(decode_order_command(j, kCart, out, err));
}

TEST(CloudCodecDecode, OrderCancelValidAndInvalidReason) {
  json ok = json::parse(R"({"msg_id":"c1","timestamp":1,"task_id":"T","reason":"CLOUD_CANCEL","action_ids":["A1","A2"]})");
  robot_msgs::msg::OrderCancel out; std::string err;
  ASSERT_TRUE(decode_order_cancel(ok, kCart, out, err));
  EXPECT_EQ(out.reason, robot_msgs::msg::OrderCancel::REASON_CLOUD_CANCEL);
  ASSERT_EQ(out.action_ids.size(), 2u);

  json bad = json::parse(R"({"msg_id":"c2","timestamp":1,"task_id":"T","reason":"BOGUS"})");
  EXPECT_FALSE(decode_order_cancel(bad, kCart, out, err));
}

TEST(CloudCodecDecode, TaskQueryValid) {
  json j = json::parse(R"({"msg_id":"q1","timestamp":1,"task_id":"T"})");
  robot_msgs::msg::TaskQuery out; std::string err;
  ASSERT_TRUE(decode_task_query(j, kCart, out, err));
  EXPECT_EQ(out.task_id, "T");
  EXPECT_EQ(out.header.cart_id, kCart);
}

TEST(CloudCodecDecode, MotionCommandValidAndRangeCheck) {
  json ok = json::parse(R"({"msg_id":"mt1","timestamp":1,"control_session_id":"S1","seq":1,"expire_at":100,"linear_x":0.5,"angular_z":0.2,"enable":true})");
  robot_msgs::msg::MotionCommand out; std::string err;
  ASSERT_TRUE(decode_motion_command(ok, kCart, out, err));
  EXPECT_FLOAT_EQ(out.linear_x, 0.5f);
  EXPECT_TRUE(out.enable);

  json bad_seq = ok; bad_seq["seq"] = 0;
  EXPECT_FALSE(decode_motion_command(bad_seq, kCart, out, err));

  json bad_v = ok; bad_v["linear_x"] = 2.0;
  EXPECT_FALSE(decode_motion_command(bad_v, kCart, out, err));
}

TEST(CloudCodecDecode, DeviceCommandValidAndEnterRemoteGuard) {
  json set_temp = json::parse(R"({"msg_id":"d1","timestamp":1,"operator_id":"op","target":"fridge","module_id":"F-1","command":"SET_TEMPERATURE","params":{"target_temp":4.0,"unit":"C"}})");
  robot_msgs::msg::DeviceCommand out; std::string err;
  ASSERT_TRUE(decode_device_command(set_temp, kCart, out, err));
  EXPECT_EQ(out.command, robot_msgs::msg::DeviceCommand::CMD_SET_TEMPERATURE);
  EXPECT_FLOAT_EQ(out.target_temp, 4.0f);
  EXPECT_EQ(out.unit, robot_msgs::msg::DeviceCommand::UNIT_C);

  json enter = json::parse(R"({"msg_id":"d2","timestamp":1,"operator_id":"op","target":"chassis","module_id":"CH","command":"ENTER_REMOTE","expire_at":999})");
  // 缺 params.control_session_id / auth_ref → 拒绝
  EXPECT_FALSE(decode_device_command(enter, kCart, out, err));
}

TEST(CloudCodecDecode, ParkingCommandsWithParamsEnable) {
  robot_msgs::msg::DeviceCommand out;
  std::string err;
  json brake = json::parse(R"({"msg_id":"p1","timestamp":1,"operator_id":"op","target":"CHASSIS","module_id":"CHASSIS-01","command":"PARKING_BRAKE","params":{"enable":true}})");
  ASSERT_TRUE(decode_device_command(brake, kCart, out, err)) << err;
  EXPECT_EQ(out.command, robot_msgs::msg::DeviceCommand::CMD_PARKING_BRAKE);
  EXPECT_TRUE(out.enable);

  json release = json::parse(R"({"msg_id":"p2","timestamp":1,"operator_id":"op","target":"CHASSIS","module_id":"CHASSIS-01","command":"PARKING_RELEASE","params":{"enable":false}})");
  ASSERT_TRUE(decode_device_command(release, kCart, out, err)) << err;
  EXPECT_EQ(out.command, robot_msgs::msg::DeviceCommand::CMD_PARKING_RELEASE);
  EXPECT_FALSE(out.enable);

  // 缺 enable 时按 command 推导默认值
  json brake_no_enable = json::parse(R"({"msg_id":"p3","timestamp":1,"operator_id":"op","target":"CHASSIS","module_id":"CHASSIS-01","command":"PARKING_BRAKE"})");
  ASSERT_TRUE(decode_device_command(brake_no_enable, kCart, out, err)) << err;
  EXPECT_TRUE(out.enable);
}

TEST(CloudCodecDecode, ConfigUpdateValidAndInvalid) {
  json ok = json::parse(R"({"msg_id":"cf1","timestamp":1,"config_id":"CFG-1","version":"v1.2","action":"UPDATE","payload":{"heartbeat_interval_sec":30},"checksum":"abc"})");
  robot_msgs::msg::ConfigUpdate out; std::string err;
  ASSERT_TRUE(decode_config_update(ok, kCart, out, err));
  EXPECT_EQ(out.action, robot_msgs::msg::ConfigUpdate::ACTION_UPDATE);
  EXPECT_NE(out.payload_json.find("heartbeat_interval_sec"), std::string::npos);

  json bad = ok; bad["action"] = "DELETE";
  EXPECT_FALSE(decode_config_update(bad, kCart, out, err));

  json bad2 = ok; bad2["payload"] = "not_an_object";
  EXPECT_FALSE(decode_config_update(bad2, kCart, out, err));
}

TEST(CloudCodecDecode, TimeSyncResponseValid) {
  json j = json::parse(R"({"msg_id":"ts1","t1":1000,"t2":1100,"t3":1200,"server_time_utc":1200,"timezone_offset":"+08:00","timezone_id":"Asia/Shanghai"})");
  robot_msgs::msg::TimeSyncResponse out; std::string err;
  ASSERT_TRUE(decode_time_sync_response(j, kCart, out, err));
  EXPECT_EQ(out.t1, 1000);
  EXPECT_EQ(out.t3, 1200);
  EXPECT_EQ(out.timezone_id, "Asia/Shanghai");
  EXPECT_EQ(out.t4, 0);  // t4 由 L3 节点回填
}

// ===========================================================================
// 上行编码
// ===========================================================================
TEST(CloudCodecEncode, CommandAckReceivedOmitsOptionals) {
  robot_msgs::msg::CommandAck a;
  a.header.msg_id = "a1"; a.header.timestamp_ms = 100;
  a.ack_msg_id = "m1"; a.ack_topic = "cmd/order";
  a.status = robot_msgs::msg::CommandAck::ACK_RECEIVED;
  json j = encode_command_ack(a);
  EXPECT_EQ(j["msg_id"], "a1");
  EXPECT_EQ(j["ack_msg_id"], "m1");
  EXPECT_EQ(j["status"], "RECEIVED");
  EXPECT_TRUE(j["error_code"].is_null());
  EXPECT_FALSE(j.contains("task_id"));
  EXPECT_FALSE(j.contains("query_result"));
  EXPECT_FALSE(j.contains("cancel_results"));
}

TEST(CloudCodecEncode, CommandAckQueryNotFound) {
  robot_msgs::msg::CommandAck a;
  a.header.msg_id = "a2"; a.header.timestamp_ms = 100;
  a.ack_msg_id = "q1"; a.ack_topic = "cmd/query";
  a.status = robot_msgs::msg::CommandAck::ACK_FAILED;
  a.task_id = "T-1";
  a.query_result = robot_msgs::msg::CommandAck::QR_NOT_FOUND;
  a.error_code = "TASK_NOT_FOUND";
  json j = encode_command_ack(a);
  EXPECT_EQ(j["status"], "FAILED");
  EXPECT_EQ(j["task_id"], "T-1");
  EXPECT_EQ(j["query_result"], "NOT_FOUND");
  EXPECT_EQ(j["error_code"], "TASK_NOT_FOUND");
}

TEST(CloudCodecEncode, CommandAckCancelWithNullActionId) {
  robot_msgs::msg::CommandAck a;
  a.header.msg_id = "a3"; a.header.timestamp_ms = 100;
  a.ack_msg_id = "c1"; a.ack_topic = "cmd/cancel";
  a.status = robot_msgs::msg::CommandAck::ACK_SUCCESS;
  robot_msgs::msg::CancelResult cr;
  cr.action_id = "";  // 整任务级 → JSON null
  cr.result = robot_msgs::msg::CancelResult::RESULT_TOMBSTONED;
  cr.unexecuted = true;
  a.cancel_results.push_back(cr);
  json j = encode_command_ack(a);
  ASSERT_TRUE(j.contains("cancel_results"));
  EXPECT_TRUE(j["cancel_results"][0]["action_id"].is_null());
  EXPECT_EQ(j["cancel_results"][0]["result"], "TOMBSTONED");
  EXPECT_TRUE(j["cancel_results"][0]["unexecuted"]);
}

TEST(CloudCodecEncode, TaskEventNullSemantics) {
  robot_msgs::msg::TaskEvent e;
  e.header.msg_id = "te1"; e.header.timestamp_ms = 200;
  e.task_id = "T-1"; e.event_version = 3;
  e.order_id = "";       // 空 → 不输出
  e.query_msg_id = "";
  robot_msgs::msg::TaskAction act;
  act.action_id = "A1"; act.order_item_id = "I1"; act.sku = "SKU1";
  act.status = robot_msgs::msg::TaskAction::ST_QUEUED;
  act.requested_qty = 1; act.pending_qty = 1;
  act.progress = -1;     // → null
  act.assigned_slot = "";// → null
  act.estimated_remaining_sec = -1;  // → null
  act.error_code = "";   // → null
  e.actions.push_back(act);

  json j = encode_task_event(e);
  EXPECT_EQ(j["event_version"], 3);
  EXPECT_FALSE(j.contains("order_id"));
  EXPECT_FALSE(j.contains("query_msg_id"));
  EXPECT_TRUE(j["actions"][0]["progress"].is_null());
  EXPECT_TRUE(j["actions"][0]["assigned_slot"].is_null());
  EXPECT_TRUE(j["actions"][0]["estimated_remaining_sec"].is_null());
  EXPECT_EQ(j["actions"][0]["status"], "QUEUED");
}

TEST(CloudCodecEncode, CartStateOfflineEmitsOnlyLwtFields) {
  robot_msgs::msg::CartState s;
  s.header.msg_id = "lwt"; s.header.timestamp_ms = 0;
  s.cart_id = kCart;
  s.system_state = robot_msgs::msg::CartState::STATE_OFFLINE;
  json j = encode_cart_state(s);
  EXPECT_EQ(j.size(), 4u);
  EXPECT_EQ(j["system_state"], "OFFLINE");
  EXPECT_EQ(j["cart_id"], kCart);
  EXPECT_FALSE(j.contains("battery"));
  EXPECT_FALSE(j.contains("inventory"));
}

TEST(CloudCodecEncode, CartStateNormalFullStructure) {
  robot_msgs::msg::CartState s;
  s.header.msg_id = "st1"; s.header.timestamp_ms = 300;
  s.cart_id = kCart;
  s.system_state = robot_msgs::msg::CartState::STATE_IDLE;
  s.battery.soc = 85;
  s.battery.voltage = 48.2f;
  s.battery.current_a = -3.25f;
  s.battery.temperature = 31.5f;
  s.battery.is_charging = true;
  s.battery.health = 97;
  s.battery.source = robot_msgs::msg::BatteryStatus::SOURCE_BMS;
  s.location.valid = true; s.location.latitude = 31.23; s.location.longitude = 121.47;
  s.chassis.online = true; s.chassis.estop = false;
  json j = encode_cart_state(s);
  EXPECT_EQ(j["system_state"], "IDLE");
  EXPECT_EQ(j["battery"]["soc"], 85);
  EXPECT_FLOAT_EQ(j["battery"]["voltage"], 48.2f);
  EXPECT_FLOAT_EQ(j["battery"]["current_a"], -3.25f);
  EXPECT_FLOAT_EQ(j["battery"]["temperature"], 31.5f);
  EXPECT_EQ(j["battery"]["is_charging"], true);
  EXPECT_EQ(j["battery"]["health"], 97);
  EXPECT_EQ(j["battery"]["source"], 0);
  EXPECT_EQ(j["location"]["latitude"], 31.23);
  EXPECT_TRUE(j["chassis"]["online"]);
  EXPECT_TRUE(j["inventory"].is_array());
  EXPECT_TRUE(j["peripherals"].is_array());
}

TEST(CloudCodecEncode, CartStateBatteryUnknownSentinelsPassThrough) {
  robot_msgs::msg::CartState s;
  s.header.msg_id = "st-battery-unknown";
  s.header.timestamp_ms = 301;
  s.cart_id = kCart;
  s.system_state = robot_msgs::msg::CartState::STATE_IDLE;
  s.battery.temperature = -127.0f;
  s.battery.health = 255;
  s.battery.source = robot_msgs::msg::BatteryStatus::SOURCE_ESTIMATED;

  json j = encode_cart_state(s);

  EXPECT_FLOAT_EQ(j["battery"]["temperature"], -127.0f);
  EXPECT_EQ(j["battery"]["health"], 255);
  EXPECT_EQ(j["battery"]["source"], 1);
}

TEST(CloudCodecEncode, CartStateLocationNullWhenInvalid) {
  robot_msgs::msg::CartState s;
  s.header.msg_id = "st2"; s.header.timestamp_ms = 300;
  s.cart_id = kCart;
  s.system_state = robot_msgs::msg::CartState::STATE_IDLE;
  s.location.valid = false;
  json j = encode_cart_state(s);
  EXPECT_TRUE(j["location"].is_null());
}

TEST(CloudCodecEncode, RfidInventoryFull) {
  robot_msgs::msg::RfidInventory r;
  r.header.msg_id = "rf1"; r.header.timestamp_ms = 400;
  r.task_id = "T-1"; r.action_id = "A1"; r.transaction_id = "TXN-1"; r.cabinet_id = "M-1";
  r.baseline_tags = {"RFID_1", "RFID_2"};
  r.current_tags = {"RFID_2"};
  robot_msgs::msg::RfidDiff d; d.rfid_code = "RFID_1"; d.status = robot_msgs::msg::RfidDiff::STATUS_TAKEN;
  r.diff_tags.push_back(d);
  r.verification_result = robot_msgs::msg::RfidInventory::VR_PARTIAL_MATCH;
  r.action_ids = {"A1"};
  r.is_final = true;
  json j = encode_rfid_inventory(r);
  EXPECT_EQ(j["task_id"], "T-1");
  ASSERT_EQ(j["baseline_tags"].size(), 2u);
  EXPECT_EQ(j["diff_tags"][0]["status"], "TAKEN");
  EXPECT_EQ(j["verification_result"], "PARTIAL_MATCH");
  EXPECT_TRUE(j["is_final"]);
}

TEST(CloudCodecEncode, RfidInventoryActionIdsFallback) {
  // 协议 Schema：action_ids minItems=1、items minLength=1。
  // 上游给空数组时必须用主动作 action_id 兜底；空串项需被过滤。
  robot_msgs::msg::RfidInventory r;
  r.header.msg_id = "rf2";
  r.action_id = "A9";
  r.action_ids = {"", "A9-1", ""};
  json j = encode_rfid_inventory(r);
  ASSERT_TRUE(j["action_ids"].is_array());
  ASSERT_EQ(j["action_ids"].size(), 2u);
  EXPECT_EQ(j["action_ids"][0], "A9-1");
  EXPECT_EQ(j["action_ids"][1], "A9");

  robot_msgs::msg::RfidInventory empty_only;
  empty_only.action_id = "A10";
  json j2 = encode_rfid_inventory(empty_only);
  ASSERT_EQ(j2["action_ids"].size(), 1u);
  EXPECT_EQ(j2["action_ids"][0], "A10");
}

TEST(CloudCodecEncode, AlarmEvent) {
  robot_msgs::msg::AlarmEvent a;
  a.header.msg_id = "al1"; a.header.timestamp_ms = 500;
  a.alarm_id = "ALM-1"; a.module_id = "F-1";
  a.level = robot_msgs::msg::AlarmEvent::LEVEL_CRITICAL;
  a.code = "DOOR_OPEN_TIMEOUT";
  a.status = robot_msgs::msg::AlarmEvent::STATUS_ACTIVE;
  a.message = "门未关闭超时";
  json j = encode_alarm_event(a);
  EXPECT_EQ(j["level"], "CRITICAL");
  EXPECT_EQ(j["status"], "ACTIVE");
  EXPECT_EQ(j["message"], "门未关闭超时");
}

TEST(CloudCodecEncode, TimeSyncRequest) {
  robot_msgs::msg::TimeSyncRequest r;
  r.header.msg_id = "req1";
  r.t1 = 1698765432100;
  json j = encode_time_sync_request(r);
  EXPECT_EQ(j["msg_id"], "req1");
  EXPECT_EQ(j["t1"], 1698765432100);
}

// ===========================================================================
// 局域网 local/* 编解码
// ===========================================================================
TEST(CloudCodecLocal, EncodeCartStatus) {
  robot_msgs::msg::LocalUiStatus s;
  s.header.msg_id = "l1"; s.header.timestamp_ms = 100;
  s.state = robot_msgs::msg::LocalUiStatus::STATE_REMOTE_DRIVE;
  s.message = "车辆处于远程维护状态";
  json j = encode_local_cart_status(s);
  EXPECT_EQ(j["state"], "REMOTE_DRIVE");
  EXPECT_EQ(j["message"], "车辆处于远程维护状态");
  EXPECT_EQ(j.size(), 4u);
}

TEST(CloudCodecLocal, DecodeOrderStartAndCancel) {
  json j = json::parse(R"({"msg_id":"l3","timestamp":1,"session_id":"SESS-1"})");
  robot_msgs::msg::LocalOrderStart os; std::string err;
  ASSERT_TRUE(decode_local_order_start(j, os, err));
  EXPECT_EQ(os.session_id, "SESS-1");

  json jc = json::parse(R"({"msg_id":"l4","timestamp":1,"session_id":"SESS-1","order_id":null,"reason":"USER_CANCEL"})");
  robot_msgs::msg::LocalOrderCancel oc;
  ASSERT_TRUE(decode_local_order_cancel(jc, oc, err));
  EXPECT_EQ(oc.session_id, "SESS-1");
  EXPECT_TRUE(oc.order_id.empty());  // null → 空串
  EXPECT_EQ(oc.reason, robot_msgs::msg::LocalOrderCancel::REASON_USER_CANCEL);

  json bad = json::parse(R"({"msg_id":"l5","timestamp":1,"session_id":"S","reason":"BOGUS"})");
  EXPECT_FALSE(decode_local_order_cancel(bad, oc, err));
}

TEST(CloudCodecLocal, DecodeHeartbeat) {
  json ok = json::parse(R"({"msg_id":"l6","timestamp":1,"status":"ALIVE"})");
  robot_msgs::msg::LocalUiHeartbeat hb; std::string err;
  ASSERT_TRUE(decode_local_ui_heartbeat(ok, hb, err));
  EXPECT_EQ(hb.status, "ALIVE");

  json bad = json::parse(R"({"msg_id":"l7","timestamp":1,"status":"DEAD"})");
  EXPECT_FALSE(decode_local_ui_heartbeat(bad, hb, err));
}

TEST(CloudCodecLocal, EncodeTimeSync) {
  robot_msgs::msg::TimeSyncResponse r;
  r.header.msg_id = "l8"; r.header.timestamp_ms = 100;
  r.server_time_utc = 1698765432100;
  r.timezone_offset = "+08:00";
  r.timezone_id = "Asia/Shanghai";
  json j = encode_local_time_sync(r);
  EXPECT_EQ(j["server_time_utc"], 1698765432100);
  EXPECT_EQ(j["timezone_id"], "Asia/Shanghai");
  // local/time/sync 不含 t1/t2/t3/t4
  EXPECT_FALSE(j.contains("t1"));
  EXPECT_FALSE(j.contains("t4"));
}

// ===========================================================================
// cmd/voice_config：UPDATE / UPDATE_DEVICE 部分字段掩码
// （云端 UI 只下发 {id, enabled} 时，未传字段必须不进掩码，避免车端清空）
// ===========================================================================
TEST(CloudCodecVoice, UpdateItemMaskOnlyContainsProvidedFields) {
  using V = robot_msgs::msg::VoiceLibraryCommand;
  robot_msgs::msg::VoiceLibraryCommand out;
  std::string err;

  // 典型场景：云端只切换 enabled
  json j = json::parse(R"({"msg_id":"v1","timestamp":1,"action":"UPDATE",
    "item":{"id":38,"enabled":false}})");
  ASSERT_TRUE(decode_voice_library_command(j, kCart, out, err)) << err;
  EXPECT_EQ(out.item.id, 38);
  EXPECT_FALSE(out.item.enabled);
  EXPECT_EQ(out.item_fields_mask, V::ITEM_FIELD_ENABLED);

  // 全字段 UPDATE → 掩码齐全
  json full = json::parse(R"({"msg_id":"v2","timestamp":1,"action":"UPDATE",
    "item":{"id":31,"device_index":1,"scene":"pickup","text":"取餐","speaker":3,
            "volume":7,"enabled":true,"sort_order":6}})");
  ASSERT_TRUE(decode_voice_library_command(full, kCart, out, err)) << err;
  EXPECT_EQ(out.item_fields_mask,
            V::ITEM_FIELD_DEVICE_INDEX | V::ITEM_FIELD_SCENE | V::ITEM_FIELD_TEXT |
            V::ITEM_FIELD_SPEAKER | V::ITEM_FIELD_VOLUME | V::ITEM_FIELD_ENABLED |
            V::ITEM_FIELD_SORT_ORDER);
}

TEST(CloudCodecVoice, UpdateDeviceMaskOnlyContainsProvidedFields) {
  using V = robot_msgs::msg::VoiceLibraryCommand;
  robot_msgs::msg::VoiceLibraryCommand out;
  std::string err;

  json j = json::parse(R"({"msg_id":"v3","timestamp":1,"action":"UPDATE_DEVICE",
    "device":{"device_index":0,"enabled":false}})");
  ASSERT_TRUE(decode_voice_library_command(j, kCart, out, err)) << err;
  EXPECT_EQ(out.device.device_index, 0);
  EXPECT_FALSE(out.device.enabled);
  EXPECT_EQ(out.device_fields_mask, V::DEVICE_FIELD_ENABLED);

  json full = json::parse(R"({"msg_id":"v4","timestamp":1,"action":"UPDATE_DEVICE",
    "device":{"device_index":0,"name":"语音模块1","default_speaker":3,
              "default_volume":7,"timeout":2.0,"inter_msg_ms":300,"enabled":true}})");
  ASSERT_TRUE(decode_voice_library_command(full, kCart, out, err)) << err;
  EXPECT_EQ(out.device_fields_mask,
            V::DEVICE_FIELD_NAME | V::DEVICE_FIELD_DEFAULT_SPEAKER |
            V::DEVICE_FIELD_DEFAULT_VOLUME | V::DEVICE_FIELD_TIMEOUT |
            V::DEVICE_FIELD_INTER_MSG_MS | V::DEVICE_FIELD_ENABLED);
}
