# 1. 重新构建 phase2 镜像（改了 cloud_bridge.cpp）
cd /data/workspace/roto_mobile_sales_cart_ws
SKIP_BUILD=0 bash scripts/docker_setup_phase2.sh

# 2. 容器起来后，跑一次手动盘点让 broker 收到 FINAL（被 retain）
docker exec roto-builder bash -c "source /opt/ros/humble/setup.bash && source /opt/roto_ws/install/setup.bash && ros2 topic pub --once -w 1 /rfid/session/start robot_msgs/msg/RfidSession '{header: {msg_id: retain-diag, timestamp_ms: 0, protocol_version: \"1.3\", cart_id: MC-TEST-001}, task_id: TASK-RETAIN, action_id: ACT-RETAIN, transaction_id: tx-RETAIN, cabinet_id: MERCH-01, action_ids: [ACT-RETAIN], authorized_tags: [], duration_ms: 8000}'"

#探针 模拟开/关门触发RFID
docker exec roto-builder bash -c "
  source /opt/ros/humble/setup.bash &&
  source /opt/roto_ws/install/setup.bash &&
  ros2 topic pub --once -w 1 /rfid/session/start robot_msgs/msg/RfidSession '{
    header:     {msg_id: quick-diag, timestamp_ms: 0, protocol_version: \"1.3\", cart_id: MC-TEST-001},
    task_id:    TASK-DIAG,
    action_id:  ACT-DIAG,
    transaction_id: tx-DIAG,
    cabinet_id: MERCH-01,
    action_ids: [ACT-DIAG],
    authorized_tags: [],   # 空数组 = 驱动扫全量；非空 = 扫这几个 + 差异比对
    duration_ms: 10000
  }'"

  # 容器里执行，发一条 FORCE_UNLOCK
docker exec roto-builder bash -c "
source /opt/ros/humble/setup.bash && source /opt/roto_ws/install/setup.bash
ros2 topic pub --once -w 1 /device/command robot_msgs/msg/DeviceCommand '{
  header: {msg_id: emergency-unlock-001, protocol_version: \"1.3\", cart_id: MC-TEST-001},
  command: 1,
  module_id: \"MERCH-01\",
  target: \"target-cabinet-01\"
}'
"
#直接触发 RFID 会话，绕过订单
docker exec roto-builder bash -c "
source /opt/ros/humble/setup.bash && source /opt/roto_ws/install/setup.bash
ros2 topic pub --once -w 1 /rfid/session/start robot_msgs/msg/RfidSession '{
  header: {msg_id: DOOR-SIM-$(date +%s), protocol_version: \"1.3\", cart_id: MC-TEST-001},
  task_id: DOOR-SIM-$(date +%s),
  action_id: ACT-DOOR-SIM,
  transaction_id: DOOR-SIM-TXN,
  cabinet_id: MERCH-01,
  action_ids: [\"ACT-DOOR-SIM\"],
  authorized_tags: [],
  duration_ms: 10000
}'
"

# 3. 验证 broker 真的记住了（应该立刻返回 FINAL 帧，然后 timeout 退出）
source /etc/roto/mqtt-auth.env
timeout 5 mosquitto_sub -h "$CLOUD_MQTT_HOST" -p "$CLOUD_MQTT_PORT" -u "$CLOUD_MQTT_USERNAME" -P "$CLOUD_MQTT_PASSWORD" \
  -t "cart/MC-TEST-001/rfid/inventory" -v -W 3
# 期望看到：cart/MC-TEST-001/rfid/inventory {"baseline_tags":[...],"is_final":true,...}