# === 鉴权（2026-12-18 起本地 broker 关闭匿名，所有 mosquitto_* 必须带账号）===
# RK 本机先载入 root-only 凭据文件（含 rkbridge / kiosk 两个账号）：
#   set -a; . /etc/roto/mqtt-auth.env; set +a
# 本脚本片段使用其中的 kiosk 账号（KIOSK_MQTT_USERNAME/KIOSK_MQTT_PASSWORD）；
# 也可在自己的 shell 里先 export 这两个变量。
if [ -n "${KIOSK_MQTT_USERNAME:-}" ]; then
  MQTT_AUTH=(-u "$KIOSK_MQTT_USERNAME" -P "$KIOSK_MQTT_PASSWORD")
else
  echo "WARN: 未设置 KIOSK_MQTT_USERNAME/KIOSK_MQTT_PASSWORD，匿名连接将被 broker 拒绝" >&2
  MQTT_AUTH=()
fi

# === 验证下行 1: 模拟 Kiosk 发 "开始点单"，看 ROS 是否切 ORDERING ===
# 终端 A - 监听 ROS topic：
docker exec roto-builder bash -c 'source /opt/ros/humble/setup.bash && source install/setup.bash && ros2 topic echo /local/order/start --once'

# 终端 B - 模拟 Kiosk 发 MQTT（字段必须对齐 cloud_codec.decode_local_order_start：
#          msg_id(string) / timestamp(int 毫秒，注意不是 timestamp_ms) / session_id）
mosquitto_pub -h 127.0.0.1 -p 1883 "${MQTT_AUTH[@]}" -t local/order/start \
  -m '{"msg_id":"manual-start-001","timestamp":'$(date +%s%3N)',"session_id":"SESS-001"}'

# 预期：ROS 终端收到 LocalOrderStart 消息，1-2s 后 MQTT local/cart/status 的 state 从 "IDLE" 变 "ORDERING"
# 注意：MQTT JSON 里 state 是字符串枚举；ROS topic /local/cart/status 里 state 才是数字(1=IDLE,2=ORDERING)

# === 验证下行 2: 停止点单（decode_local_order_cancel 必填 reason ∈ USER_CANCEL/TIMEOUT）===
mosquitto_pub -h 127.0.0.1 -p 1883 "${MQTT_AUTH[@]}" -t local/order/cancel \
  -m '{"msg_id":"manual-cancel-001","timestamp":'$(date +%s%3N)',"session_id":"SESS-001","reason":"USER_CANCEL","order_id":null}'

# === 验证下行 3: 心跳（decode_local_ui_heartbeat 要求 status 必须为 "ALIVE"）===
for i in 1 2 3; do
  mosquitto_pub -h 127.0.0.1 -p 1883 "${MQTT_AUTH[@]}" -t local/ui/heartbeat \
    -m '{"msg_id":"manual-hb-'$i'","timestamp":'$(date +%s%3N)',"status":"ALIVE"}'
  sleep 2
done

# === 验证上行（Kiosk 视角接收 RK 广播）=== 
# 终端 C - 订阅所有上行 topic：
mosquitto_sub -h 127.0.0.1 -p 1883 "${MQTT_AUTH[@]}" -t 'local/#' -v
# 预期：每 1s 一条 local/cart/status；每 10s 一条 local/time/sync


# PC 端（Windows），确保 broker 地址是 RK 可访问的 IP；账号通过环境变量传入，
# 新版 kiosk_client.py 的 KioskSimulator 在未显式传 username 时自动读取：
#   PowerShell:
#     $env:KIOSK_MQTT_USERNAME="kiosk"
#     $env:KIOSK_MQTT_PASSWORD="<向 RK 管理员获取，见 RK /etc/roto/mqtt-auth.env>"
#     python -m kiosk_simulator.main --role kiosk --broker 192.168.2.2 --port 1883
#   CMD:
#     set KIOSK_MQTT_USERNAME=kiosk
#     set KIOSK_MQTT_PASSWORD=<向 RK 管理员获取>
#     python -m kiosk_simulator.main --role kiosk --broker 192.168.2.2 --port 1883
# 若 main.py 已支持 --username/--password，也可直接用命令行参数。

# 启动后预期输出：
#   [MQTT] Connected to 192.168.2.2:1883 as kiosk-01
#   [HB] sent heartbeat seq=1          ← 每 2s 一次
#   [SUB] local/cart/status: {"state":"IDLE", ...}   ← 收到 RK 广播（MQTT JSON 中 state 是字符串）
#   [SUB] local/time/sync: {...}       ← 每 10s 一次
#
# 交互命令（模拟器支持输入）：
#   start SESS-001     → 发 local/order/start（仅"进入点单界面"，IDLE→ORDERING，不含商品）
#   cancel SESS-001    → 发 local/order/cancel（ORDERING→IDLE）
#   quit               → 退出
#
# 注意 1：真正带商品/支付的订单由「云端模拟器」走 1885 broker 的 cmd/order 下发，
#         经 comm_mqtt_cloud → /order/command → MAKING，task/event 再同时桥到
#         云端 broker(task/event) 和本地 broker(local/task/event)。
#
# 注意 2：local/task/event 当前复用 WAN 富 schema（顶层 task_id/order_id/event_version
#         + actions[] 数组，每个 action 内含 status/progress/stage/pickup_code），
#         不是 kiosk_simulator/local_messages.py 里的扁平 {task_id,action_id,status}。
#         因此 PC 端 _on_task_event 需遍历 actions[] 才能显示每个商品进度，否则
#         顶层 action_id/status 会是 None（不崩，但 UI 不刷新进度）。
#
# 注意 3：心跳看门狗 + 断线补发已在 mqtt_private_bridge.cpp 实现（参数可在 params 覆盖）：
#         kiosk_heartbeat_timeout_ms=6000（协议 §4.5：6s 无心跳判 KIOSK_OFFLINE，仅告警，
#         不改整车/订单状态），kiosk_watchdog_period_ms=1000。
#         恢复心跳（或 bridge 重连 broker）时自动重发缓存的最新 task/event 快照，
#         event_version 不变；执行中任务不过期，PRODUCED/取货展示保留
#         task_cache_pickup_ttl_ms=900000（15 分钟），终态保留
#         task_cache_terminal_ttl_ms=30000。
#
# === 验证看门狗与补发（需重建镜像并重建容器后生效）===
# 1) 先让 kiosk/心跳在线（上面的循环或 PC 模拟器），再用云端模拟器下一单产生 task/event；
# 2) 停止心跳 6s 以上，docker logs roto-builder | grep KIOSK_OFFLINE 应见告警，
#    期间 cart/status 与制作流程不受影响；
# 3) 重新发一帧心跳，日志应出现 KIOSK_ONLINE 与
#    "local/task/event 补发 N 帧缓存任务快照"，mosquitto_sub 端应再次收到该任务最新快照。