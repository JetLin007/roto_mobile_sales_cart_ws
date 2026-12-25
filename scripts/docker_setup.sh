# 把容器 stop → commit → 带新 restart policy run
# docker commit roto-builder roto-builder-fixed
# docker rm roto-builder
# docker run -d --name roto-builder \
#     --restart=unless-stopped \
#     --hostname rk3576-builder \
#     --network host \
#     -v /data/workspace/roto_mobile_sales_cart_ws:/ws \
#     -v /etc/localtime:/etc/localtime:ro \
#     roto-builder-fixed sleep infinity


# docker exec -it roto-builder bash
# source /opt/ros/humble/setup.bash && source /ws/install/setup.bash

# pkill -f comm_mqtt_cloud 2>/dev/null || true
# pkill -f app_ota_manager 2>/dev/null || true
# sleep 1

# # bridge 后台
# ros2 run service_cloud_comm comm_mqtt_cloud --ros-args \
#   -p cloud_broker:=localhost -p cloud_port:=1883 -p cloud_tls:=false -p device_id:=cart-test &

# # ota_app 前台（看实时日志）
# ros2 run service_ota_app app_ota_manager_node --ros-args \
#   --params-file /opt/roto_ws/data/ota/params.yaml


#Rebuild (sim 模式 — 与当前运行的 roto-builder-sim 容器配置一致)
# 镜像 tag 用 rfid-phase2（工作区根 Dockerfile 两阶段构建产物）；容器名 roto-builder-sim；
# restart=no（sim 联调临时容器，不随 Docker 自启）；注入 simfix client_id，避免与实车/
# 旧版实例在云端 broker 用同一 client_id 互踢；追加 source /ws/.fix_overlay，让工作区
# overlay 中增量编译的修复版 app_order_task/robot_msgs 优先于镜像内 /opt/roto_ws/install；
# launch 直接用 /ws 工作区内的 launch_board_sim.launch.py（改 launch 参数无需重编镜像）。
cd /data/workspace/roto_mobile_sales_cart_ws
mkdir -p /data/workspace/roto_mobile_sales_cart_ws/data/voice
mkdir -p /data/workspace/roto_mobile_sales_cart_ws/data/roto
docker build -t roto-builder-fixed:rfid-phase2 -f Dockerfile .
docker stop roto-builder-sim >/dev/null 2>&1 || true
docker rm roto-builder-sim >/dev/null 2>&1 || true
docker run -d --name roto-builder-sim --network host --privileged \
  --restart=no \
  --env-file /etc/roto/mqtt-auth.env \
  -e CLOUD_MQTT_CLIENT_ID=MC-TEST-001-simfix \
  -v /dev:/dev \
  -v /data/workspace/roto_mobile_sales_cart_ws:/ws \
  -v /opt/roto_ws/data/ota:/opt/roto_ws/data/ota \
  -v /data/workspace/roto_mobile_sales_cart_ws/data/voice:/opt/roto_ws/data/voice \
  -v /data/workspace/roto_mobile_sales_cart_ws/data/roto:/var/lib/roto \
  -v /etc/localtime:/etc/localtime:ro \
  roto-builder-fixed:rfid-phase2 \
  bash -c "source /opt/ros/humble/setup.bash && source /opt/roto_ws/install/setup.bash && source /ws/.fix_overlay/setup.bash && ros2 launch /ws/launch/launch_board_sim.launch.py"
# 默认启动 launch_board_sim（全模拟模式，不接外设，用于云端联调）。
# 接真实硬件时改回镜像默认 CMD：去掉末尾 bash -c 覆盖段，即恢复 launch_board.launch.py。
# -v /dev:/dev: 把宿主 /dev 整个 bind 进容器，让 udev 符号链接
#   /dev/cart_485_portN 可见（容器内无 udevd，不会自动生成这些别名）。
#   否则 chassis 节点只能用原始 /dev/ttyCH9344USBn，USB 重插拔会变号。

# 等节点与云桥连好
sleep 12
docker logs roto-builder-sim --tail 20 2>&1 | grep -vE "crashpad|prctl" \
  | grep -E "Connected to cloud MQTT|SIM MODE|state_mgr|state_upload_min" \
  || echo "WARN: sim 节点/云桥未就绪，可用 docker logs -f roto-builder-sim 排查"
# 期望: Connected to cloud MQTT tcp://jhmqtt1.jhwangluo.com:1883
#       comm_mqtt_cloud started ... state_upload_min=10000ms, mqtt_keepalive=15s (LWT ~22s)