# 1. 在宿主打包
bash scripts/ota_package.sh --version 1.1.0

# 2. 拿到输出的 MQTT JSON（脚本最后会打印），或者直接看 manifest
cat /opt/roto_ws/data/ota/cache/manifest-v1.1.0.json | python3 -c \
  "import sys,json; print(json.dumps(json.load(sys.stdin)['mqtt_payload'], indent=2))"

# 3. 把 tarball 跑个 HTTP server（供 ota_app curl 下载）
cd /opt/roto_ws/data/ota/cache && python3 -m http.server 18080 &

# 4. 用 mosquitto_pub 发 MQTT 指令（把上面拿到的 JSON 粘进去）
#    或者用 test_ota_full_loop.py 里的 bridge decode 路径

# 直接从构建产物打包（推荐）——版本号自动取镜像 tag
bash scripts/ota_package.sh --from-image roto-cart:1.0.4

# 也可显式指定版本
bash scripts/ota_package.sh --from-image roto-cart:1.0.4 --version 1.0.4

# 原流程（commit 运行中容器）保持不变
bash scripts/ota_package.sh --version 1.0.1

# 以后 OTA 只需要这三步，不需要手动进容器:
#
# 1. 打包
bash scripts/ota_package.sh --version 1.2.0
#
# 2. 执行 (HTTP + agent + MQTT)
bash scripts/ota_run.sh /opt/roto_ws/data/ota/cache/manifest-v1.2.0.json
#
# 3. 验证 (宿主 docker + 容器内自动 report_last_result)
bash scripts/ota_verify.sh --target 1.2.0

#################################################################
# 应该看到这样：
docker images | grep roto-cart
# roto-cart  current   0b6948b5005d   ← 正在跑
# roto-cart  previous  52a52c6eda2b   ← 回滚位

# 容器 & Agent 都在跑
docker ps --filter name=roto-builder
systemctl status cart-ota-agent


# 1. 容器在跑？
docker ps --filter name=roto-builder --format "{{.Status}}"
# Up N minutes → ✅；Exited → ❌；没输出 → 容器不存在

# 2. 容器内进程在跑？
docker exec roto-builder ps aux 2>/dev/null | grep -E "comm_mqtt_cloud|app_ota_manager"
# 同时看到两个进程 → ✅；少一个或没有 → ❌

# 3. Bridge 连对 broker？（最关键）
docker logs roto-builder --since 10s 2>&1 | grep "Connected to cloud"
# Connected to cloud MQTT tcp://192.168.0.80:1885 (attempt #1) → ✅
# 如果看到 localhost:1883 或 cart-test → install 缓存旧参数

# 4. Bridge 订阅了 OTA topic？
docker logs roto-builder --since 10s 2>&1 | grep "OTA topics subscribed"
# OTA topics subscribed (async, QoS=0) → ✅

# 5. 一条命令全搞定
docker logs roto-builder --since 30s 2>&1 | grep -v crashpad | grep -E "Connected to cloud|OTA topics|subscribe fail|rejected|lost|Exec format" | tail -5

docker exec roto-builder bash -c "
source /opt/ros/humble/setup.bash && source /ws/install/setup.bash
echo '=== node list ==='
ros2 node list 2>&1
echo ''
echo '=== Bridge 参数 ==='
ros2 param get /service_cloud_comm cloud_broker 2>&1
ros2 param get /service_cloud_comm device_id 2>&1
echo ''
echo '=== Bridge topic ==='
ros2 topic list | grep ota
"

# 1. 容器现在跑的是哪个镜像（最准）
docker ps --filter name=roto-builder --format '{{.Image}}  {{.Status}}'

# 2. 镜像所有 tag（能看出 current / previous / 版本号指向关系）
docker images roto-cart --format '{{.Tag}}  {{.ID}}' | sort -k2

# 3. 上一轮 OTA 最终装的是什么（来自 result.json）
cat /opt/roto_ws/data/ota/result.json | python3 -m json.tool

watch -n 5 'ls -lh /opt/roto_ws/data/ota/cache/*.part 2>/dev/null; echo; cat /opt/roto_ws/data/ota/result.json 2>/dev/null'