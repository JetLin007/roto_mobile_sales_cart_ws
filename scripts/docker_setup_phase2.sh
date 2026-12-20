#!/usr/bin/env bash
# =============================================================================
# roto 推车板端部署脚本（RFID 阶段二：软门控 / Alarm / 授权标签 SQLite 持久化）
#
# 注意：本脚本是【新增的独立部署脚本】，不替代、不修改同目录 docker_setup.sh
#       （后者保留原有 sim 开发模式与历史注释）。
#
# 本脚本会：
#   1. 构建镜像 roto-builder-fixed:rfid-phase2（工作区根 Dockerfile，全量 colcon）
#   2. 若 roto-builder 容器已存在，先把其当前镜像打一个 rollback 保护 tag
#   3. stop/rm 旧容器，用【真机】launch_board.launch.py 重建（不是 sim 模式）
#   4. 挂载 SQLite 持久化目录：
#        宿主 data/roto  ->  容器 /var/lib/roto  (book.db / action_authorized_tags)
#
# 用法：
#   bash scripts/docker_setup_phase2.sh                  # 构建 + 重建容器
#   SKIP_BUILD=1 bash scripts/docker_setup_phase2.sh     # 跳过构建，用已有 tag 重建
#
# 注意：
#   - 本脚本会停止并删除正在运行的 roto-builder（生产容器），请在维护窗口执行。
#   - 云端 broker/凭据由 /etc/roto/mqtt-auth.env 的 CLOUD_MQTT_* / LOCAL_MQTT_*
#     注入；--env-file 只在 docker run 时读取，改凭据后必须重建容器
#     （docker restart 不会重新读取 env-file）。
#   - 真机 launch 会启动 driver_rfid（/dev/ttyUSB10 @115200）及全部硬件节点。
# =============================================================================
set -euo pipefail

# ---- 可配置变量（改部署参数只改这里）---------------------------------------
WORKSPACE_DIR="/data/workspace/roto_mobile_sales_cart_ws"
IMAGE_NAME="roto-builder-fixed"
IMAGE_TAG="rfid-phase2"
IMAGE="${IMAGE_NAME}:${IMAGE_TAG}"
CONTAINER_NAME="roto-builder"
MQTT_ENV_FILE="/etc/roto/mqtt-auth.env"

# 宿主持久化 / 透传目录
VOICE_DATA_DIR="${WORKSPACE_DIR}/data/voice"
ROTO_DATA_DIR="${WORKSPACE_DIR}/data/roto"   # SQLite 账本，容器内 /var/lib/roto
OTA_DATA_DIR="/opt/roto_ws/data/ota"         # 既有 OTA 缓存挂载源
CONTAINER_LAUNCH="/opt/roto_ws/launch/launch_board.launch.py"

# ---- 0. 前置检查 ------------------------------------------------------------
if [ ! -f "${MQTT_ENV_FILE}" ]; then
  echo "ERROR: 缺少 MQTT 凭据文件 ${MQTT_ENV_FILE}（docker run --env-file 需要）" >&2
  exit 1
fi

echo "==> [1/5] 准备宿主持久化目录"
mkdir -p "${VOICE_DATA_DIR}" "${ROTO_DATA_DIR}" "${OTA_DATA_DIR}"

cd "${WORKSPACE_DIR}"

# ---- 1. 构建镜像 ------------------------------------------------------------
if [ "${SKIP_BUILD:-0}" = "1" ]; then
  echo "==> [2/5] SKIP_BUILD=1，跳过构建，校验已有镜像 ${IMAGE}"
  docker image inspect "${IMAGE}" >/dev/null
else
  echo "==> [2/5] 构建镜像 ${IMAGE}（RK 板 -j2 全量构建约 8~12 分钟）"
  docker build -t "${IMAGE}" -f Dockerfile .
fi

# ---- 2. 部署前给旧容器镜像打回滚锚点 ---------------------------------------
echo "==> [3/5] 部署前保护当前运行镜像（回滚锚点）"
if docker inspect "${CONTAINER_NAME}" >/dev/null 2>&1; then
  OLD_IMAGE_ID="$(docker inspect "${CONTAINER_NAME}" --format '{{.Image}}')"
  ROLLBACK_TAG="${IMAGE_NAME}:rollback-pre-phase2-$(date +%Y%m%d-%H%M%S)"
  docker tag "${OLD_IMAGE_ID}" "${ROLLBACK_TAG}"
  echo "    旧容器镜像 ${OLD_IMAGE_ID}"
  echo "    已标记回滚 tag: ${ROLLBACK_TAG}"
else
  echo "    未发现旧容器 ${CONTAINER_NAME}，跳过回滚标记"
fi

# ---- 3. 重建容器（注意：镜像名必须出现在所有 -v 选项之后）------------------
echo "==> [4/5] 重建容器 ${CONTAINER_NAME}（真机 ${CONTAINER_LAUNCH}）"
docker stop "${CONTAINER_NAME}" >/dev/null 2>&1 || true
docker rm "${CONTAINER_NAME}" >/dev/null 2>&1 || true

docker run -d --name "${CONTAINER_NAME}" \
  --network host \
  --privileged \
  --restart=unless-stopped \
  --env-file "${MQTT_ENV_FILE}" \
  -v /dev:/dev \
  -v "${WORKSPACE_DIR}":/ws \
  -v "${OTA_DATA_DIR}":/opt/roto_ws/data/ota \
  -v "${VOICE_DATA_DIR}":/opt/roto_ws/data/voice \
  -v "${ROTO_DATA_DIR}":/var/lib/roto \
  -v /etc/localtime:/etc/localtime:ro \
  "${IMAGE}" \
  bash -c "source /opt/ros/humble/setup.bash && source /opt/roto_ws/install/setup.bash && ros2 launch ${CONTAINER_LAUNCH}"

# ---- 4. 启动健康检查 --------------------------------------------------------
echo "==> [5/5] 等待节点启动（12s）并检查容器状态 / 云连接"
sleep 12

if [ "$(docker inspect -f '{{.State.Running}}' "${CONTAINER_NAME}" 2>/dev/null || echo false)" != "true" ]; then
  echo "ERROR: 容器 ${CONTAINER_NAME} 启动后未处于 running，最后 60 行日志：" >&2
  docker logs "${CONTAINER_NAME}" --tail 60 2>&1 | grep -vE "crashpad|prctl" >&2 || true
  exit 1
fi

docker ps --filter "name=${CONTAINER_NAME}" \
  --format '容器状态: {{.Names}} | {{.Status}} | 镜像 {{.Image}}'

docker logs "${CONTAINER_NAME}" --since 2m 2>&1 \
  | grep -vE "crashpad|prctl" \
  | grep -E "Connected to cloud MQTT|Connected to local MQTT|driver_rfid started|SQLite|账本" \
  | tail -12 || true

cat <<EOF

部署完成：${IMAGE}
- 真机 launch : ${CONTAINER_LAUNCH}
- SQLite 账本 : 宿主 ${ROTO_DATA_DIR}/book.db -> 容器 /var/lib/roto/book.db
                （首次启动自动建表，含 action_authorized_tags）
- 实时日志    : docker logs -f ${CONTAINER_NAME} 2>&1 | grep -E "rfid|cloud MQTT|SQLite"
- 回滚        : docker stop ${CONTAINER_NAME} && docker rm ${CONTAINER_NAME}
                然后用 rollback-pre-phase2-* tag 按本脚本的 docker run 参数重建
- 手动 RFID 验证（无需订单）：见 docs/02-RFID驱动实现方案.md §14.6
EOF
