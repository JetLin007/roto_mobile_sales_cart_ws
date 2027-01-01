#!/usr/bin/env bash
# =============================================================================
# docker_setup_algo.sh — 算法容器部署脚本（方案 A：算法跑在 RK3588 板上独立容器）
# -----------------------------------------------------------------------------
# 与车端 roto-cart 容器完全解耦：
#   - 算法容器用 host 网络 + ROS_DOMAIN_ID=0 + CycloneDDS，与车端容器同 DDS 域，
#     topic 自动发现互通（/chassis/status、/auto/* 零配置可达）。
#   - 算法消息类型（robot_msgs 的 CmdVel/ChassisStatus/AutoNavMode）通过同构挂载
#     车端工作区 /ws（含 symlink-install 的 install/build/src）获得，算法容器不重复
#     编译车端代码。
#   - 算法容器挂了 / 重启不影响车端 roto-cart；车端重启也不影响算法容器。
#
# 用法：
#   bash scripts/docker_setup_algo.sh                 # 构建 + 启动算法容器
#   SKIP_BUILD=1 bash scripts/docker_setup_algo.sh    # 跳过构建
#   STOP=1 bash scripts/docker_setup_algo.sh          # 停止并移除算法容器
# =============================================================================
set -euo pipefail

WORKSPACE_DIR="/data/workspace/roto_mobile_sales_cart_ws"
ALGO_DIR="${WORKSPACE_DIR}/algo"
IMAGE_NAME="roto-algo"
IMAGE_TAG="dev"
IMAGE="${IMAGE_NAME}:${IMAGE_TAG}"
CONTAINER_NAME="roto-algo"

# 车端编译产物（含 robot_msgs 消息定义）——算法容器挂载来 source
CARTE_INSTALL_DIR="${WORKSPACE_DIR}/install"

# ---- 停止模式 ----
if [ "${STOP:-0}" = "1" ]; then
  echo "==> 停止并移除算法容器 ${CONTAINER_NAME}"
  docker stop "${CONTAINER_NAME}" >/dev/null 2>&1 || true
  docker rm "${CONTAINER_NAME}" >/dev/null 2>&1 || true
  echo "    已停止（车端 roto-cart 不受影响）"
  exit 0
fi

# ---- 前置检查 ----
if [ ! -d "${CARTE_INSTALL_DIR}" ]; then
  echo "ERROR: 找不到车端编译产物 ${CARTE_INSTALL_DIR}" >&2
  echo "       请先在车端容器内 colcon build（robot_msgs 消息定义在此）" >&2
  exit 1
fi

mkdir -p "${ALGO_DIR}"

# ---- 1. 构建算法镜像 ----
if [ "${SKIP_BUILD:-0}" = "1" ]; then
  echo "==> SKIP_BUILD=1，校验已有镜像 ${IMAGE}"
  docker image inspect "${IMAGE}" >/dev/null
else
  echo "==> 构建算法镜像 ${IMAGE}"
  docker build -t "${IMAGE}" -f "${ALGO_DIR}/Dockerfile" "${ALGO_DIR}"
fi

# ---- 2. 启动算法容器 ----
echo "==> 启动算法容器 ${CONTAINER_NAME}"
docker stop "${CONTAINER_NAME}" >/dev/null 2>&1 || true
docker rm "${CONTAINER_NAME}" >/dev/null 2>&1 || true

# host 网络 + 同 DDS 域：与车端容器 topic 自动互通
# 关键：宿主 install 是 roto-builder 以 --symlink-install 在 /ws 前缀下构建的，
#   包级 local_setup.bash 与 PYTHONPATH hook 是指向 /ws/build、/ws/src 的绝对
#   符号链接，只挂 install 到 /opt/roto_ws 会导致链接悬空、robot_msgs 无法 import。
#   因此把整个工作区以同构路径 /ws 只读挂入；/opt/roto_ws/install 保留用于将来
#   可重定位（非 symlink-install）的独立产物。
# 启动命令统一走镜像 CMD（ros2 launch launch_algo.launch.py），不再单独覆盖
docker run -d --name "${CONTAINER_NAME}" \
  --network host \
  --restart=unless-stopped \
  -e ROS_DOMAIN_ID=0 \
  -e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \
  -v "${WORKSPACE_DIR}":/ws:ro \
  -v "${ALGO_DIR}":/opt/algo_ws \
  -v "${CARTE_INSTALL_DIR}":/opt/roto_ws/install:ro \
  -v /etc/localtime:/etc/localtime:ro \
  "${IMAGE}"

# ---- 3. 健康检查 ----
echo "==> 等待节点启动（8s）"
sleep 8

if [ "$(docker inspect -f '{{.State.Running}}' "${CONTAINER_NAME}" 2>/dev/null || echo false)" != "true" ]; then
  echo "ERROR: 算法容器未 running，日志：" >&2
  docker logs "${CONTAINER_NAME}" --tail 40 2>&1 | grep -vE "crashpad|prctl" >&2 || true
  exit 1
fi

cat <<EOF

算法容器已启动：${CONTAINER_NAME}
- DDS 互通  : host 网络 + ROS_DOMAIN_ID=0 + CycloneDDS（与车端同域）
- 消息类型  : 同构挂载车端工作区到 /ws（symlink-install 产物），import robot_msgs
- 实时日志  : docker logs -f ${CONTAINER_NAME}
- 验证链路  :
    1. 车端容器需已运行（roto-builder）且 app_auto_nav 已启用
       （AUTO_NAV_ENABLED=1 启动车端 launch）
    2. 本 demo 启动即发 ARM 请求 → /auto/mode_cmd
    3. 算法发 /auto/cmd_vel（0.3m/s 前进 + 超声波避障）
- 替换算法  : 把 algo_demo_node.py 换成你的感知/规划/控制节点，
              并在 launch_algo.launch.py 的 ExecuteProcess 中登记即可
              （独立 Python 脚本无需做成 ROS2 包）
- 停止算法  : STOP=1 bash scripts/docker_setup_algo.sh
EOF
