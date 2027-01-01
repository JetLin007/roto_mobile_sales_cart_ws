#!/usr/bin/env bash
# =============================================================================
# record_algo_bag.sh — 录制算法团队样本数据集（rosbag2）
# -----------------------------------------------------------------------------
# 在车端 RK3588 上录制算法订阅的全部输入 + /auto/* 对照输出，录完的 bag 直接
# 交给第三方算法团队离线播放开发（他们看不到车端主仓，bag 是核心数据交付物）。
#
# 运行位置（二选一，脚本自动识别）：
#   1) 宿主直接运行：通过 docker exec 进入运行中的车端容器录制（默认 roto-builder，
#      可用 CONTAINER=roto-cart 覆盖为生产容器）；
#   2) 容器内运行：docker exec -it <容器> bash /ws/scripts/record_algo_bag.sh ...
#
# 两种档位：
#   core（默认） 只录压缩图像（鱼眼/前彩 JPEG + 深度 compressedDepth）+ 全部
#                传感器/底盘/auto 话题，60s 约几百 MB，适合日常样本与联调。
#   --full       改录 raw 图像 + 深度点云，信息无损但体积大（60s 可达数 GB），
#                仅在 USB/磁盘空间充足、需要图像级原始数据时使用。
#
# 用法：
#   bash scripts/record_algo_bag.sh                 # core 档录 60s
#   bash scripts/record_algo_bag.sh -d 120          # 录 120s
#   bash scripts/record_algo_bag.sh --full -d 60    # 全量原始数据录 60s
#   bash scripts/record_algo_bag.sh -n site_a_run1  # 自定义 bag 名
#   bash scripts/record_algo_bag.sh --list          # 只打印本档位 topic 清单
#
# 输出：data/bags/<档位>_<名称>_<时间戳>/（宿主路径，data/ 已被 .gitignore 忽略；
#       容器内对应 /ws/data/bags/...，录制结束自动 ros2 bag info 打印摘要）
#
# 注意：bag 必须在整车 launch（launch_board.launch.py）+ 全部传感器接线后录制；
#       未启动的话题会被 rosbag 等待，期间无消息，录前可用 --list 与 ros2 topic list 核对。
# =============================================================================
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"

CONTAINER="${CONTAINER:-roto-builder}"
DURATION=60
NAME=""
FULL=0
LIST_ONLY=0

while [[ $# -gt 0 ]]; do
  case "$1" in
    --full)        FULL=1; shift ;;
    --list)        LIST_ONLY=1; shift ;;
    -d|--duration) DURATION="${2:?需要秒数}"; shift 2 ;;
    -n|--name)     NAME="${2:?需要名称}"; shift 2 ;;
    -h|--help)     sed -n '2,32p' "$0"; exit 0 ;;
    *) echo "未知参数: $1（用 --help 查看用法）" >&2; exit 2 ;;
  esac
done

# ---- topic 清单（与 docs/算法对接节点.md 契约保持一致） ----------------------
COMMON_TOPICS=(
  /chassis/status
  /sensor/imu/data
  /sensor/imu/mag
  /sensor/rtk/fix
  /sensor/rtk/geo
  /sensor/rtk/status
  /sensor/radar/targets
  /sensor/ultrasonic/ul_f_1 /sensor/ultrasonic/ul_f_2 /sensor/ultrasonic/ul_f_3 /sensor/ultrasonic/ul_f_4
  /sensor/ultrasonic/ul_b_1 /sensor/ultrasonic/ul_b_2 /sensor/ultrasonic/ul_b_3 /sensor/ultrasonic/ul_b_4
  /sensor/ultrasonic/ul_l /sensor/ultrasonic/ul_r
  /perception/detections
  /auto/cmd_vel
  /auto/heartbeat
  /auto/mode_cmd
  /auto/cmd_vel_safe
  /auto/nav_status
)

# core 档：压缩图像（带宽友好）
CORE_IMAGE_TOPICS=(
  /camera_fisheye_left/image_raw/compressed
  /camera_fisheye_right/image_raw/compressed
  /camera_front/color/image_raw/compressed
  /camera_front/depth/image_raw/compressedDepth
)

# full 档：原始图像 + 点云
FULL_IMAGE_TOPICS=(
  /camera_fisheye_left/image_raw
  /camera_fisheye_right/image_raw
  /camera_front/color/image_raw
  /camera_front/depth/image_raw
  /camera_front/depth/points
)

if [ "${FULL}" = "1" ]; then
  PROFILE="full"
  TOPICS=("${COMMON_TOPICS[@]}" "${FULL_IMAGE_TOPICS[@]}")
  EST_MB_PER_S=110          # raw 双目鱼眼 + VGA RGB/深度 + 点云的粗略上限
  MIN_FREE_MB=20480         # full 档要求至少 20GB 可用
else
  PROFILE="core"
  TOPICS=("${COMMON_TOPICS[@]}" "${CORE_IMAGE_TOPICS[@]}")
  EST_MB_PER_S=8            # 压缩图像 + 低速传感器的粗略估计
  MIN_FREE_MB=3072
fi

if [ "${LIST_ONLY}" = "1" ]; then
  echo "==> 档位: ${PROFILE}，共 ${#TOPICS[@]} 个 topic："
  printf '  %s\n' "${TOPICS[@]}"
  exit 0
fi

# ---- 输出目录 ---------------------------------------------------------------
TIMESTAMP="$(date +%Y%m%d_%H%M%S)"
BAG_NAME="${NAME:-algo_sample}_${PROFILE}_${TIMESTAMP}"
HOST_BAG_DIR="${WORKSPACE_DIR}/data/bags/${BAG_NAME}"
# 只创建父目录；最终 bag 目录必须不存在，ros2 bag record -o 会自行创建
mkdir -p "$(dirname "${HOST_BAG_DIR}")"

# ---- 运行环境识别：容器内本地执行 vs 宿主 docker exec ------------------------
IN_CONTAINER=0
if [ -f /.dockerenv ] || { [ -d /opt/ros/humble ] && [ -d /ws/install ]; }; then
  IN_CONTAINER=1
fi

if [ "${IN_CONTAINER}" = "1" ]; then
  BAG_DIR="${HOST_BAG_DIR}"
  RUN_PREFIX=(bash -lc)
  ROS_SETUP="source /opt/ros/humble/setup.bash && source ${WORKSPACE_DIR}/install/setup.bash 2>/dev/null || source /ws/install/setup.bash"
else
  BAG_DIR="/ws/data/bags/${BAG_NAME}"
  if ! docker ps --format '{{.Names}}' | grep -qx "${CONTAINER}"; then
    echo "ERROR: 容器 '${CONTAINER}' 未运行（可用 CONTAINER=<名称> 指定车端容器）" >&2
    echo "       当前运行中的容器：" >&2
    docker ps --format '         - {{.Names}} ({{.Image}})' >&2
    exit 1
  fi
  ROS_SETUP="source /opt/ros/humble/setup.bash && source /ws/install/setup.bash"
fi

# ---- 磁盘空间预检（估算，可用 SKIP_DISK_CHECK=1 跳过） -----------------------
FREE_MB="$(df -Pm "${WORKSPACE_DIR}/data/bags" | awk 'NR==2 {print $4}')"
NEED_MB=$(( DURATION * EST_MB_PER_S + 500 ))
if [ "${SKIP_DISK_CHECK:-0}" != "1" ] && [ "${FREE_MB}" -lt "${NEED_MB}" ]; then
  echo "ERROR: 磁盘空间不足（${PROFILE} 档 ${DURATION}s 估算需 ~${NEED_MB}MB，当前可用 ${FREE_MB}MB）" >&2
  echo "       建议：缩短 -d 时长、改用默认 core 档、清理 data/bags 旧数据，或 SKIP_DISK_CHECK=1 强制录制。" >&2
  exit 1
fi
if [ "${FREE_MB}" -lt "${MIN_FREE_MB}" ] && [ "${SKIP_DISK_CHECK:-0}" != "1" ]; then
  echo "WARN: 当前分区可用 ${FREE_MB}MB，低于 ${PROFILE} 档建议值 ${MIN_FREE_MB}MB，长录制可能写满。" >&2
fi

echo "==> 档位    : ${PROFILE}（${#TOPICS[@]} topics）"
echo "==> 时长    : ${DURATION}s（到时发 SIGINT，rosbag 会正常收尾）"
echo "==> 输出    : ${HOST_BAG_DIR}"
echo "==> 环境    : $([ "${IN_CONTAINER}" = "1" ] && echo "容器内本地" || echo "docker exec ${CONTAINER}")"
echo "==> 开始录制 ..."

TOPICS_STR="${TOPICS[*]}"
RECORD_CMD="${ROS_SETUP} && timeout -s INT ${DURATION} ros2 bag record -o '${BAG_DIR}' ${TOPICS_STR}"

set +e
if [ "${IN_CONTAINER}" = "1" ]; then
  bash -lc "${RECORD_CMD}"
  RC=$?
else
  docker exec "${CONTAINER}" bash -lc "${RECORD_CMD}"
  RC=$?
fi
set -e

# timeout 到时终止 ros2 是预期路径；以 metadata.yaml 是否生成判定成功
if [ ! -f "${HOST_BAG_DIR}/metadata.yaml" ]; then
  echo "ERROR: 录制失败或 bag 未正常收尾（exit=${RC}），检查容器内 ROS_DOMAIN_ID 与 topic 是否存在。" >&2
  exit 1
fi

echo "==> 录制结束（exit=${RC}，124/130 为超时正常停止），bag 摘要："
INFO_CMD="${ROS_SETUP} && ros2 bag info '${BAG_DIR}'"
if [ "${IN_CONTAINER}" = "1" ]; then
  bash -lc "${INFO_CMD}" || true
else
  docker exec "${CONTAINER}" bash -lc "${INFO_CMD}" || true
fi
echo "---- 磁盘占用 ----"
du -sh "${HOST_BAG_DIR}"
echo "==> 完成。把整个目录 ${HOST_BAG_DIR} 交付给算法团队；播放：ros2 bag play <bag目录> --clock"
