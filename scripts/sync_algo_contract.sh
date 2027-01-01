#!/usr/bin/env bash
# =============================================================================
# sync_algo_contract.sh — 从车端主仓一键同步算法契约到 roto-algo-contract 仓
# -----------------------------------------------------------------------------
# 单向同步（主仓 -> 契约仓），算法团队对契约仓只读：
#   1. robot_msgs/msg/ 下算法相关的 11 个 .msg（清单见下方 ALGO_MSGS）
#   2. docs/算法对接节点.md（权威 topic 契约）
#   3. robot_msgs/CMakeLists.txt（按 ALGO_MSGS 清单自动再生成，勿手改）
#
# 契约仓的 README.md、package.xml 由契约仓自管，本脚本不覆盖。
#
# 用法：
#   bash scripts/sync_algo_contract.sh              # 同步 + 本地提交（如有变更）
#   bash scripts/sync_algo_contract.sh --check      # 同步后在 roto-builder 容器内编译校验
#   bash scripts/sync_algo_contract.sh --push       # 同步 + 提交 + 推送到 GitHub
#   bash scripts/sync_algo_contract.sh --no-commit  # 只改文件，不提交（供人工 review）
#   bash scripts/sync_algo_contract.sh --help
#
# 可调环境变量：
#   CONTRACT_DIR=/path/to/clone   契约仓本地工作副本（默认 build/roto-algo-contract，
#                                 位于 ROS build/ 目录内，已被 .gitignore 忽略）
#   CONTRACT_URL=git@github.com:JetLin007/roto-algo-contract.git
#   BUILDER_CONTAINER=roto-builder
# =============================================================================
set -euo pipefail

# ---- 路径与配置 -------------------------------------------------------------
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"

MSG_SRC_DIR="${WORKSPACE_DIR}/src/robot_msgs/msg"
DOC_SRC="${WORKSPACE_DIR}/docs/算法对接节点.md"

CONTRACT_URL="${CONTRACT_URL:-git@github.com:JetLin007/roto-algo-contract.git}"
CONTRACT_DIR="${CONTRACT_DIR:-${WORKSPACE_DIR}/build/roto-algo-contract}"
BUILDER_CONTAINER="${BUILDER_CONTAINER:-roto-builder}"

# 算法团队需要的消息闭包（新增/裁剪算法消息时只改这里，CMakeLists 会自动再生成）
ALGO_MSGS=(
  ProtocolHeader
  CmdVel
  ChassisStatus
  AutoNavMode
  AutoNavStatus
  GeoLocation
  RtkStatus
  RadarTarget
  RadarFrame
  PerceptionDetection
  PerceptionFrame
)

DO_COMMIT=1
DO_PUSH=0
DO_CHECK=0

for arg in "$@"; do
  case "$arg" in
    --push)      DO_PUSH=1 ;;
    --check)     DO_CHECK=1 ;;
    --no-commit) DO_COMMIT=0 ;;
    -h|--help)
      sed -n '2,30p' "$0"
      exit 0
      ;;
    *)
      echo "未知参数: $arg（用 --help 查看用法）" >&2
      exit 2
      ;;
  esac
done

echo "==> 车端工作区 : ${WORKSPACE_DIR}"
echo "==> 契约仓目录 : ${CONTRACT_DIR}"

# ---- 0. 源文件前置检查 -------------------------------------------------------
[ -d "${MSG_SRC_DIR}" ] || { echo "ERROR: 找不到消息源目录 ${MSG_SRC_DIR}" >&2; exit 1; }
[ -f "${DOC_SRC}" ]    || { echo "ERROR: 找不到契约文档 ${DOC_SRC}" >&2; exit 1; }

for m in "${ALGO_MSGS[@]}"; do
  [ -f "${MSG_SRC_DIR}/${m}.msg" ] || {
    echo "ERROR: 清单中的消息不存在: ${MSG_SRC_DIR}/${m}.msg" >&2
    exit 1
  }
done

# ---- 1. 准备契约仓本地副本（不存在则 clone，存在则更新到 origin/main） -------
if [ ! -d "${CONTRACT_DIR}/.git" ]; then
  echo "==> 契约仓本地副本不存在，执行 clone"
  mkdir -p "$(dirname "${CONTRACT_DIR}")"
  git clone "${CONTRACT_URL}" "${CONTRACT_DIR}"
fi

ACTUAL_URL="$(git -C "${CONTRACT_DIR}" remote get-url origin)"
if [ "${ACTUAL_URL}" != "${CONTRACT_URL}" ]; then
  echo "ERROR: ${CONTRACT_DIR} 的 origin 不匹配" >&2
  echo "       期望: ${CONTRACT_URL}" >&2
  echo "       实际: ${ACTUAL_URL}" >&2
  echo "       如确认无误请用 CONTRACT_URL=<实际地址> 重跑，或更换 CONTRACT_DIR。" >&2
  exit 1
fi

if [ -n "$(git -C "${CONTRACT_DIR}" status --porcelain)" ]; then
  echo "ERROR: 契约仓工作区不干净，请先提交/暂存/清理后再同步：" >&2
  git -C "${CONTRACT_DIR}" status --short >&2
  exit 1
fi

git -C "${CONTRACT_DIR}" checkout main >/dev/null
git -C "${CONTRACT_DIR}" pull --ff-only origin main >/dev/null

# ---- 2. 同步 .msg（镜像清单：复制 + 删除清单外的过期 .msg） ------------------
MSG_DST_DIR="${CONTRACT_DIR}/robot_msgs/msg"
mkdir -p "${MSG_DST_DIR}"

for m in "${ALGO_MSGS[@]}"; do
  cp "${MSG_SRC_DIR}/${m}.msg" "${MSG_DST_DIR}/${m}.msg"
done

for f in "${MSG_DST_DIR}"/*.msg; do
  [ -e "$f" ] || continue
  b="$(basename "$f" .msg)"
  keep=0
  for m in "${ALGO_MSGS[@]}"; do
    if [ "$m" = "$b" ]; then keep=1; break; fi
  done
  if [ "$keep" = "0" ]; then
    echo "    删除清单外过期消息: msg/${b}.msg"
    rm -f "$f"
  fi
done

# ---- 3. 按清单再生成 CMakeLists.txt -----------------------------------------
CMAKE_FILE="${CONTRACT_DIR}/robot_msgs/CMakeLists.txt"
{
  cat <<'CMAKE_HEAD'
# 算法对接契约消息子集（由 scripts/sync_algo_contract.sh 按清单自动生成，请勿手改）。
# 完整车端包还包含订单/RFID/OTA 等业务消息，算法团队不需要。
cmake_minimum_required(VERSION 3.8)
project(robot_msgs)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
CMAKE_HEAD
  for m in "${ALGO_MSGS[@]}"; do
    printf '  "msg/%s.msg"\n' "$m"
  done
  cat <<'CMAKE_TAIL'
  DEPENDENCIES std_msgs builtin_interfaces
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
CMAKE_TAIL
} > "${CMAKE_FILE}"

# ---- 4. 同步契约文档 ---------------------------------------------------------
mkdir -p "${CONTRACT_DIR}/docs"
cp "${DOC_SRC}" "${CONTRACT_DIR}/docs/算法对接节点.md"

# ---- 5. 变更摘要 -------------------------------------------------------------
echo "==> 同步完成，契约仓变更："
if [ -z "$(git -C "${CONTRACT_DIR}" status --porcelain)" ]; then
  echo "    无变更，契约仓已是最新（origin/main）。"
else
  git -C "${CONTRACT_DIR}" status --short
  echo "---- diffstat ----"
  git -C "${CONTRACT_DIR}" diff --stat
  git -C "${CONTRACT_DIR}" diff --cached --stat
fi

# ---- 6. 可选：容器内 colcon 编译校验 ----------------------------------------
if [ "${DO_CHECK}" = "1" ]; then
  echo "==> --check：在容器 ${BUILDER_CONTAINER} 内编译契约消息包"
  if ! docker ps --format '{{.Names}}' | grep -qx "${BUILDER_CONTAINER}"; then
    echo "ERROR: 容器 ${BUILDER_CONTAINER} 未运行，无法做编译校验" >&2
    exit 1
  fi
  CHECK_WS="/tmp/contract_check_ws"
  docker exec "${BUILDER_CONTAINER}" rm -rf "${CHECK_WS}"
  docker exec "${BUILDER_CONTAINER}" mkdir -p "${CHECK_WS}/src"
  docker cp "${CONTRACT_DIR}/robot_msgs" "${BUILDER_CONTAINER}:${CHECK_WS}/src/robot_msgs" >/dev/null
  docker exec "${BUILDER_CONTAINER}" bash -c \
    "source /opt/ros/humble/setup.bash && cd ${CHECK_WS} && colcon build --packages-select robot_msgs"
  echo "==> 编译校验通过（${BUILDER_CONTAINER}:${CHECK_WS}）"
fi

# ---- 7. 提交 / 推送 ----------------------------------------------------------
SRC_SHA="$(git -C "${WORKSPACE_DIR}" rev-parse --short HEAD 2>/dev/null || echo unknown)"
SRC_DIRTY=""
if [ -n "$(git -C "${WORKSPACE_DIR}" status --porcelain 2>/dev/null)" ]; then
  SRC_DIRTY="（注意：源工作区有未提交改动，本次同步内容可能超出 ${SRC_SHA}）"
fi

if [ "${DO_COMMIT}" = "1" ]; then
  git -C "${CONTRACT_DIR}" add -A
  if git -C "${CONTRACT_DIR}" diff --cached --quiet; then
    echo "==> 无需提交。"
  else
    MSG_LIST="$(IFS=,; echo "${ALGO_MSGS[*]}")"
    git -C "${CONTRACT_DIR}" commit -m "$(cat <<EOF
chore(contract): sync from roto-cart ${SRC_SHA}

同步算法对接契约：
- robot_msgs: ${#ALGO_MSGS[@]} 个算法相关消息（${MSG_LIST}）
- docs/算法对接节点.md
源提交: ${SRC_SHA}${SRC_DIRTY}
EOF
)"
    echo "==> 已在契约仓生成本地提交：$(git -C "${CONTRACT_DIR}" log --oneline -1)"
  fi

  if [ "${DO_PUSH}" = "1" ]; then
    echo "==> 推送到 ${CONTRACT_URL}"
    git -C "${CONTRACT_DIR}" push origin main
  else
    echo "==> 未推送（确认无误后执行：git -C \"${CONTRACT_DIR}\" push origin main，或重跑加 --push）"
  fi
else
  echo "==> --no-commit：文件已更新但未提交，请自行 review 后在 ${CONTRACT_DIR} 提交"
fi
