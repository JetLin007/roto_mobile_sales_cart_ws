#!/usr/bin/env bash
# rfid_uplink_check.sh — RFID 真机 -> ROS /cloud/rfid -> 云端 MQTT 上行链路一键诊断
#
# 仅用于现场排障：状态检查 / 手动盘点探针 / 云端抓包 / MQTT retained 判定。
# 不修改任何运行中容器、镜像或配置（probe 只向 ROS 发一条会话消息）。
#
# 用法:
#   bash rfid_uplink_check.sh status                  # 容器/云连接/设备/整车状态
#   bash rfid_uplink_check.sh probe [duration_ms]     # 发一次手动盘点会话(默认10000ms)
#   bash rfid_uplink_check.sh capture [seconds]       # 订阅云端 rfid/inventory 落盘
#   bash rfid_uplink_check.sh retain-check            # 无探针全新订阅, 判定 retained
#   bash rfid_uplink_check.sh all [duration_ms]       # 完整诊断(默认命令)
#
# 可用环境变量覆盖现场默认值:
#   RFID_CONTAINER=roto-builder
#   RFID_MQTT_ENV=/etc/roto/mqtt-auth.env
#   RFID_CART_ID=MC-TEST-001
set -uo pipefail

CONTAINER="${RFID_CONTAINER:-roto-builder}"
ENV_FILE="${RFID_MQTT_ENV:-/etc/roto/mqtt-auth.env}"
CART_ID="${RFID_CART_ID:-MC-TEST-001}"
RFID_TOPIC="rfid/inventory"
ROS_SETUP="source /opt/ros/humble/setup.bash && source /opt/roto_ws/install/setup.bash"

if [[ -t 1 ]]; then
  C_INFO=$'\033[1;36m'; C_OK=$'\033[1;32m'; C_WARN=$'\033[1;33m'
  C_ERR=$'\033[1;31m'; C_RST=$'\033[0m'
else
  C_INFO=""; C_OK=""; C_WARN=""; C_ERR=""; C_RST=""
fi

info() { echo "${C_INFO}[rfid-check]${C_RST} $*"; }
ok()   { echo "${C_OK}[PASS]${C_RST} $*"; }
warn() { echo "${C_WARN}[WARN]${C_RST} $*"; }
die()  { echo "${C_ERR}[ERROR]${C_RST} $*" >&2; exit 2; }

usage() {
  # 打印第 2 行起连续的头部注释块，遇到第一条非注释行即停止
  awk 'NR >= 2 {
    if ($0 ~ /^#/) { sub(/^# ?/, ""); print; next }
    exit
  }' "${BASH_SOURCE[0]}"
}

load_cloud_env() {
  [[ -r "$ENV_FILE" ]] || die "找不到云 MQTT 凭据文件 $ENV_FILE（可用 RFID_MQTT_ENV 覆盖）"
  # env 文件为简单 KEY=VALUE；source 期间临时关闭 nounset，避免文件内引用未定义变量
  set +u
  # shellcheck disable=SC1090
  source "$ENV_FILE"
  set -u
  : "${CLOUD_MQTT_HOST:?$ENV_FILE 缺少 CLOUD_MQTT_HOST}"
  : "${CLOUD_MQTT_USERNAME:?$ENV_FILE 缺少 CLOUD_MQTT_USERNAME}"
  : "${CLOUD_MQTT_PASSWORD:?$ENV_FILE 缺少 CLOUD_MQTT_PASSWORD}"
  CLOUD_MQTT_PORT="${CLOUD_MQTT_PORT:-1883}"
  CLOUD_MQTT_TOPIC_PREFIX="${CLOUD_MQTT_TOPIC_PREFIX:-cart/${CART_ID}/}"
  [[ "$CLOUD_MQTT_TOPIC_PREFIX" == */ ]] || CLOUD_MQTT_TOPIC_PREFIX+="/"
}

require_container() {
  docker inspect -f '{{.State.Running}}' "$CONTAINER" >/dev/null 2>&1 \
    || die "容器 $CONTAINER 不存在或未运行：docker ps -a --filter name=$CONTAINER"
}

# cloud_sub <监听秒数> <输出文件> [mosquitto_sub -F 格式串]
# 订阅超时返回非 0 属预期，统一 || true，由调用方按文件内容判定。
cloud_sub() {
  local secs="$1" out="$2" fmt="${3:-}"
  load_cloud_env
  if [[ -n "$fmt" ]]; then
    timeout "$((secs + 4))" mosquitto_sub \
      -h "$CLOUD_MQTT_HOST" -p "$CLOUD_MQTT_PORT" \
      -u "$CLOUD_MQTT_USERNAME" -P "$CLOUD_MQTT_PASSWORD" \
      -t "${CLOUD_MQTT_TOPIC_PREFIX}${RFID_TOPIC}" \
      -F "$fmt" -W "$secs" >"$out" 2>&1 || true
  else
    timeout "$((secs + 4))" mosquitto_sub \
      -h "$CLOUD_MQTT_HOST" -p "$CLOUD_MQTT_PORT" \
      -u "$CLOUD_MQTT_USERNAME" -P "$CLOUD_MQTT_PASSWORD" \
      -t "${CLOUD_MQTT_TOPIC_PREFIX}${RFID_TOPIC}" \
      -v -W "$secs" >"$out" 2>&1 || true
  fi
}

cmd_status() {
  info "== 容器 =="
  docker ps -a --filter "name=^/${CONTAINER}$" \
    --format '  {{.Names}} | {{.Image}} | {{.Status}}' || true
  docker inspect "$CONTAINER" \
    --format '  started={{.State.StartedAt}} restarts={{.RestartCount}} image={{.Image}}' 2>/dev/null || true

  info "== 云 MQTT 目标（密码不显示）=="
  load_cloud_env
  echo "  ${CLOUD_MQTT_HOST}:${CLOUD_MQTT_PORT}  topic=${CLOUD_MQTT_TOPIC_PREFIX}${RFID_TOPIC}  user=${CLOUD_MQTT_USERNAME}"

  info "== 现场设备 =="
  for d in /dev/ttyUSB10 /dev/cart_485_port0 /dev/cart_485_port1; do
    if [[ -e "$d" ]]; then
      ok "$d 存在"
    else
      case "$d" in
        /dev/ttyUSB10) warn "$d 不存在：RFID 读写器串口缺失（transport=auto 时应自动走 TCP）" ;;
        *) warn "$d 不存在：底盘/遥控 RS485 的 udev 别名缺失（会导致整车 FAULT，但不挡手动 RFID 探针）" ;;
      esac
    fi
  done

  # RFID 网口通道（厂家 OpenNetPort，手册 §3.1.5，默认 192.168.2.190:6000）
  local rfid_tcp_host="${RFID_TCP_HOST:-192.168.2.190}"
  local rfid_tcp_port="${RFID_TCP_PORT:-6000}"
  if timeout 2 bash -c "echo > /dev/tcp/${rfid_tcp_host}/${rfid_tcp_port}" 2>/dev/null; then
    ok "RFID TCP ${rfid_tcp_host}:${rfid_tcp_port} 可连（OpenNetPort 通道可用）"
  else
    warn "RFID TCP ${rfid_tcp_host}:${rfid_tcp_port} 不可连（auto 会回退串口；用网口时检查网线/读写器 IP/本机同网段）"
  fi

  info "== 最近 15 分钟 RFID / 云桥 / SQLite 日志 =="
  docker logs "$CONTAINER" --since 15m 2>&1 \
    | grep -vE "crashpad|prctl" \
    | grep -E "RFID reader opened|driver_rfid started|OpenNetPort|OpenComPort|auto open failed|Connected to cloud MQTT|账本|SQLite|session (START|FINAL)" \
    | tail -14 | sed 's/^/  /' || true

  info "== 整车状态（FAULT(6) 会挡真实订单，不挡手动探针）=="
  timeout 12 docker exec "$CONTAINER" bash -c \
    "$ROS_SETUP && ros2 service call /state/get robot_msgs/srv/StateGet" 2>/dev/null \
    | grep -E "system_state=|message=" | head -3 | sed 's/^/  /' \
    || warn "  /state/get 查询超时（state_mgr 未就绪？）"
}

cmd_probe() {
  local duration="${1:-10000}" task="${2:-}" ts
  [[ "$duration" =~ ^[0-9]+$ ]] || die "duration_ms 必须是数字，得到: $duration"
  [[ -n "$task" ]] || task="TASK-DIAG-$(date +%H%M%S)"
  ts="$(( $(date +%s) * 1000 ))"
  require_container
  info "发送手动盘点会话 task=$task duration=${duration}ms（绕过订单/状态机）"
  # YAML 外层用单引号；整个 bash -c 用双引号以便展开本脚本变量，内层协议版本转义 \"
  docker exec "$CONTAINER" bash -c \
    "$ROS_SETUP && ros2 topic pub --once -w 1 /rfid/session/start robot_msgs/msg/RfidSession '{header: {msg_id: ${task}-sess, timestamp_ms: ${ts}, protocol_version: \"1.3\", cart_id: ${CART_ID}}, task_id: ${task}, action_id: ACT-DIAG, transaction_id: ${task}-tx, cabinet_id: MERCH-01, action_ids: [ACT-DIAG], authorized_tags: [], duration_ms: ${duration}}'" \
    2>&1 | grep -vE "crashpad|prctl" | sed 's/^/  /' || true
  ok "会话请求已发布；驱动扫描窗口 ${duration}ms，外加约 5 轮确认后发出唯一 FINAL"
}

cmd_capture() {
  local secs="${1:-20}" out
  [[ "$secs" =~ ^[0-9]+$ ]] || die "capture 秒数必须是数字，得到: $secs"
  out="/tmp/rfid_capture_$(date +%Y%m%d_%H%M%S).log"
  load_cloud_env
  info "订阅 ${CLOUD_MQTT_TOPIC_PREFIX}${RFID_TOPIC} 共 ${secs}s，原始报文落盘 $out"
  cloud_sub "$secs" "$out" ""
  summarize_capture "$out"
}

summarize_capture() {
  local out="$1" lines finals live_finals retained_finals
  lines=$(grep -c "$RFID_TOPIC" "$out" 2>/dev/null || true)
  finals=$(grep -c '"is_final":true' "$out" 2>/dev/null || true)
  echo "  云端收到 rfid/inventory 行数: ${lines:-0}，其中 FINAL: ${finals:-0}"
  # -F 行结构为 "<topic> retain=<0|1> qos=<n> <json>"；-v 原始行没有 retain 字段
  if grep -q ' retain=[01] ' "$out" 2>/dev/null; then
    live_finals=$(grep '"is_final":true' "$out" | grep -c 'retain=0' || true)
    retained_finals=$(grep '"is_final":true' "$out" | grep -c 'retain=1' || true)
    echo "    拆解: 本次会话实时 FINAL=${live_finals:-0}，订阅瞬间 broker 投递的旧 retained FINAL=${retained_finals:-0}"
  fi
  if [[ "${finals:-0}" -ge 1 ]]; then
    ok "抓到 FINAL 帧，最新一帧关键字段："
    grep '"is_final":true' "$out" | tail -1 \
      | grep -oE '"(msg_id|task_id|verification_result)":"[^"]*"|"timestamp":[0-9]+' \
      | sed 's/^/    /' || true
  else
    warn "未抓到 FINAL：确认探针会话已发、读写器在响、窗口足够（默认 10s），并查驱动日志"
  fi
  info "完整抓包文件（含真实 EPC，确认后可删）: $out"
}

cmd_retain_check() {
  local out
  out="/tmp/rfid_retain_$(date +%Y%m%d_%H%M%S).log"
  info "不触发探针，全新订阅 3s 检查 broker retained 最后一帧 ..."
  cloud_sub 3 "$out" '%t retain=%r qos=%q'
  if [[ ! -s "$out" ]]; then
    warn "broker 上没有 ${RFID_TOPIC} 的 retained 消息（UI/新订阅者重启后收不到历史 FINAL）"
    echo "       处置: 先执行 '$0 probe 10000'，或直接 '$0 all'"
    echo "       若探针 FINAL 已上云但这里仍为空，说明运行镜像早于 retain 修复(sha256:ab6d45502a76)，需重建"
    return 1
  fi
  sed 's/^/  /' "$out"
  if grep -q 'retain=1' "$out"; then
    ok "检测到 retain=1 的 FINAL：任何订阅方（云端 UI/模拟器/调试工具）重连都会立即收到最后一次盘点结果"
    return 0
  fi
  warn "收到消息但 retain 全为 0：是实时帧而非 broker 保留帧（若此时正好有会话在跑属正常，会话结束后再测）"
  return 1
}

cmd_all() {
  local duration="${1:-10000}" cap rc=0
  [[ "$duration" =~ ^[0-9]+$ ]] || die "duration_ms 必须是数字，得到: $duration"
  cap="/tmp/rfid_uplink_$(date +%Y%m%d_%H%M%S).log"

  info "########## RFID 上行链路一键诊断（容器=$CONTAINER 车=$CART_ID）##########"
  cmd_status
  echo

  info "步骤 A/3：先看 broker 当前 retained 基线（不触发探针）"
  cmd_retain_check || true
  echo

  info "步骤 B/3：后台云端抓包 30s（带 retain 标志），2s 后发送 ${duration}ms 探针会话"
  load_cloud_env
  cloud_sub 30 "$cap" '%t retain=%r qos=%q payload=%p' &
  local subpid=$!
  sleep 2
  cmd_probe "$duration" "TASK-DIAG-$(date +%H%M%S)"
  info "等待抓包窗口结束（扫描 + 5 轮确认，约 20s，勿中断）..."
  wait "$subpid" || true
  summarize_capture "$cap"
  echo

  info "步骤 C/3：会话结束后全新订阅，复验 FINAL 已被 broker retain"
  sleep 2
  if cmd_retain_check; then
    echo
    ok "诊断完成：车端 RFID -> ROS -> 云 MQTT -> retained 全链路正常"
    info "现在重启云端 UI 应立即显示 retained 标签；若 UI 仍空，问题在 UI 侧（broker 地址/订阅前缀/订单过滤）"
  else
    rc=1
    echo
    warn "retained 复验未通过：若步骤 B 已抓到 FINAL，说明运行镜像不含 retain 修复"
    echo "       重建部署: cd /data/workspace/roto_mobile_sales_cart_ws && SKIP_BUILD=0 bash scripts/docker_setup_phase2.sh"
  fi
  info "本次抓包文件（含真实 EPC，确认后可删）: $cap"
  return "$rc"
}

cmd="${1:-all}"
if [[ $# -gt 0 ]]; then shift; fi
case "$cmd" in
  status)       cmd_status ;;
  probe)         cmd_probe "${1:-10000}" "${2:-}" ;;
  capture)       cmd_capture "${1:-20}" ;;
  retain-check)  cmd_retain_check ;;
  all)           cmd_all "${1:-10000}" ;;
  -h|--help|help) usage ;;
  *) echo "未知命令: $cmd"; echo; usage; exit 2 ;;
esac
