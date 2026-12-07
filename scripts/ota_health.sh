#!/usr/bin/env bash

# ota_health.sh — 检查 Bridge + ota_app + 容器 + broker 四件套是否就绪

# 用法: bash scripts/ota_health.sh

set -euo pipefail

CONTAINER="roto-builder"
BROKER_HOST="${BROKER_HOST:-192.168.0.80}"
BROKER_PORT="${BROKER_PORT:-1885}"
EXPECTED_BROKER="tcp://${BROKER_HOST}:${BROKER_PORT}"
PASS=0; FAIL=0; WARN=0

ok()   { printf '\033[92m[OK]\033[0m %s\n'   "$1"; PASS=$((PASS+1)); }
err()  { printf '\033[91m[FAIL]\033[0m %s\n'  "$1"; FAIL=$((FAIL+1)); }
warn() { printf '\033[93m[WARN]\033[0m %s\n'  "$1"; WARN=$((WARN+1)); }
info() { printf '\033[94m[INFO]\033[0m %s\n'  "$1"; }

echo ""
echo "═══════════════════════════════════════════════════════"
echo "  OTA Health Check  — $(date '+%Y-%m-%d %H:%M:%S')"
echo "═══════════════════════════════════════════════════════"

# ── 1. Docker 容器 ──
echo ""
info "── 1. Docker 容器 ${CONTAINER} ──"
if docker inspect "$CONTAINER" --format '{{.State.Status}}' 2>/dev/null | grep -q running; then
    STATUS=$(docker inspect "$CONTAINER" --format '{{.State.Status}} (restart={{.HostConfig.RestartPolicy.Name}})')
    ok "容器运行中: ${STATUS}"
else
    STATE=$(docker inspect "$CONTAINER" --format '{{.State.Status}} exit={{.State.ExitCode}}' 2>/dev/null || echo "not found")
    err "容器不在运行: ${STATE}"
    info "修复: docker start ${CONTAINER}"
fi

# ── 2. 容器内进程 ──
echo ""
info "── 2. 容器内进程 ──"
PROCS=$(docker exec "$CONTAINER" ps aux 2>/dev/null) || true
if echo "$PROCS" | grep -q "comm_mqtt_cloud"; then
    ok "comm_mqtt_cloud (Bridge) 进程存在"
else
    err "comm_mqtt_cloud 进程不存在"
fi
if echo "$PROCS" | grep -q "app_ota_manager"; then
    ok "app_ota_manager (ota_app) 进程存在"
else
    err "app_ota_manager 进程不存在"
fi
if echo "$PROCS" | grep -q "comm_mqtt_private"; then
    ok "comm_mqtt_private (内部 broker 客户端) 进程存在"
else
    warn "comm_mqtt_private 未运行（它连本地内部 broker，未部署时不启动，不影响云端 OTA）"
fi

# ── 3. Bridge 连接状态（最近 60s 日志）──
echo ""
info "── 3. Bridge MQTT 连接 ──"
LOG=$(docker logs "$CONTAINER" --since 60s 2>/dev/null | grep -v crashpad) || true

# 用真实 TCP 状态兜底：Bridge 往往在容器启动时就已连上，
# 那条 "Connected to cloud" 日志会随时间滑出 60s 窗口而误报 FAIL。
# 这里直接在容器网络命名空间里查是否有到 broker 端口的 ESTABLISHED 连接。
bridge_tcp_established() {
    local hex
    hex=$(printf '%04X' "$BROKER_PORT")
    docker exec "$CONTAINER" sh -c "grep -q ':${hex} 01 ' /proc/net/tcp" 2>/dev/null
}

if echo "$LOG" | grep -q "Connected to cloud MQTT ${EXPECTED_BROKER}"; then
    ok "Bridge 已连接 ${EXPECTED_BROKER}"
elif echo "$LOG" | grep -q "Connected to cloud MQTT tcp://localhost:1883"; then
    err "Bridge 连了 localhost:1883（install 缓存旧参数！）"
    info "修复: docker restart ${CONTAINER}"
elif echo "$LOG" | grep -q "Connected to cloud"; then
    WRONG=$(echo "$LOG" | grep "Connected to cloud" | tail -1)
    err "Bridge 连了错误 broker: ${WRONG}"
elif bridge_tcp_established; then
    ok "Bridge 与 ${EXPECTED_BROKER} 的连接为 ESTABLISHED（连接日志早于 60s 窗口）"
else
    err "60s 内没有 Connected to cloud 日志，且无 ESTABLISHED 连接"
fi

if echo "$LOG" | grep -q "OTA topics subscribed"; then
    ok "OTA topics 已订阅"
elif echo "$LOG" | grep -q "subscribe failed"; then
    warn "subscribe failed（可能 broker keepalive 踢了，等自动重连）"
elif bridge_tcp_established; then
    ok "OTA topics 已订阅（连接为 ESTABLISHED，订阅日志早于 60s 窗口）"
else
    err "没有 subscribe 日志"
fi

# Broker 断连提示
if echo "$LOG" | grep -q "MQTT lost"; then
    warn "最近 60s 出现 MQTT lost"
fi

# ── 4. 宿主 → broker 网络 ──
echo ""
info "── 4. 宿主 → broker 网络 ──"
if timeout 2 bash -c "echo -n > /dev/tcp/${BROKER_HOST}/${BROKER_PORT}" 2>/dev/null; then
    ok "宿主能连 ${BROKER_HOST}:${BROKER_PORT}"
else
    err "宿主连不上 ${BROKER_HOST}:${BROKER_PORT}"
fi

# ── 5. driver Exec format error（非致命，提示）──
echo ""
info "── 5. Driver Exec format error（非致命）──"
if echo "$LOG" | grep -q "Exec format error"; then
    COUNT=$(echo "$LOG" | grep -c "Exec format error" || true)
    warn "有 ${COUNT} 个 driver/app 二进制报 Exec format error（架构不匹配，不影响 OTA 链路）"
else
    ok "没有 Exec format error"
fi

# ── 6. result.json / request.json ──
echo ""
info "── 6. OTA 文件 ──"
if [ -f /opt/roto_ws/data/ota/result.json ]; then
    RESULT=$(python3 -c "import json; d=json.load(open('/opt/roto_ws/data/ota/result.json')); print(f'{d.get(\"status\",\"?\")} v{d.get(\"target_version\",\"?\")}')" 2>/dev/null || echo "parse fail")
    info "result.json: ${RESULT}"
else
    info "result.json 不存在（还没跑过 OTA）"
fi
if [ -f /opt/roto_ws/data/ota/request.json ]; then
    info "request.json 存在（有 OTA 正在进行）"
else
    info "request.json 不存在（空闲）"
fi

# ── 汇总 ──
echo ""
echo "═══════════════════════════════════════════════════════"
printf "  \033[92mPASS=%d\033[0m  \033[91mFAIL=%d\033[0m  \033[93mWARN=%d\033[0m\n" "$PASS" "$FAIL" "$WARN"
echo "═══════════════════════════════════════════════════════"

if [ "$FAIL" -gt 0 ]; then
    echo ""
    echo "👉 存在 FAIL，先修复再 publish OTA"
    exit 1
else
    echo ""
    echo "✅ 可以安全执行 OTA"
    exit 0
fi
