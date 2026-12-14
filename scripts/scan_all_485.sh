#!/usr/bin/env bash
# scan_all_485.sh — 一键扫描所有 cart_485_port*，找出每个口上的 Modbus 设备
# 用法: bash scripts/scan_all_485.sh
#       bash scripts/scan_all_485.sh --baud 9600,115200 --slaves 1-8

set -u

BAUD="${1:-9600,19200,38400,57600,115200,4800,2400}"
SLAVES="${2:-1-16}"
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PY="$SCRIPT_DIR/modbus_scan.py"

echo "============================================"
echo " 485 端口批量扫描"
echo " baud=$BAUD  slaves=$SLAVES"
echo "============================================"

PORTS=$(ls /dev/cart_485_port* 2>/dev/null | sort -V)
if [ -z "$PORTS" ]; then
  echo "[FAIL] 没有找到 /dev/cart_485_port* 别名。先确认 udev 规则已生效。"
  exit 1
fi

for port in $PORTS; do
  echo ""
  echo ">>> $port"
  python3 "$PY" scan --port "$port" --baud "$BAUD" --slaves "$SLAVES" 2>&1 | grep -E "HIT|DONE|FAIL|打开端口失败"
done

echo ""
echo "============================================"
echo " 扫描完毕。命中的 (baud/slave) 组合可直接用于:"
echo "   python3 scripts/modbus_scan.py read --port <p> --baud <b> --slave <s> --reg 0 --count 4"
echo "============================================"
