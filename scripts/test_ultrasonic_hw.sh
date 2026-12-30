#!/bin/bash
# =============================================================================
# test_ultrasonic_hw.sh — 超声波阵列硬件联调一键脚本
#
# 用途：
#   直接通过 Modbus-RTU 读取 E08/A05 超声波距离（不依赖 ROS2 DDS），
#   再通过生产容器 roto-builder-hw 的 /voice_play 让 audio1 播报。
#   （原方案走 ROS2 topic echo 在临时容器里 DDS discovery 不稳定，
#     改为直接读串口，最可靠。）
#
# 用法：
#   bash scripts/test_ultrasonic_hw.sh                # 单次测距 + 播报（左右通道）
#   bash scripts/test_ultrasonic_hw.sh --no-spk       # 只测距不播报
#   bash scripts/test_ultrasonic_hw.sh --ch front     # 测前组 A05（需接好硬件）
#   bash scripts/test_ultrasonic_hw.sh --loop 2       # 每 2 秒循环测距播报，Ctrl+C 退出
#
# 硬件前置：
#   - E08 转接模组接在 /dev/cart_485_us_side (Hub B port10)
#   - 左右 A24A 接在 E08 接口1/2
#   - audio1 接在 /dev/cart_485_audio1 (port2)，BY-E001 TTS 模块
# =============================================================================
set -euo pipefail

# ---- 参数 ----
SPEAK=1
TEST_CH="side"   # side=左右(E08) / front=前组(A05) / back=后组(A05)
LOOP_INTERVAL=0  # 0=单次；>0=循环间隔秒数

while [[ $# -gt 0 ]]; do
  case "$1" in
    --no-spk)  SPEAK=0 ;;
    --ch)      TEST_CH="$2"; shift ;;
    --loop)    LOOP_INTERVAL="$2"; shift ;;
    --help|-h)
      grep '^#' "$0" | sed 's/^# \?//'
      exit 0 ;;
    *) echo "未知参数: $1"; exit 1 ;;
  esac
  shift
done

# ---- 清理 ----
cleanup() {
  echo ""
  echo "[清理] 完成"
}
trap cleanup EXIT INT TERM

echo "============================================"
echo " 超声波硬件联调（直读 Modbus 串口）"
echo " 通道: $TEST_CH | 播报: $SPEAK | 循环: ${LOOP_INTERVAL}s"
echo "============================================"

# ---- 根据通道选串口和寄存器 ----
case "$TEST_CH" in
  side)
    SERIAL_PORT=/dev/cart_485_us_side
    REG=0x0106; COUNT=2    # E08 接口1=左, 接口2=右
    PROBE_LABELS=("左" "右")
    ;;
  front)
    SERIAL_PORT=/dev/cart_485_us_front
    REG=0x0106; COUNT=4    # A05 探头1~4
    PROBE_LABELS=("前左" "前中左" "前中右" "前右")
    ;;
  back)
    SERIAL_PORT=/dev/cart_485_us_back
    REG=0x0106; COUNT=4
    PROBE_LABELS=("后左" "后中左" "后中右" "后右")
    ;;
esac

# ---- 直读 Modbus（宿主 python3 + os+termios，不依赖 pyserial/Docker）----
read_ranges() {
  python3 - "$SERIAL_PORT" "$REG" "$COUNT" <<'PYEOF'
import os, sys, time, termios

port = sys.argv[1]
reg  = int(sys.argv[2], 0)
count = int(sys.argv[3])

fd = os.open(port, os.O_RDWR | os.O_NOCTTY)
attrs = termios.tcgetattr(fd)
attrs[0] = attrs[1] = attrs[3] = 0
attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
attrs[4] = attrs[5] = termios.B9600
termios.tcsetattr(fd, termios.TCSANOW, attrs)
termios.tcflush(fd, termios.TCIOFLUSH)

def crc16(data):
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if crc & 1 else crc >> 1
    return crc & 0xFFFF

req = bytes([0x01, 0x03, (reg >> 8) & 0xFF, reg & 0xFF,
             (count >> 8) & 0xFF, count & 0xFF])
crc = crc16(req)
frame = req + bytes([crc & 0xFF, (crc >> 8) & 0xFF])

termios.tcflush(fd, termios.TCIOFLUSH)
os.write(fd, frame)
time.sleep(1.5)  # E08 触发 A24A 测距 600~800ms
try:
    resp = os.read(fd, 128)
except BlockingIOError:
    resp = b''
os.close(fd)

if len(resp) < 5 or resp[1] & 0x80:
    for _ in range(count):
        print("NaN")
else:
    bc = resp[2]
    for i in range(0, bc, 2):
        val = (resp[3 + i] << 8) | resp[3 + i + 1]
        # 错误码 0xFFFF/0xEEEE/0xFFxx（无效）→ NaN
        if val >= 0xFF00 or val == 0:
            print("NaN")
        else:
            print(f"{val / 1000.0:.3f}")
PYEOF
}

# ---- 单次或循环 ----
to_cm() {
  awk -v v="$1" 'BEGIN { if (v == "NaN" || v == "") print "无效"; else printf "%d", v*100 }'
}

run_round() {
  echo "--- 测距 ---"
  RANGES_STR=$(read_ranges)
  RANGES=($RANGES_STR)
  for i in "${!PROBE_LABELS[@]}"; do
    echo "  ${PROBE_LABELS[$i]}: ${RANGES[$i]} m"
  done

  if [[ $SPEAK -eq 1 ]]; then
    # 拼播报文本
    TEXT=""
    for i in "${!PROBE_LABELS[@]}"; do
      TEXT="${TEXT}${PROBE_LABELS[$i]}距离$(to_cm "${RANGES[$i]}")厘米，"
    done
    TEXT="${TEXT%，}"  # 去掉末尾逗号
    echo "  播报: $TEXT"
    docker exec roto-builder-hw bash -c "
source /opt/ros/humble/setup.bash
source /opt/roto_ws/install/setup.bash
ros2 topic pub --once /voice_play robot_msgs/msg/VoicePlay '{
  header: {msg_id: \"us-test-$(date +%s)\", timestamp_ms: 0, protocol_version: \"1.3\", cart_id: \"MC-TEST-001\"},
  priority: 2, text: \"$TEXT\", audio_uri: \"\", volume: 5, speaker: 0, scene: \"\", device_index: 0
}' 2>&1
" | grep -vE "crashpad|prctl"
  fi
}

if [[ $LOOP_INTERVAL -eq 0 ]]; then
  run_round
  if [[ $SPEAK -eq 1 ]]; then
    echo "  等 6 秒听效果..."
    sleep 6
  fi
else
  echo " 循环模式：每 ${LOOP_INTERVAL}s 一轮，Ctrl+C 退出"
  echo "----------------------------------------"
  ITER=0
  while true; do
    ITER=$((ITER + 1))
    echo "=== 第 $ITER 轮 ($(date +%H:%M:%S)) ==="
    run_round
    sleep "$LOOP_INTERVAL"
  done
fi
