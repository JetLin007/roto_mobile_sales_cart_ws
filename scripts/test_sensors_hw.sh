#!/bin/bash
# =============================================================================
# test_sensors_hw.sh — IMU + 毫米波雷达硬件联调一键探测（直读串口，不依赖 ROS2）
#
# 用法：
#   bash scripts/test_sensors_hw.sh            # 同时探测 IMU 和雷达
#   bash scripts/test_sensors_hw.sh --imu      # 只测 IMU
#   bash scripts/test_sensors_hw.sh --radar     # 只测雷达
#
# 硬件前置：
#   - IMU   → /dev/cart_485_imu   (port12, 9600 8N1, Modbus slave=0x50)
#   - 雷达  → /dev/cart_485_radar (port11, 115200 8N1, COM 主动推送)
# =============================================================================
set -uo pipefail

TEST_IMU=1
TEST_RADAR=1
if [[ "${1:-}" == "--imu" ]]; then TEST_RADAR=0; fi
if [[ "${1:-}" == "--radar" ]]; then TEST_IMU=0; fi

SEP="============================================"

# ---------------------------------------------------------------------------
# IMU 探测：发 Modbus 读加速度帧（50 03 00 34 00 03 49 84），看有没有回包
# ---------------------------------------------------------------------------
probe_imu() {
  echo "$SEP"
  echo "  IMU 探测  (/dev/cart_485_imu, 9600 8N1, slave=0x50)"
  echo "$SEP"
  local PORT=/dev/cart_485_imu
  if [[ ! -e "$PORT" ]]; then echo "  [FAIL] $PORT 不存在（udev 别名未生效）"; return 1; fi

  stty -F "$PORT" 9600 cs8 -cstopb -parenb raw -echo 2>/dev/null
  # 发读加速度指令（协议示例帧）
  printf '\x50\x03\x00\x34\x00\x03\x49\x84' > "$PORT"
  local RESP
  RESP=$(timeout 1 cat "$PORT" | xxd -p | head -2)
  if [[ -z "$RESP" ]]; then
    echo "  [FAIL] 无回包。排查：从站地址/波特率/485 A-B 接线反了"
    return 1
  fi
  echo "  [OK] 收到回包：$RESP"
  # 解析：50 03 06 AXH AXL AYH AYL AZH AZL CRCH CRCL（共 11 字节）
  echo "  期望格式：50 03 06 xx xx xx xx xx xx xx xx xx（11 字节）"
}

# ---------------------------------------------------------------------------
# 雷达探测：COM 主动推送，读 2 秒原始字节，看有没有 AA AA 帧头
# ---------------------------------------------------------------------------
probe_radar() {
  echo "$SEP"
  echo "  毫米波雷达探测  (/dev/cart_485_radar, 115200 8N1)"
  echo "$SEP"
  local PORT=/dev/cart_485_radar
  if [[ ! -e "$PORT" ]]; then echo "  [FAIL] $PORT 不存在（udev 别名未生效）"; return 1; fi

  stty -F "$PORT" 115200 cs8 -cstopb -parenb raw -echo 2>/dev/null
  local RESP
  RESP=$(timeout 2 cat "$PORT" | xxd | head -15)
  if [[ -z "$RESP" ]]; then
    echo "  [FAIL] 2 秒内无数据。排查：雷达未上电/波特率/485 A-B 接线反了"
    return 1
  fi
  echo "$RESP"
  if echo "$RESP" | grep -qiE "aa aa"; then
    echo "  [OK] 检测到 AA AA 帧头，雷达正在主动推送"
  else
    echo "  [WARN] 有数据但未见 AA AA 帧头，可能波特率不对"
  fi
}

[[ $TEST_IMU -eq 1 ]] && probe_imu
[[ $TEST_RADAR -eq 1 ]] && probe_radar

echo "$SEP"
echo "  探测完成。把上面 [OK]/[FAIL] 结果贴回来即可。"
echo "$SEP"
