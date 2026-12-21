---
name: rfid-cloud-diagnose
description: Diagnose RFID uplink on this RK cart from reader through ROS /cloud/rfid to cloud MQTT and verify retained FINAL. Use when 云端UI或topic无标签、重启UI后标签消失、RFID不上报、需要手动探针验证云端链路. Do not use for driver code changes or order state-machine root fixes.
---

# RFID 真机 → ROS → 云端 MQTT 上行诊断

在 RK3588 生产容器 `roto-builder`（ROS2 Humble，`ROS_DOMAIN_ID=0` + `rmw_cyclonedds_cpp`）上，用"手动盘点会话探针 + 云端抓包 + retained 判定"定位标签为什么没到云端/UI。优先直接跑固化脚本，不要手工重新拼一长串 docker/ros/mosquitto 命令。

## 一键诊断（首选）

```bash
bash /data/workspace/roto_mobile_sales_cart_ws/.trae/skills/rfid-cloud-diagnose/scripts/rfid_uplink_check.sh all
```

约 35s，依次执行：容器/设备/云连接/整车状态 → 无探针 retained 基线 → 后台抓包 30s 同时发 10s 真机探针 → 会话后全新订阅复验 `retain=1`，最后给出 PASS/WARN 与抓包文件路径。退出码 0 = retained 复验通过，1 = 链路某处异常或 retained 未生效，2 = 用法/前置错误。

子命令（排障时按需单步跑）：

| 命令 | 作用 | 有无副作用 |
|---|---|---|
| `status` | 容器镜像/启动时间、云 broker 与 topic 前缀（不显示密码）、`/dev/ttyUSB10`、RFID TCP `192.168.2.190:6000` 探活与 `cart_485_port*`、近 15 分钟 RFID/云桥/SQLite 日志、`/state/get` | 只读 |
| `probe [duration_ms]` | 向 `/rfid/session/start` 发一条真机盘点会话（默认 10000ms，task_id 自动唯一） | 真实驱动扫描 + 云端会多一条诊断 FINAL |
| `capture [seconds]` | 用 `/etc/roto/mqtt-auth.env` 凭据订阅云端 `cart/<车>/rfid/inventory`，原始 JSON 落 `/tmp/rfid_capture_*.log` 并统计帧数/FINAL | 只读订阅 |
| `retain-check` | **不发探针**全新订阅 3s，用 `-F '%t retain=%r'` 判定 broker 是否保留最后一帧 FINAL | 只读订阅 |
| `all [duration_ms]` | 上述完整闭环 | 同 probe |

可用环境变量覆盖现场值：`RFID_CONTAINER`、`RFID_MQTT_ENV`、`RFID_CART_ID`。

## 现场固定事实（已多次实证，先采信再验证）

- **空闲时没有消息是设计行为**：driver_rfid 的 idle_poll（5s）只维护基线滑动窗口，刻意不发布；只有收到 `/rfid/session/start` 后才发若干中间帧 + 唯一 FINAL（会话窗口 30s、结束 5 轮确认取并集）。听见读写器响但 topic 没数据，先确认是否存在会话。
- **手动探针绕过订单与整车状态机**：`/rfid/session/start` 直接驱动硬件，FAULT(6) 状态不拦它。探针用的是假任务号（`TASK-DIAG-*`），app_order_task 会打 `unknown task ignored` WARN，属正常。
- **云端是正式 broker 不是旧模拟器**：容器 `--env-file /etc/roto/mqtt-auth.env` 注入 `CLOUD_MQTT_HOST=jhmqtt1.jhwangluo.com:1883`，topic 统一前缀 `cart/MC-TEST-001/`，RFID 全称为 `cart/MC-TEST-001/rfid/inventory`（车端发布 QoS1；脚本的 `mosquitto_sub` 默认以 QoS0 订阅，`-F '%q'` 显示 0 是订阅降级，不代表车端发布 QoS）。旧 Windows 模拟器 `192.168.0.80:1885` 与这套环境互不相干；若用户盯的是模拟器，需要改 env-file 并经 `scripts/docker_setup_phase2.sh` 重建容器（`docker restart` 不重读 env-file）。
- **FINAL 帧 MQTT retain=true（2026-12-20 修复，镜像 `roto-builder-fixed:rfid-phase2` ≥ `sha256:ab6d45502a76`）**：`mqtt_cloud_bridge.cpp` 的 `publish_mqtt(..., bool retain=false)` 支持 retain，`cloud_rfid_callback` 仅对 `msg->is_final` 帧传 true；中间帧不 retain。broker 每 topic 只保留最近一条 FINAL，UI/新订阅者重连立即收到。早于该镜像的版本无 retained，表现就是"每次重启 UI 标签消失，跑一次探针又有"。
- **容器内执行 ros2 CLI 前必须** `source /opt/ros/humble/setup.bash && source /opt/roto_ws/install/setup.bash`；生产是 domain 0 + CycloneDDS，与隔离 E2E 的 domain 47 + FastRTPS 不同。
- **真实订单自动起会话当前被整车 FAULT(6) 挡住**：`/state/get` 返回 `关键驱动心跳超时：bms（>1500ms）`，且容器日志有 `open /dev/cart_485_port0/port1 failed: No such file or directory`（底盘/遥控 RS485 的 udev 别名或 USB 缺失）。`order_task_node` 接单门禁只接受 IDLE(1)/ORDERING，FAULT 直接回 `cmd/ack FAILED/BUSY(retryable=true)`。要验证订单全链路需先恢复 BMS/底盘或台架模拟状态；不要为此擅自重启生产容器。
- 驱动双通道（2026-12-20 起）：`transport=auto` 默认 **TCP 优先**（厂家 `OpenNetPort`，默认 `192.168.2.190:6000`、ComAdr=0xFF，可用 `RFID_TCP_HOST/PORT` 覆盖），失败回退串口 `/dev/ttyUSB10`（CH340，固件实际 115200 8N1，addr=0x00）；`RFID_TRANSPORT=tcp|serial` 可强制。
- **TCP 现场网络事实（2026-12-21 真机确认）**：读写器 IP 已是 `192.168.2.190`，但网线接在 RK **eth0**（100M 口，MAC 前缀 `00:22:70`），**不是** eth1；eth1 是现场网上行（`192.168.2.2/24` + 网关 `192.168.2.1`，默认路由）。NetworkManager 连接"有线连接 1"（UUID `c3991ae9-6295-3b42-850e-b0d162bcafe7`）已固化 eth0 `192.168.2.200/32` + `192.168.2.190/32` 主机路由 + `never-default`。若 `status` 的 TCP 探活失败而设备确认有电，先查 `ip -br addr show eth0` 与 `ip route show 192.168.2.190`（NM 的 DHCP 失败循环会清掉手工 `ip addr add`，必须走 NM 配置）。
- **TCP 预探必须保持关闭**：参数 `tcp_connect_timeout_ms` 默认 `0`。真机实测预探短连接（connect 后立即 FIN）会让读写器单连接 TCP-串口桥随后对 `OpenNetPort` 稳定回 `0x30`；若有人把它改回 >0 且日志连续 `OpenNetPort ... ret=0x30`，先置 0 重启节点/容器。厂家库不可达时自身约 1s 返回 0x30，不需要预探快速失败。
- RFID 报文 12 字段（msg_id/task_id/action_id/transaction_id/cabinet_id/action_ids/baseline_tags/current_tags/diff_tags/is_final/verification_result/timestamp），时间在 payload 的 `timestamp`（毫秒）。

## 判读与处置决策树

1. **`status` 显示容器不在/反复重启** → 看 `docker logs roto-builder` 尾部；部署用 `scripts/docker_setup_phase2.sh`（镜像 tag 固定 `roto-builder-fixed:rfid-phase2`，真机 launch，挂载 `data/roto:/var/lib/roto`；`SKIP_BUILD=1` 可只重建容器）。未经用户明确同意不要自行重建生产容器。
2. **日志无 `RFID reader opened`** → 先看打开通道：`status` 的 TCP 6000 探活与 `/dev/ttyUSB10`；auto 模式日志会分别给出 `tcp=[...] serial=[...]` 失败原因。串口缺失查 `lsusb`/`dmesg`/`ls -l /dev/ttyUSB*` 与 `-v /dev --privileged`；走网口则查读写器电源/网线——**2026-12-21 起读写器在 eth0 独立网段（eth0=192.168.2.200/32 + /32 主机路由，见上方现场事实），不要按 eth1 排查**；`OpenNetPort ret=0x30` 连续出现时优先确认 `tcp_connect_timeout_ms=0`（预探副作用）与 NM 路由是否被 DHCP 循环清除。应急可用 `RFID_TRANSPORT=serial` 临时强制串口恢复。
3. **probe 后日志无 `RFID session START/FINAL`** → ROS 环境/DDS 域不一致：确认在容器内 source 两个 setup、`ROS_DOMAIN_ID=0`、`RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`；用 `ros2 topic info /rfid/session/start -v` 与 `ros2 topic echo /cloud/rfid` 核对端点。
4. **容器内 `/cloud/rfid` 有 FINAL 但 `capture` 0 行** → 云桥/网络/凭据：日志应有 `Connected to cloud MQTT`；核对 env-file 的 host/port/账号与 `CLOUD_MQTT_TOPIC_PREFIX`；用脚本而不是手写密码，避免口令进入 shell 历史与输出。
5. **`capture` 有 FINAL 但云端 UI 不显示** → 问题在 UI 侧而非车端：确认 UI 连的是同一个 broker（正式云 vs 192.168.0.80 模拟器）、订阅 topic 带不带 `cart/MC-TEST-001/` 前缀（可订 `cart/MC-TEST-001/#` 或 `#` 兜底）、UI 是否按真实订单上下文过滤（诊断假任务 `TASK-DIAG-*`/`TASK-RETAIN` 不会挂到任何订单）。
6. **"UI 一重启就空"且 `retain-check` 无 retained** → 先跑 `probe`；若 FINAL 已上云但 `retain-check` 仍 `retain=0`/空，说明运行镜像早于 ab6d455 的 retain 修复，需要重建镜像并让新 FINAL 覆盖 broker。`retain-check` 显示 `retain=1` 后重启 UI 必须立即出标签；仍空则回到第 5 点查 UI 订阅。
7. **需要验证真实订单而非探针** → 先让 `/state/get` 回到 1（IDLE）：恢复 BMS 心跳与 `/dev/cart_485_port*`（查 USB-RS485 枚举与 udev 规则），或在用户确认后于台架用假状态服务；再走云端/本地订单下单，观察 `app_order_task` 发布会话与 FINAL 裁决。

## 安全与清理

- 脚本只从 `/etc/roto/mqtt-auth.env` 读取密码用于 mosquitto_sub 的 `-P` 参数，**不打印、不写进任何交付文档或 git**；不要在回复中回显凭据。
- `/tmp/rfid_capture_*.log`、`/tmp/rfid_retain_*.log`、`/tmp/rfid_uplink_*.log` 含真实 EPC 标签码（不含密码），诊断结论给出后可删除；不要复制到工作区或提交。
- 脚本不得替代用户执行容器重建/重启；`probe` 是唯一主动动作，且今天已多次在生产台架安全执行（仅一次 8–12s 射频扫描）。
