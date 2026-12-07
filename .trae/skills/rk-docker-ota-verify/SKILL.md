---
name: rk-docker-ota-verify
description: End-to-end Docker image OTA verify on RK3576/RK3588 with Windows MQTT broker. Trigger words include OTA verify vX.Y.Z, test roto-cart OTA, validate OTA pipeline on RK hardware. Do not use for local docker build or simulator-only testing.
---

# RK Docker 镜像 OTA 闭环验证

在 RK3576 / RK3588 宿主 + Docker 容器 roto-builder（镜像 `roto-cart:<VER>`，自包含）+ Windows Python broker 上，端到端验证 roto-cart 镜像 OTA 从 MQTT publish → 下载 → sha256 + Ed25519 校验 → docker load → 容器重启 → 状态上报的完整链路。

镜像为 `Dockerfile` 多阶段构建产物：`install/`（全量 ROS 包）、paho 全套运行库、`launch/`、`scripts/cart_ota_agent.py` 全部内置，**运行时不挂载 `/ws`**。

## 前置条件

| 项 | 值 |
|---|---|
| RK 宿主 IP | 以实际为准（`hostname -I`），历史上用过 192.168.0.194 / 192.168.0.106 |
| Windows IP | 192.168.0.80 |
| Broker | 192.168.0.80:1885（Python `mqtt_broker.py`，必须 bind `0.0.0.0` 而非 `127.0.0.1`） |
| 宿主 OTA 共享目录 | `/opt/roto_ws/data/ota/`（唯一需要挂载进容器的目录） |
| Bridge launch 文件 | 镜像内 `/opt/roto_ws/launch/launch_board.launch.py`（源码在 `launch/`，改后需重新 build） |
| Ed25519 私钥 | `/opt/roto_ws/data/ota/cache/ed25519_priv.pem` |
| Container | `roto-builder` |
| Docker 镜像名 | `roto-cart:<TARGET_VERSION>`（自包含） |
| 启动参数 | `--network host --privileged --shm-size=1g`，**不挂 `/ws`**，**不设 `ROS_LOCALHOST_ONLY`** |

## ⚠️ 四个必踩的坑（不处理直接 publish 一定失败）

### 坑 1：launch / 源码改动必须重新 build 镜像

`install/` 和 `launch/` 都是 build 时 COPY 进镜像的，容器内改源码或改 launch **不生效**，`docker restart` 也没用。

```bash
# 改完源码或 launch 后：重新构建 + 重建容器
docker build --progress=plain -t roto-cart:<VER> -f Dockerfile .

docker rm -f roto-builder
docker run -d --name roto-builder --network host --privileged \
  --shm-size=1g --restart=unless-stopped \
  -v /opt/roto_ws/data/ota:/opt/roto_ws/data/ota \
  -v /etc/localtime:/etc/localtime:ro \
  roto-cart:<VER>

sleep 40
# 验证 Bridge 连上正确 broker
docker logs roto-builder --since 60s 2>&1 | grep -v crashpad | \
  grep -E "Connected to cloud MQTT|OTA topics subscribed"
# 期望: Connected to cloud MQTT tcp://192.168.0.80:1885
```

### 坑 2：Windows Python HTTP server 单线程阻塞 → 已修复

`HTTPServer` 是单线程 + 阻塞模型，250MB+ tarball 下载会卡死触发 `CURLOPT_LOW_SPEED_TIME=120s` timeout。

**已修**（`ota_simulator.py` 第 34、268-272、276 行）：

```python
# 旧
from http.server import HTTPServer, SimpleHTTPRequestHandler
server = HTTPServer(('0.0.0.0', 8000), OtaFileHandler)

# 新
from http.server import ThreadingHTTPServer, SimpleHTTPRequestHandler
server = ThreadingHTTPServer(('0.0.0.0', 8000), OtaFileHandler)

class OtaFileHandler(SimpleHTTPRequestHandler):
    def end_headers(self):
        self.send_header('Cache-Control', 'no-store, no-cache, must-revalidate')
        self.send_header('Connection', 'close')   # 禁 keepalive 避免断流
        super().end_headers()
```

**如果 Windows simulator 仍有问题**（网络波动/杀软拦截），回退到宿主 HTTP serve：

```bash
# 宿主起 HTTP server（作为 fallback）
pkill -f "http.server 8000" 2>/dev/null
cd /opt/roto_ws/data/ota/cache
nohup python3 -m http.server 8000 --bind 0.0.0.0 &
sleep 1
curl -sI http://127.0.0.1:8000/roto-cart-v<TARGET>.tar.gz | head -2
# 期望: HTTP/1.0 200 OK
```

### 坑 3：Ed25519 签名必须匹配实际下载文件

SHA256 和 Ed25519 签名都是对**下载的那个字节流**算的。gzip 头里的时间戳、OS flag 每次打包都不同。**不要用 Windows manifest 的 sha256/signature**，必须宿主 docker save → 宿主算哈希签名：

```bash
# ✅ 宿主闭环（正确）
docker save roto-cart:<TARGET> | gzip -1 > /opt/roto_ws/data/ota/cache/roto-cart-v<TARGET>.tar.gz
SHA=$(sha256sum ... | awk '{print $1}')
SIG=$(openssl pkeyutl -sign -inkey /opt/roto_ws/data/ota/cache/ed25519_priv.pem -rawin -in ... | base64 -w0)

# ❌ 不要这样（错误）
SHA="从 Windows manifest 抄的"
SIG="从 Windows manifest 抄的"
# → Bridge sha256 mismatch / Ed25519 verify failed
```

### 坑 4：不要设 `-e ROS_LOCALHOST_ONLY=1`

该变量会让 CycloneDDS 只绑定回环网卡 `lo`，而 `lo` 不支持组播 → 节点创建失败 → Bridge 直接 `exit code -6`：

```
selected interface "lo" is not multicast-capable: disabling multicast
Failed to find a free participant index for domain 0
rmw_create_node: failed to create domain, error Error
terminate called after throwing an instance of 'rclcpp::exceptions::RCLError'
```

需要限制 DDS 网卡时用 `CYCLONEDDS_URI` 显式配置指定网卡，不要用这个环境变量。

## 完整流程（每次换版本号，按顺序执行）

### Step 0：环境健康检查

```bash
# ⭐ 一键检查（新增脚本，替代下面所有手动命令）
bash scripts/ota_health.sh
# PASS=N  FAIL=0  → ✅ 可以 publish
# FAIL>0          → 看 [FAIL] 行，按提示修复
```

<details><summary>等价手动检查（ota_health.sh 做了什么）</summary>

```bash
# 1) Broker 可达
python3 -c "
import socket
s=socket.socket(); s.settimeout(2)
s.connect(('192.168.0.80',1885))
print('broker OK'); s.close()
"

# 2) 容器运行 + Bridge 连对 broker
docker ps --filter name=roto-builder --format "{{.Status}}"
docker logs roto-builder --since 30s 2>&1 | grep -v crashpad | grep -E "Connected to cloud MQTT|OTA topics subscribed|subscribe fail|lost|Exec format" | tail -5
# ✅ 期望: Connected to cloud MQTT tcp://192.168.0.80:1885 + OTA topics subscribed
# ❌ 如果看到 localhost:1883 或 cart-test → install 缓存旧参数 → docker restart roto-builder
# ⚠️ Exec format error → driver 架构问题，不影响 OTA 链路

# 3) 容器内进程确认
docker exec roto-builder ps aux | grep -E "comm_mqtt_cloud|app_ota_manager"

# 4) 目标镜像存在
docker images roto-cart:<TARGET_VERSION> --format "{{.Tag}} {{.ID}}"

# 5) 清除上一轮 request.json（如果有的话）
rm -f /opt/roto_ws/data/ota/request.json
```

</details>

### Step 1：宿主打包 + 签名

```bash
VER=<TARGET_VERSION>
rm -f /opt/roto_ws/data/ota/cache/roto-cart-v${VER}.tar.gz
docker save roto-cart:${VER} | gzip -1 > /opt/roto_ws/data/ota/cache/roto-cart-v${VER}.tar.gz
ls -lh /opt/roto_ws/data/ota/cache/roto-cart-v${VER}.tar.gz

SHA=$(sha256sum /opt/roto_ws/data/ota/cache/roto-cart-v${VER}.tar.gz | awk '{print $1}')
SIG=$(openssl pkeyutl -sign -inkey /opt/roto_ws/data/ota/cache/ed25519_priv.pem \
       -rawin -in /opt/roto_ws/data/ota/cache/roto-cart-v${VER}.tar.gz | base64 -w0)
echo "SHA=$SHA"
echo "SIG=$SIG"
```

### Step 2：宿主 HTTP serve

```bash
pkill -f "http.server 8000" 2>/dev/null; sleep 0.3
cd /opt/roto_ws/data/ota/cache
python3 -m http.server 8000 --bind 0.0.0.0 > /tmp/http8000.log 2>&1 &
sleep 1
curl -sI http://127.0.0.1:8000/roto-cart-v${VER}.tar.gz | head -2
```

### Step 3：MQTT publish

```bash
VER=<TARGET_VERSION>
python3 -c "
import paho.mqtt.client as mqtt, json, time
msg = {
    'msg_id': 'uuid-v${VER}-' + str(int(time.time()*1000)),
    'timestamp': int(time.time()*1000),
    'ota_task_id': 'task-20261203-${VER}',
    'target_module': 'APP',
    'target_version': '${VER}',
    'image_url': 'http://192.168.0.194:8000/roto-cart-v${VER}.tar.gz',
    'sha256': '${SHA}',
    'signature': '${SIG}',
    'delivery': 'tar',
    'min_battery_soc': 20
}
c = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id='rk-ota-v${VER}')
c.connect('192.168.0.80', 1885, keepalive=30)
c.loop_start(); time.sleep(0.3)
r = c.publish('cart/cart-0000001/ota/app/version', json.dumps(msg), qos=0)
r.wait_for_publish(5)
print(f'PUBLISHED mid={r.mid} url={msg[\"image_url\"]}')
time.sleep(1); c.disconnect()
"
```

### Step 4：跟踪 OTA 链路

```bash
# 每秒刷一次，直到看到 FINISHED 或 ERROR
for i in $(seq 1 60); do
    sleep 5
    docker logs roto-builder --since 6s 2>&1 | grep -E "\[INFO\].*(app_ota.*stage|app_ota.*FINISH|app_ota.*download done|app_ota.*verify|app_ota.*rejected|comm_mqtt.*rejected)" | tail -2
    if [ -f /opt/roto_ws/data/ota/result.json ]; then
        echo "--- result.json ---"
        cat /opt/roto_ws/data/ota/result.json
        break
    fi
done
```

**正常事件序列**：
```
comm_mqtt_cloud: OTA command forwarded: task=task-xxx ver=X.Y.Z
app_ota: stage=0 progress=0 result=0 ota start
app_ota: stage=0 progress=NN result=0 downloading    ← 每个百分比只上报 1 条（已去重）
app_ota: stage=1 progress=50 result=0 download done, verifying
app_ota: stage=2 progress=75 result=0 verify done, handing off
app_ota: stage=2 progress=90 result=0 waiting for host agent
app_ota: stage=4 progress=100 result=1 installed roto-cart:X.Y.Z
```

**异常事件**：
| 日志 | 原因 | 修法 |
|---|---|---|
| `download failed: curl error: Couldn't connect to server` | HTTP server 挂了或 Bridge 网络不通 | 宿主 HTTP serve + 容器重启 |
| `download failed: curl error: Operation timed out` | 下载速度 <100B/s 持续 120s | 用宿主 HTTP（避开 Windows 单线程阻塞） |
| `rejected: missing field: msg_id` | payload 缺必填字段 | 补 msg_id/timestamp/ota_task_id/target_* 所有字段 |
| `rejected: sha256 mismatch` | sha256 和下载的文件不匹配 | 宿主 docker save 后重算 |
| `rejected: signature verify failed` | Ed25519 签名不对 | 宿主签名（确保是对实际下载文件签的） |
| `Cloud MQTT lost — reconnecting...` | Bridge 心跳超时/网络抖动 | 等它自动重连（~2s），重 publish |
| `container Exited (255)` | Bridge/OTA agent 崩溃 | `docker start roto-builder`，查 `docker logs` |

### Step 5：最终验证

```bash
# result.json
cat /opt/roto_ws/data/ota/result.json | python3 -m json.tool
# 期望: status=success, target_version=<TARGET>

# Docker current tag 指向新版本
docker images roto-cart --format "{{.Tag}} {{.ID}}" | grep -E "current|<TARGET>"
# 期望: current 和 <TARGET> 指向同一个 Image ID

# 容器运行（OTA 后脚本可能重启了容器）
docker ps --filter name=roto-builder --format "{{.Status}}"

# Bridge 重新连上 broker（report_last_result 会上报 OTA 结果）
docker logs roto-builder --since 30s 2>&1 | grep -E "Connected to cloud MQTT|report last OTA" | tail -2
```

## 网络拓扑参考

```
RK 宿主 (192.168.0.194)                Windows (192.168.0.80)
┌────────────────────────┐            ┌─────────────────────────┐
│ roto-builder 容器       │            │ mqtt_broker.py :1885   │
│  ├ Bridge ──MQTT──→    │ ─────────→ │  cart/cart-0000001/ota/* │
│  └ ota_app              │            │                          │
│                         │            │ ota_simulator.py :8000  │
│ roto-cart:X.Y.Z         │            │  (HTTP，不稳定，别信)     │
│ roto-cart:current ─────┐│            └─────────────────────────┘
└────────────────────────┼┘
                          │ 宿主 docker save → gzip
                          ↓
┌────────────────────────┐
│ 宿主 HTTP :8000        │  ← Bridge 下载 tarball 的真实来源
│ cache/roto-cart-vX.Y.Z │
└────────────────────────┘
```

## MQTT Payload 协议（必须全字段）

```json
{
  "msg_id": "uuid-xxx",
  "timestamp": 1796287906491,
  "ota_task_id": "task-20261203-1.0.0",
  "target_module": "APP",
  "target_version": "1.0.0",
  "image_url": "http://192.168.0.194:8000/roto-cart-v1.0.0.tar.gz",
  "sha256": "b504cf860ee6a94513c7fb6beefd53151b75be3e320c09cab16ea6f28219d2d9",
  "signature": "fqparH9AWxdRyJ33wopz7uam/yClNs57PxYPPEOEj6R4PUqzDyoE0amAnSBlxX2LzYWts8QYJElZMOjHt85uAg==",
  "delivery": "tar",
  "min_battery_soc": 20
}
```

Bridge 订阅 topic: `cart/cart-0000001/ota/app/version`（target_module=APP 时）
Bridge 上报 topic: `cart/cart-0000001/ota/status`

## 进度语义

| stage | progress | 含义 |
|---|---|---|
| 0 | 0-49 | 下载中 |
| 1 | 50 | 下载完成，开始校验 |
| 2 | 75 | 校验通过（sha256 + Ed25519），交给宿主 agent |
| 2 | 90 | 宿主 agent 处理中 |
| 3 | 95 | 安装中 |
| 4 | 100 | 完成 |

`result` 字段：`0`=进行中，`1`=成功，`2`=失败

## 关键文件路径

| 文件 | 作用 |
|---|---|
| `/opt/roto_ws/data/ota/result.json` | OTA 最终结果（只读） |
| `/opt/roto_ws/data/ota/request.json` | OTA 中间请求（Bridge 写入） |
| `/opt/roto_ws/data/ota/params.yaml` | ota_app ROS 参数（含 ed25519_pubkey_pem） |
| `/opt/roto_ws/data/ota/cache/ed25519_priv.pem` | 签名私钥 |
| `/opt/roto_ws/data/ota/cache/ed25519_pub.pem` | 公钥（params.yaml 里有副本） |
| `/etc/systemd/system/cart-ota-agent.service` | OTA 完成后重启容器的宿主 agent |
| `/data/workspace/roto_mobile_sales_cart_ws/launch/launch_board.launch.py` | Bridge + ota_app ROS launch |

## 纯云端 OTA（推荐使用）

上面 Step 2 起的是**宿主 HTTP serve**（fallback）。用已修复的 `ota_simulator.py`，真正的流程应该是**Windows 同时 serve tarball + publish MQTT**，宿主只负责 curl 下载。

### 架构对比

```
旧（宿主 fallback）                      新（纯云端）
────────────────────                    ────────────────────────
Windows broker :1885                    Windows broker :1885
                                        Windows simulator :8000
                                        ├─ roto-cart-vX.Y.Z.tar.gz
                                        └─ manifest + publish
                                           ↓ MQTT + HTTP
宿主 HTTP :8000 ← 宿主 docker save        Bridge curl 从 Windows
宿主算 SHA + 签名                         直接下载（多线程不阻塞）
                                        宿主无需 docker save
```

### 纯云端操作步骤（Windows 端）

```powershell
# Windows PowerShell / cmd
# 前置：ota_simulator.py 已经包含 ThreadingHTTPServer 修复

# 1) 准备 tarball（从 RK 宿主拷过来，或在 Windows 上用 Docker build 后 save）
#    方式 A: scp 从 RK 拷
scp root@192.168.0.194:/opt/roto_ws/data/ota/cache/roto-cart-v1.0.4.tar.gz .\ota-packages\

#    方式 B: Windows Docker（如果有 Linux container 模式）
docker save roto-cart:1.0.4 | gzip -1 > ota-packages/roto-cart-v1.0.4.tar.gz

# 2) 生成 manifest + 签名
#    ⚠️ sha256 和 Ed25519 签名必须对 ota-packages 里的那个文件算
#    不能用别的机器算好再拷过来（gzip 可能已变）
python -c "
import hashlib, base64
sha = hashlib.sha256(open('ota-packages/roto-cart-v1.0.4.tar.gz','rb').read()).hexdigest()
print(f'SHA256={sha}')
"
# 签名需要私钥（从 RK 宿主拷一份过来）
openssl pkeyutl -sign -inkey ed25519_priv.pem -rawin ^
  -in ota-packages/roto-cart-v1.0.4.tar.gz ^
  | base64 -w0 > sig.txt

# 3) 生成 manifest（JSON）
python -c "
import json, hashlib, base64
data = open('ota-packages/roto-cart-v1.0.4.tar.gz','rb').read()
sha = hashlib.sha256(data).hexdigest()
size = len(data)
sig = open('sig.txt').read().strip()
manifest = {
    'package': 'roto-cart',
    'version': '1.0.4',
    'tarball': {'sha256': sha, 'size_bytes': size},
    'mqtt_payload': {
        'ota_task_id': 'task-cloud-1.0.4',
        'target_module': 'APP',
        'target_version': '1.0.4',
        'sha256': sha,
        'signature': sig,
        'delivery': 'tar',
        'min_battery_soc': 20
    }
}
with open('ota-packages/manifest-v1.0.4.json','w') as f:
    json.dump(manifest, f, indent=2)
print(f'Manifest OK: sha={sha[:16]}... size={size}')
"

# 4) 启动 simulator + publish
python ota_simulator.py publish --version 1.0.4
# → 自动起 broker + ThreadingHTTPServer + publish MQTT
# → 等待车端上报状态（Ctrl+C 退出）
```

### 纯云端 vs 宿主 fallback 决策表

| 条件 | 选哪个 | 理由 |
|---|---|---|
| tarball 从 RK 拷到 Windows | 纯云端 | 模拟真实生产链路 |
| Windows Docker 无法 build arm64 | 宿主 fallback | 无法在 Windows 上打包同架构镜像 |
| Windows 网络不稳定 / 杀软拦截 | 宿主 fallback | 宿主 HTTP 127.0.0.1 最稳 |
| 大规模验证（多设备） | 纯云端 + Caddy/Nginx | Python ThreadingHTTPServer 能撑住但生产用 Caddy |

### 生产级纯云端（长期）

```
                    云端 (Linux VM / K8s)
                    ┌────────────────────────────┐
                    │ Artifact Registry           │
                    │  ota.mycorp.com :80/443     │
                    │  ├─ roto-cart-v1.0.4.tar.gz │
                    │  ├─ manifest-v1.0.4.json    │
                    │  └─ ed25519_pubkey.pem      │
                    │  (Caddy/Nginx 静态文件)     │
                    │                            │
                    │ MQTT Broker (TLS + Auth)     │
                    │  broker.mycorp.com:8883     │
                    │                            │
                    │ CI/CD                       │
                    │  docker buildx build --platform linux/arm64 │
                    │  docker save \| gzip → sha256 → sign → upload │
                    └──────────┬─────────────────┘
                               │ TLS MQTT + HTTPS
                               ↓
                    RK 设备（任何一台 RK3576/RK3588）
                    roto-builder Bridge → curl ota.mycorp.com → docker load → restart
```

## 跨平台 OTA（RK3576 → RK3588）

### 为什么可行

```
RK3576:  ARMv8-A (aarch64)        roto-cart:X.Y.Z  = linux/arm64 ← ✅ 架构一致
RK3588:  ARMv8-A (aarch64)        roto-builder container install/ = 同架构
```

Docker 兼容性只看 **CPU 架构** + **OS**，不看 SoC 型号。所以：
- Docker tarball **零改动**
- Bridge / ota_app **零改动**
- MQTT 协议 **零改动**
- 要改的全是**部署参数**

> 下文示例中的 `192.168.0.194` 是历史板子的 IP，`cart-0000001` 是历史 device_id。移植到新板时统一替换为新板实际 IP 与新 device_id，且必须与 `launch/launch_board.launch.py` 里的 `device_id` / 三个 topic 完全一致。

### 阶段 0：RK3588 宿主准备（一次性）

| 步骤 | 命令 / 说明 | 验证 |
|---|---|---|
| 0.1 确认架构 | `uname -m` | 输出 `aarch64` |
| 0.2 **配静态网络**（推荐先做，避免后面 IP 漂移） | `sudo bash scripts/setup_static_net.sh --mode wifi --ip 192.168.0.194` | `ip addr show wlan0` 看到 `inet 192.168.0.194/24` |
| 0.3 Docker 安装 | 用板端 apt 包或 `curl -fsSL https://get.docker.com \| sh` | `docker --version` 有输出 |
| 0.4 Docker 开机自启 | `systemctl enable --now docker` | `systemctl is-enabled docker` → `enabled` |
| 0.5 OTA 共享目录 | `mkdir -p /opt/roto_ws/data/ota/cache` | `ls /opt/roto_ws/data/ota/` |
| 0.6 拷贝 Ed25519 私钥 | RK3576 上 `scp root@192.168.0.194:/opt/roto_ws/data/ota/cache/ed25519_priv.pem /opt/roto_ws/data/ota/cache/` | 文件存在 |
| 0.7 拷贝 params.yaml | 同上 `scp .../params.yaml /opt/roto_ws/data/ota/` | 有 ed25519_pubkey_pem 字段 |
| 0.8 OTA agent service | 拷贝 `cart-ota-agent.service` 到 `/etc/systemd/system/` + `systemctl enable` | `systemctl is-enabled cart-ota-agent` |

> 💡 `setup_static_net.sh` 自动检测 netplan / NetworkManager / systemd-networkd，自动备份旧配置到 `/root/netplan-backup-*/`。恢复：`cp backup/* /etc/netplan/ && netplan apply`。

### 阶段 1：项目代码同步

```bash
# 方式 A: git clone（推荐）
git clone <repo-url> /data/workspace/roto_mobile_sales_cart_ws
cd /data/workspace/roto_mobile_sales_cart_ws

# 方式 B: 从 RK3576 rsync
rsync -av --exclude=build --exclude=install --exclude=.git \
    root@192.168.0.194:/data/workspace/roto_mobile_sales_cart_ws/ \
    /data/workspace/roto_mobile_sales_cart_ws/
```

### 阶段 2：改 launch 文件（4 处 device_id）

只改 `launch/launch_board.launch.py` 里的 `bridge_default`：

```python
# RK3576 → RK3588
'device_id':     'cart-0000002',                       # 改！独立 ID
'ota_app_topic':     'cart/cart-0000002/ota/app/version',      # 跟着改
'ota_chassis_topic': 'cart/cart-0000002/ota/chassis/version', # 跟着改
'ota_status_topic':  'cart/cart-0000002/ota/status',          # 跟着改
'cloud_broker':  '192.168.0.80',   # 通常不变
'cloud_port':    1885,             # 通常不变
```

> ⚠️ 后续多台设备建议 device_id 改成读 `/etc/machine-id` 或 env var，避免每次改源码。

### 阶段 3：Docker 镜像准备

优先在**目标板本地 build**，保证 paho 库与 Bridge 二进制出自同一次编译（ABI 一致性）。RK3576 → RK3588 同为 aarch64，理论上可 save/load 复用，但前提是那份镜像是自包含的。

```bash
cd /data/workspace/roto_mobile_sales_cart_ws

# 方式 A（推荐）: 在 RK3588 上自己 build
bash scripts/build_image.sh -t <VER>          # 产出 roto-cart:<VER>-arm64
# 或
docker build --progress=plain -t roto-cart:<VER> -f Dockerfile .

# 方式 B: 从另一台同架构板子搬自包含镜像
# 源板:
docker save roto-cart:<VER> | gzip -1 > /tmp/roto-cart-<VER>.tar.gz
scp /tmp/roto-cart-<VER>.tar.gz root@<新板IP>:/tmp/
# 新板:
docker load -i /tmp/roto-cart-<VER>.tar.gz

# 验证镜像完整（三条都要 OK）
docker run --rm --entrypoint sh roto-cart:<VER> -c '
  test -x /opt/roto_ws/install/service_cloud_comm/lib/service_cloud_comm/comm_mqtt_cloud && echo "bridge OK";
  test -x /opt/roto_ws/install/service_ota_app/lib/service_ota_app/app_ota_manager_node && echo "ota OK";
  ldconfig -p | grep -c paho'
```

### 阶段 4：起容器 + health check

```bash
cd /data/workspace/roto_mobile_sales_cart_ws

docker rm -f roto-builder 2>/dev/null
docker run -d --name roto-builder --network host --privileged \
  --shm-size=1g --restart=unless-stopped \
  -v /opt/roto_ws/data/ota:/opt/roto_ws/data/ota \
  -v /etc/localtime:/etc/localtime:ro \
  roto-cart:<VER>

sleep 40
bash scripts/ota_health.sh
# PASS=7 FAIL=0 → ✅ 可以 proceed（comm_mqtt_private 的 WARN 可忽略）
# FAIL>0 → 看 [FAIL] 行修复
```

> `--shm-size=1g` 是 CycloneDDS 共享内存发现需要的；缺了可能报 participant index 相关错误。

### 阶段 5：HAL 驱动 smoke test（关键！）

RK3576 → RK3588 硬件寄存器映射不同，UART/I2C/GPIO/ISP 设备号可能不一样。

```bash
# 5.1 先看有没有 Exec format error
docker logs roto-builder --since 15s 2>&1 | grep -v crashpad | grep -E "Exec format"
# 有 → install/ 里的 driver 是别的架构编的，要在 RK3588 上重新 colcon build

# 5.2 看 HAL 能不能连上硬件
docker logs roto-builder --since 30s 2>&1 | grep -v crashpad | grep -iE "gps|ultrasonic|gpio|camera|ttyS|i2c|v4l2|error"
```

| 现象 | 含义 | 处理 |
|---|---|---|
| `Exec format error` | driver 二进制架构不匹配 | RK3588 上重 `colcon build` 整个 ws |
| `No such file /dev/ttySx` | UART 编号不同 | `ls /dev/ttyS*` 修正 ROS 参数 |
| `i2c-0x27 not found` | I2C 地址/总线号不同 | `i2cdetect -y 0/1/2` 扫 |
| `v4l2 ioctl failed` | ISP 驱动不同（RK3588=rkisp1） | HAL driver 适配 |
| **Bridge + ota_app 正常** | OTA 链路不受影响 | 先跑 OTA，driver 后续修 |

### 阶段 6：跑通 OTA（宿主闭环最稳）

跟 RK3576 的 Step 1-5 一模一样，只改 **两处**：
1. `image_url` 里的 IP 改成 RK3588 的 IP
2. publish topic 改成 `cart/cart-0000002/ota/app/version`

```bash
# 在 RK3588 上执行
VER=<TARGET_VERSION>
docker save roto-cart:${VER} | gzip -1 > /opt/roto_ws/data/ota/cache/roto-cart-v${VER}.tar.gz
SHA=$(sha256sum /opt/roto_ws/data/ota/cache/roto-cart-v${VER}.tar.gz | awk '{print $1}')
SIG=$(openssl pkeyutl -sign -inkey /opt/roto_ws/data/ota/cache/ed25519_priv.pem \
       -rawin -in /opt/roto_ws/data/ota/cache/roto-cart-v${VER}.tar.gz | base64 -w0)

# 宿主 HTTP
pkill -f "http.server 8000"; cd /opt/roto_ws/data/ota/cache
nohup python3 -m http.server 8000 --bind 0.0.0.0 &

# MQTT publish（注意 topic 里的 device_id！）
python3 -c "
import paho.mqtt.client as mqtt, json, time
msg = {'msg_id':'uuid-v${VER}-'+str(int(time.time()*1000)),
       'timestamp':int(time.time()*1000),
       'ota_task_id':'task-rk3588-${VER}','target_module':'APP',
       'target_version':'${VER}',
       'image_url':'http://<RK3588_IP>:8000/roto-cart-v${VER}.tar.gz',
       'sha256':'${SHA}','signature':'${SIG}',
       'delivery':'tar','min_battery_soc':20}
c=mqtt.Client(mqtt.CallbackAPIVersion.VERSION2,client_id='rk3588-ota')
c.connect('192.168.0.80',1885,30); c.loop_start(); time.sleep(0.3)
c.publish('cart/cart-0000002/ota/app/version', json.dumps(msg), qos=0)
time.sleep(1); c.disconnect()
"
```

### 阶段 7：验证

```bash
bash scripts/ota_health.sh
watch -n 5 'cat /opt/roto_ws/data/ota/result.json'
docker images roto-cart --format "{{.Tag}} {{.ID}}" | grep current
```

### 工作量估算

| 阶段 | 耗时 |
|---|---|
| 0 宿主准备 | 15 min |
| 1 代码同步 | 5 min |
| 2 改 launch | 2 min |
| 3 镜像准备 | 5-15 min |
| 4 起容器 + health check | 2 min |
| 5 HAL smoke test | 10 min |
| 6 OTA 验证 | 15 min |
| **总计** | **~50 min** |

### 风险矩阵

| 风险 | 概率 | 缓解 |
|---|---|---|
| install/ 里有 x86 driver → Exec format error | 中 | RK3588 上重新 colcon build 整个 ws |
| HAL 硬件参数不匹配 | 高 | 先只验证 Bridge/ota_app，driver 后续 |
| device_id 硬编码忘改 → publish 收不到 | 高 | publish 前 grep 确认 topic |
| Ed25519 私钥没拷 → 签名校验失败 | 低 | `ls ed25519_priv.pem` |
| RK3588 没 Docker / systemd | 低 | 板端通常预装 |

## 已知问题

1. ~~**容器 RestartPolicy=no** — 断电重启后容器不自动拉起~~ → ✅ 已修复（`docker update --restart=unless-stopped` + 脚本已更新）
2. ~~**Bridge 订阅后 segfault（exit -11）** — 构造函数内 `std::atomic<bool> connecting_` 被 lambda 引用捕获，线程活过栈帧~~ → ✅ 已修复（改为成员变量）
3. ~~**每个百分比重复上报几十条** — OtaCore 每分片回调都 publish~~ → ✅ 已修复（`publish_status` 按 task/stage/progress/result 去重）
4. ~~**安装时容器重启导致 PC 收不到 100% SUCCESS**~~ → ✅ 已修复（Bridge 缓存最后一条 OtaStatus，重连后 `resend_last_status()` 补发）
5. **Windows broker keepalive 踢 client** — Bridge 每 2-3min 被断开，已自动重连但期间 publish 会丢
6. **result.json 只保留最后一次** — 没有 OTA 历史
7. **CURLOPT_LOW_SPEED_TIME=120s** — 建议调到 300s 或加重试
8. **Bridge respawn 未配置** — 容器内 ROS launch 没有 respawn=True，Bridge 崩了不会自动重启
9. **断电后 Docker 可能丢容器记录** — 曾出现 `docker ps -a` 查不到 roto-builder、只剩镜像；恢复靠 `docker run` 重建（镜像与宿主 `/opt/roto_ws/data/ota` 保留）
