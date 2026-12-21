# 02 · UHF RFID 驱动实现方案（driver_rfid）

> 版本：2026-12-20 真机验证版
> 硬件平台：RK3588 + CH340 USB 转 RS232，读写器串口 `/dev/ttyUSB10`
> 关联文档：[00-接口裁决.md](./00-接口裁决.md)、[01-契约清单.md](./01-契约清单.md)、《云端与端侧通信协议 v1.3》

---

## 1. 背景与已确认决策

为售卖车柜体接入厂家 UHF 超高频 RFID 读写器，用于开门取货后的标签盘点、取走/放入差异计算与授权核验。需求评审确定的 5 项决策：

1. 使用厂家提供的 **ARM64 Linux SDK**（`libUHFReader.so`，C 符号，`UHFReader.h`），不自行实现串口空口协议；
2. 硬件为 **RK3588**，串口 `/dev/ttyUSB10`，RS232 电平（用户口述波特率 57600，**实测设备实际工作在 115200，见 §3**）；
3. 新建**独立 HAL 包 `driver_rfid`**，不并入既有 `driver_rs485_dev`；
4. **标签差异计算（baseline vs current → TAKEN/ADDED）与授权核验放在 `driver_rfid` 包内部**；
5. **开门解锁成功后立即触发盘存**（由 `app_order_task` 在 `STATUS_UNLOCKED` 时发会话触发消息）。

---

## 2. 总体架构与数据流

RFID 功能跨 HAL / App / Service 三层，驱动包不依赖任何 `service_*` / `app_*` 包：

```
┌──────────────────────────────────────────────────────────────┐
│ app_order_task（L4 业务）                                     │
│   收到 STATUS_UNLOCKED → maybe_trigger_rfid()                │
│   按 交易号/柜体 聚合同组 action，同柜只触发一次               │
│   发布 /rfid/session/start（robot_msgs/RfidSession）          │
└────────────────────────────┬─────────────────────────────────┘
                             │ RfidSession（触发 + 授权清单 + 窗口时长）
                             ▼
┌──────────────────────────────────────────────────────────────┐
│ driver_rfid（L2 HAL · 独立包 src/hal/driver_rfid）           │
│                                                              │
│  ROS 壳 driver_rfid_node                                     │
│   ├─ 空闲低频盘存：维护"开门前基线"滑动窗口并集               │
│   ├─ 会话状态机：基线锁定 → 窗口中间帧 → 多轮确认最终帧        │
│   ├─ 差异计算 / 授权核验（包内纯逻辑 core）                   │
│   └─ SDK RAII 封装 → libUHFReader.so → /dev/ttyUSB10         │
│                                                              │
│  发布 /cloud/rfid（robot_msgs/RfidInventory，is_final 区分）  │
└────────────────────────────┬─────────────────────────────────┘
                             │ RfidInventory（baseline/current/diff/verdict）
                             ▼
┌──────────────────────────────────────────────────────────────┐
│ service_cloud_comm · mqtt_cloud_bridge（L3）                 │
│   cloud_codec.cpp :: encode_rfid_inventory()                 │
│   → MQTT topic rfid/inventory，QoS1（中间帧/最终帧均转发）    │
└──────────────────────────────────────────────────────────────┘
```

设计要点：

- **触发与盘点解耦**：业务层只负责"何时开始、授权哪些标签、窗口多长"，不碰串口与协议解析；
- **单线程串行访问 SDK**：所有 `libUHFReader.so` 调用固定在节点的一个 worker 线程，ROS executor 线程只做消息入队，避免厂家库非线程安全与串口竞争；
- **云端链路零改动**：复用既有 `/cloud/rfid` 与 `rfid/inventory` 编码，`is_final` 字段承载"实时参考帧 / 结算帧"语义。

---

## 3. 硬件与厂家 SDK 实测事实（重要）

### 3.1 波特率与串口

| 项目 | 结论 | 证据 |
|---|---|---|
| 串口设备 | `/dev/ttyUSB10`，CH340（USB ID `1a86:7523`），USB→RS232 转换器 | `lsusb`、dmesg 枚举正常 |
| 用户口述波特率 | 57600（厂家编码 `5`） | 需求输入 |
| **实测可用波特率** | **115200（厂家编码 `6`），8N1** | 真机 `OpenComPort` 对比 |
| 57600 实测 | `OpenComPort` 立即返回 `0x30`（通讯错误），地址 `0x00` 与广播 `0xFF` 均复现 | 硬件探针 |
| 115200 实测 | `OpenComPort ret=0x00 handle=1 addr=0x00`，`GetReaderInformation` 成功，功率 20dBm、天线位图 0x01 | 硬件探针 + 节点日志 |

> 结论：该读写器固件当前工作在 **115200**。节点与 launch 默认值已按实测设为 115200；
> 若后续现场某台车确为 57600，用环境变量 `RFID_BAUDRATE=57600` 或 ROS 参数 `baudrate:=57600` 覆盖即可，无需改代码。
> 现场换车/换转换器后串口名仍可能漂移，保留 launch 参数 `rfid_serial_port` 与 udev 别名机制。

### 3.2 网络通道（TCP，auto 默认优先）

同一 ARM64 `libUHFReader.so` 内置网口通道（无需另链 x86 版 `libReaderTty.so`，后者仅 x86-64 无法在车端使用）。厂家 V1.5 手册 §3.1.5：

```c
int OpenNetPort(int Port, char* IPaddr, unsigned char* ComAdr, int* Frmhandle);
int CloseNetPort(int FrmHandle);
// 手册示例：port=6000, ip="192.168.1.190", ComAdr=255(广播)
```

- 代码/launch 默认 **`192.168.2.190:6000`、ComAdr=`0xFF`**。
- **2026-12-21 真机网络事实（与早期规划的 eth1 不同）**：读写器网线实际接在 RK **`eth0`（RTL8211F，协商 100M/Full）**，不是 eth1；`eth1`（r8168，1000M）是现场网上行（`192.168.2.2/24`，网关 `192.168.2.1`，默认路由）。读写器 MAC `00:22:70:01:41:c4`，IP 已改为 `192.168.2.190`。由于 eth1 所在现场网也使用 `192.168.2.0/24`，不能在 eth0 再绑同段 /24（双网卡同子网路由冲突），已在 NetworkManager 配置（连接名"有线连接 1"，UUID `c3991ae9-6295-3b42-850e-b0d162bcafe7`）：`ipv4.method=manual`、地址 `192.168.2.200/32`、主机路由 `192.168.2.190/32 dev eth0`、`never-default=yes`、`autoconnect=yes`。验收：`ping -I 192.168.2.200 192.168.2.190` 通、`/dev/tcp/192.168.2.190/6000` 可连；容器为 host 网络直接继承该路由。回滚：`nmcli con mod <uuid> ipv4.method auto ipv4.addresses "" ipv4.routes "" connection.interface-name "" && nmcli con up <uuid>`。
- `transport=auto`（默认）：打开时 **TCP 优先**；`OpenNetPort` 失败后同一次 `open()` 内立即回退串口 `OpenComPort`。两条都失败时日志同时给出 `tcp=[...] serial=[...]` 原因，worker 仍按 5s 退避重试。
- `transport=tcp` / `serial`：只走指定通道，失败即返回（不自动回退），便于定向排障。
- TCP 打开成功后 `Inventory_G2` 等业务调用与串口完全一致（只认 `FrmHandle`）；`close()` 按实际通道分别调 `CloseNetPort` / `CloseSpecComPort`。
- **TCP 预探默认关闭（2026-12-21 真机结论）**：`tcp_connect_timeout_ms` 默认 `0`（直接调 `OpenNetPort`）。此前默认 1500ms 预探会在正式打开前先建立并立即 FIN 一个 TCP 连接，该读写器的单连接 TCP-串口桥在会话快速切换时无应答，导致随后的 `OpenNetPort` 连续稳定返回 `0x30`；关闭预探后首次 `OpenNetPort` 即 `ret=0 handle=1`，完整会话 19 标签、9 条 MIDDLE + 唯一 FINAL、`verification_result=MATCH`。厂家库自身在设备不可达时约 1s 返回 `0x30`，不会长阻塞 worker。预探代码保留，特殊网络可用参数 `tcp_connect_timeout_ms:=1500` 重新启用。
- **真机验收命令（2026-12-21 通过）**：隔离 DOMAIN 47 + FastRTPS 启动 `/ws` 新节点（不影响生产 domain 0）：`ROS_DOMAIN_ID=47 RMW_IMPLEMENTATION=rmw_fastrtps_cpp ros2 run driver_rfid driver_rfid_node --ros-args -p transport:=tcp`，日志出现 `RFID reader opened: tcp://192.168.2.190:6000`；再发 `/rfid/session/start` 探针，节点日志出现 `RFID session FINAL ... baseline=19 current=19 diff=0`。

### 3.3 厂家 SDK 关键接口（Linux ARM64 V1.5 手册）

- `int OpenComPort(char* port, unsigned char* address, unsigned char baud, int* FrmHandle)`
  地址不明可用 `0xFF` 广播，成功后 `address` 回填真实地址（实测回填 `0x00`）。
- `int OpenNetPort(int port, char* ip, unsigned char* address, int* FrmHandle)` / `CloseNetPort(handle)`：网口通道，见 §3.2。
- 波特率编码：`0=9600, 1=19200, 2=38400, 5=57600, 6=115200, 7=921600`。
- `int Inventory_G2(...)`：**Linux 头文件严格 21 参**（勿与 Windows DLL / Python 后端调用方式混用）。
- `int SetCheckAnt(unsigned char* address, unsigned char CheckAnt, int FrmHandle)`（手册 §3.7.18）：
  `0x00` 关闭盘存过程天线检测，`0x01` 开启。
- 其他：`CloseSpecComPort(handle)`、`ResetReader(addr,handle)`（成功后需 sleep ≥300ms）、`SetRfPower`、`GetReaderInformation`。

返回码：`0x01` 询查时间结束前返回（有标签）、`0x02` 时间溢出（可能有部分）、`0xFB` 无标签、
`0xF8` 天线检测错误（整轮中止、不返回标签）、`0x30` 通讯错误、`0x33` 通讯繁忙、`0x35` 端口已开、`0x37` 无效句柄。

### 3.3 EPCList 数据格式

`Inventory_G2` 回填的 `pEPCList` 由若干段组成：

```
[ 长度字节 1B ][ EPC 数据 N 字节 ][ RSSI 1B ]
```

- 长度字节**低 6 位**为 EPC 字节长度；
- 长度字节 **bit6（0x40）=1** 时，RSSI 之后额外附 **7 字节**（起始相位 2 + 结束相位 2 + 频点 3），解析必须跳过；
- 实测真实标签 EPC 形如 `E2 80 69 95 00 00 50 15 78 A5 C0 91`（前缀 `E2806995`），与早期 mock 的 `E2000017…` 不同；
- 一次 17 标签盘存：`total_len=238 = 17 × (1 长度 + 12 EPC + 1 RSSI)`，与解析器分段完全吻合。

---

## 4. 消息契约（robot_msgs）

### 4.1 触发消息 RfidSession（新增）

文件：`src/robot_msgs/msg/RfidSession.msg`，已在 `robot_msgs/CMakeLists.txt` 的 rosidl 列表注册。

| 字段 | 类型 | 含义 |
|---|---|---|
| `header` | `ProtocolHeader` | 统一头，`protocol_version="1.3"`，含 msg_id / 毫秒时间戳 / cart_id |
| `task_id` | string | 订单任务 ID |
| `action_id` | string | 触发解锁的主 action ID |
| `transaction_id` | string | 交易/履约组 ID（聚合同柜多 action 的首选 key） |
| `cabinet_id` | string | 柜体 ID |
| `action_ids` | string[] | 同组聚合后的全部 action ID（云端可关联多个柜门动作） |
| `authorized_tags` | string[] | 本柜允许被取走的 EPC 白名单；**空表示不做授权判定，只上报客观差异** |
| `duration_ms` | uint32 | 取货窗口时长（0 时节点用参数默认值） |

### 4.2 结果消息 RfidInventory（既有，未改结构）

话题 `/cloud/rfid`：

| 字段 | 含义 |
|---|---|
| `header` / `task_id` / `action_id` / `transaction_id` / `cabinet_id` | 透传会话上下文 |
| `baseline_tags` | 开门前基线 EPC 有序列表（多轮并集） |
| `current_tags` | 当前/最终场内 EPC 有序列表（最终帧为 5 轮并集） |
| `diff_tags` | `RfidDiff[]`，`status = STATUS_TAKEN(0) / STATUS_ADDED(1)` |
| `verification_result` | `VR_MATCH(0) / VR_PARTIAL_MATCH(1) / VR_MISMATCH(2)` |
| `action_ids` | 聚合 action 列表 |
| `is_final` | `false`=窗口内中间帧（不稳定，仅供界面/云端参考）；`true`=最终确认帧（结算依据） |

---

## 5. driver_rfid 包结构

```
src/hal/driver_rfid/
├── CMakeLists.txt
├── package.xml                     # ament_cmake；depend rclcpp、robot_msgs；test_depend ament_cmake_gtest
├── third_party/
│   ├── include/
│   │   ├── UHFReader.h             # 厂家原头（无 extern "C"）
│   │   └── Reader.h                # 最小兼容桩（空 CALLBACK、INT32、不完整 RFIDTagStruct 等）
│   └── lib/
│       └── libUHFReader.so         # 厂家 ARM64 预编译库（随安装进入镜像）
├── include/driver_rfid/core/
│   ├── rfid_types.hpp              # TagReading / InventoryScan / DiffStatus / Verification + 纯函数声明
│   └── uhf_sdk_reader.hpp          # UhfSdkReader RAII 封装与 Config
├── src/
│   ├── core/
│   │   ├── rfid_codec.cpp          # EPCList 解析、归一化、集合 diff、核验判定（不依赖 rclcpp/厂家库）
│   │   └── uhf_sdk_reader.cpp      # OpenComPort/Inventory_G2/SetCheckAnt/SetRfPower/Close 封装
│   └── node/
│       └── driver_rfid_node.cpp    # ROS 节点：worker 线程 + 基线窗口 + 会话状态机 + 发布
└── test/
    └── test_rfid_codec.cpp         # 16 个 gtest 用例
```

### 5.1 构建与安装要点（CMakeLists.txt）

- `rfid_core` 为静态库（`rfid_codec.cpp` + `uhf_sdk_reader.cpp`），include 同时暴露 `include/` 与 `third_party/include`；
- `rfid_core` 以**全路径**链接 `${CMAKE_CURRENT_SOURCE_DIR}/third_party/lib/libUHFReader.so`，避免 ament 找不到三方库；
- 节点 `driver_rfid_node` 链接 `rfid_core` 并 `ament_target_dependencies(... rclcpp robot_msgs)`；
- 节点属性 `INSTALL_RPATH="$ORIGIN"`、构建期 `BUILD_RPATH` 指向 `third_party/lib`；
- **必须安装厂家 so**：`install(FILES third_party/lib/libUHFReader.so DESTINATION lib/driver_rfid)`。
  Docker runtime 阶段只从 builder 拷贝 `install/`，漏装 so 会导致镜像内节点无法启动；
- gtest `test_rfid_codec` 只编译测试与 `rfid_codec.cpp`，不链接厂家 so，可在 x86 构建机运行纯逻辑测试。

---

## 6. 节点运行时设计（driver_rfid_node）

### 6.1 线程模型与会话队列

- ROS executor 线程的 `on_session()` 只做：同 key 会话合并（`merge_session`，合并 `action_ids`/`authorized_tags`、取最大 duration）或入队 `queue_`，然后 `cv_.notify_one()`，**绝不阻塞等串口**；
- 单个 `worker_` 线程执行 `worker_loop()`：条件变量等待，空闲时按 `idle_interval_sec` 做基线轮询，有会话时串行执行完整会话；
- 析构置 `stop_=true` 并 notify，`interruptible_sleep()` 以 50ms 粒度等待，保证节点快速退出（SIGINT 时能干净 close 串口）。

### 6.2 开门前基线：滑动窗口 + 触发补扫

RFID 单轮盘存在密集标签场景存在漏读，实测同一静止场景单轮读数在 8~19 张间波动，因此基线不能取单轮：

1. **空闲滑动窗口**：每次空闲盘存成功后，把本轮 EPC 集合压入 `baseline_window_`（`std::deque`），超过 `baseline_window_rounds_`（默认 **4**）轮弹出最旧轮；`baseline_` 始终为窗口内全部轮次的**有序去重并集**；
2. **触发瞬间补扫**：会话开始 `acquire_baseline()` 先取窗口并集，再立即执行 `baseline_capture_rounds_`（默认 **2**）轮盘存并并入（轮间 0.2s）。解锁消息到达时门尚未拉开、商品未取走，即时补扫安全，且满足"解锁后立即盘存"；
3. **失败保守中止**：若空闲窗口为空且补扫 2 轮全部通讯失败（无法区分"空柜"与"设备故障"），返回 `nullopt`，**本次会话不发布任何帧**，避免空基线把 final 标签全部误判为 TAKEN，交由云端超时/查询对账（协议 §4.7 RFID_UNSTABLE 保守原则）。

### 6.3 取货窗口：连续盘存 + 中间帧节流

- 会话窗口长度取 `RfidSession.duration_ms`，为 0 时用参数 `session_duration_sec`（默认 30s）；
- 窗口内每 `session_scan_gap_sec`（默认 0.3s）盘存一轮并更新 current；
- 中间帧（`is_final=false`）按 `middle_frame_interval_sec`（默认 **1.0s**）节流，避免 8 秒窗口发出十几帧抖动数据；
- 每帧都用同一基线与当前集合实时计算 diff/verdict，供界面与云端实时参考，但**不作为结算依据**。

> 踩坑记录：节流首帧时间戳初值不能用 `steady_clock::time_point::min()`——
> `now - min()` 在 int64 纳秒表示下溢出为负值，导致首次节流判断恒为 false、MIDDLE 帧被全部抑制。
> 正确初值为默认构造的 epoch（`time_point{}`，duration::zero）。

### 6.4 最终确认：多轮并集 + 全失败抑制

- 窗口结束后执行 `final_confirm_rounds_`（默认 **5**）轮确认盘存，对所有成功轮次的 EPC 取并集 `final_union`（"多轮任一读到即视为在场"，最大化避免把仍在柜内的标签误判 TAKEN）；
- 若 5 轮**无任何一轮成功**：记录 ERROR 并**抑制最终帧**（不伪造 TAKEN），等待云端对账或人工核验；
- 否则发布唯一 `is_final=true` 帧，随后用最终集合重置 `baseline_` 与滑动窗口（清空后压入 final 集合），作为下一单起点。

### 6.5 通讯失败分类与重连

`handle_scan_failure()` 按返回码区分对待，避免不必要的串口重连：

| 类别 | 返回码 | 处理 |
|---|---|---|
| 射频瞬时错误 | `0xF8` 天线检测、`0xFA` 射频不畅等 | `WARN_THROTTLE`（3s 节流）记录，**不 close 句柄**，下一轮/多轮并集自然恢复 |
| 链路/句柄错误 | `0x30` 通讯错误、`0x37` 无效句柄（及 dry_run 外的端口不可用） | 累加 `consecutive_failures_`，连续 ≥3 次 `close()` 并设置重开时间点 |
| 重连 | — | `ensure_open()` 按 5s 退避重试 `OpenComPort`，支持 USB 热插与读写器晚上电；打开成功后自动下发 `SetCheckAnt(0)` |

> 早期版本对所有失败（含 0xF8）连续 3 次即 close/reopen，实测会引发不必要重连，且重连空窗可能漏掉取货窗口内的关键盘存；加固后真机复测全程零 0xF8、零重连。

### 6.6 节点主要参数

| 参数 | 默认值 | 说明 |
|---|---|---|
| `transport` | `auto` | 物理通道：`auto`（TCP 优先、失败回退串口）/ `tcp` / `serial`（兼容 `uart`/`network`/`eth` 别名） |
| `tcp_host` | `192.168.2.190` | TCP 通道读写器 IP（设备改 IP 前为规划值） |
| `tcp_port` | `6000` | TCP 通道端口（手册 §3.1.5 示例值） |
| `tcp_reader_address` | `255` | TCP 读写器地址，0xFF 广播，成功后回填 |
| `tcp_connect_timeout_ms` | `0` | OpenNetPort 前非阻塞 connect 探活超时；**默认 0 关闭**（真机实测预探短连接会诱发随后 OpenNetPort 稳定 0x30，见 §3.2）；特殊网络可设 `1500` 启用 |
| `serial_port` | `/dev/ttyUSB10` | 串口设备（launch 暴露为 `rfid_serial_port`） |
| `baudrate` | `115200` | 波特率（支持 9600/19200/38400/57600/115200/921600） |
| `reader_address` | `0` | 串口读写器地址（未知可置 0xFF 广播，当前固定 0x00） |
| `antenna` | `0x80` | 固定天线 1（0x80–0x8B 对应天线 1–12） |
| `antenna_check` | `false` | 是否开启盘存天线检测（单天线场景必须 false） |
| `q_value` | `4` | Gen2 Q 参数 |
| `session_gen2` | `0` | Gen2 Session |
| `scantime_ds` | `30` | 单轮询查时间上限，单位 100ms（=3s） |
| `power_dbm` | `-1` | ≥0 时打开后调用 SetRfPower；-1 用读写器出厂值 |
| `dry_run` | `false` | 不碰硬件，返回固定模拟标签，用于无硬件联调/测试 |
| `idle_poll_enabled` | `true` | 是否做空闲基线轮询 |
| `idle_interval_sec` | `5.0` | 空闲轮询间隔 |
| `baseline_window_rounds` | `4` | 基线滑动窗口轮数 |
| `baseline_capture_rounds` | `2` | 会话开始即时补扫轮数 |
| `session_duration_sec` | `30.0` | 会话窗口兜底时长（消息 duration_ms 优先） |
| `session_scan_gap_sec` | `0.3` | 窗口内盘存间隔 |
| `middle_frame_interval_sec` | `1.0` | 中间帧最小发布间隔 |
| `final_confirm_rounds` | `5` | 最终确认轮数 |
| `cart_id` | launch 传入 | 写入 `ProtocolHeader.cart_id` 与 msg_id 前缀 |

---

## 7. 差异计算与授权核验（core 纯逻辑）

实现位于 `src/hal/driver_rfid/src/core/rfid_codec.cpp`，全部为可单测纯函数：

- `normalize_epc()`：统一大写 hex、去空白/分隔符、按字节补齐；
- `bytes_to_hex_upper()` / `parse_epc_list()`：按 §3.3 分段与 bit6 扩展跳过解析，长度做缓冲区边界检查（截断数据安全返回已解析部分，不越界）；
- `to_epc_set()`：`TagReading` 列表转有序去重 `std::set<std::string>`；
- `diff_sets(baseline, current)`：
  - `baseline − current` → `STATUS_TAKEN(0)`；
  - `current − baseline` → `STATUS_ADDED(1)`。

`judge_verification(baseline, current, authorized)` 判定矩阵：

| 条件（按顺序） | 结果 | 语义 |
|---|---|---|
| `authorized` 为空 | `MATCH(0)` | 驱动不越权判定，客观 diff 全部上报云端/业务 |
| 存在 ADDED 标签 | `MISMATCH(2)` | 柜内出现基线外且未授权的标签 |
| 存在"被取走但不在 authorized"的基线标签 | `MISMATCH(2)` | 未授权商品被取走 |
| TAKEN 集合与 authorized 期望集合一致 | `MATCH(0)` | 授权取走全部吻合 |
| 其他（部分取走/数量不符等） | `PARTIAL_MATCH(1)` | 保守判部分匹配，避免虚报 MATCH |

核验结果只作为云端/界面参考；最终结算与售后仲裁以上报的 `baseline_tags/current_tags/diff_tags` 原始集合为准。

---

## 8. app_order_task 触发联动

文件：`src/app/app_order_task/src/node/order_task_node.cpp`。

- 新增 ROS 参数 **`rfid_external_enabled`（默认 `false`）**：
  - `false`：保持原节点内置 `publish_mock_rfid()` 行为，仿真与既有测试零回归；
  - `true`：解锁后发布真实 `RfidSession` 到 `/rfid/session/start`；
- 受理订单时，在 `rfid_actions_[task_id]` 缓存每个 action 的上下文
  （`action_id / cabinet_id / module_id / transaction_id / authorized_tags / duration_sec`），由 `rfid_ctx_mu_` 保护；
- `on_action_result()` 收到 **`STATUS_UNLOCKED`** 时调用 `maybe_trigger_rfid(task_id, res)`——即"开门解锁后立即触发盘存"；
- 同组聚合与去重：
  - 分组 key 优先 `task_id + "|tx:" + transaction_id`；交易号为空依次回退 `cabinet_id`、`res.module_id`，最后兜底 `"MERCH-01"`，避免空字段导致不同柜串组；
  - 用 `rfid_triggered_groups_` 记录已触发 key，**同一交易/柜体的多个 action 只发一次会话**；
  - 会话内合并该组全部 `action_ids` 与去重后的 `authorized_tags`，`duration_ms` 取组内最大 `duration_sec × 1000`（uint16 秒转换）；
- 当订单收到 `all_final` 时擦除 `rfid_actions_[task_id]`，并按前缀 `task_id + "|"` 清理触发去重表。

---

## 9. launch 接入

文件：`launch/launch_board.launch.py`（真机板端）。

- 顶部读取环境变量：
  - `RFID_TRANSPORT`（默认 `auto`）、`RFID_TCP_HOST`（默认 `192.168.2.190`）、`RFID_TCP_PORT`（默认 `6000`）；
  - `RFID_BAUDRATE = int(os.environ.get('RFID_BAUDRATE', '115200'))`（默认实测值，注释记录 57600 返回 0x30 的实测结论）；
  - `RFID_DRY_RUN = _env_bool('RFID_DRY_RUN', False)`；
- 新增启动参数：
  - `rfid_enabled`（默认 `true`）：`IfCondition` 控制是否启动节点；
  - `rfid_serial_port`（默认 `/dev/ttyUSB10`）；
- 在 HAL 层（driver_audio 之后）启动：

```python
Node(package='driver_rfid', executable='driver_rfid_node', name='driver_rfid',
     condition=IfCondition(LaunchConfiguration('rfid_enabled')),
     parameters=[{
         'transport': RFID_TRANSPORT,
         'tcp_host': RFID_TCP_HOST,
         'tcp_port': RFID_TCP_PORT,
         'serial_port': LaunchConfiguration('rfid_serial_port'),
         'baudrate': RFID_BAUDRATE,
         'cart_id': CART_ID,
         'dry_run': RFID_DRY_RUN,
     }]),
```

- `app_order_task` 节点参数增加 `{'rfid_external_enabled': True}`；
- `launch_board_sim.launch.py` **不接入真实节点、不改开关**，继续使用 app_order_task 内置 mock。

常用临时覆盖（不改文件）：

```bash
# 禁用 RFID 节点
ros2 launch <pkg> launch_board.launch.py rfid_enabled:=false
# 现场读写器若确为 57600
RFID_BAUDRATE=57600 ros2 launch <pkg> launch_board.launch.py
# 强制走网口（不回退串口），或改读写器 IP/端口
RFID_TRANSPORT=tcp RFID_TCP_HOST=192.168.2.190 RFID_TCP_PORT=6000 \
  ros2 launch <pkg> launch_board.launch.py
# 强制串口（关闭 TCP 优先策略）
RFID_TRANSPORT=serial ros2 launch <pkg> launch_board.launch.py
# 无硬件演练（节点返回固定模拟标签）
RFID_DRY_RUN=true ros2 launch <pkg> launch_board.launch.py
```

---

## 10. 真机验证结果（2026-12-20）

### 10.1 单元测试

- 容器内 Release 编译 `driver_rfid` 通过（含 `-Wall -Wextra -Wpedantic`）；
- `colcon test --packages-select driver_rfid`：**16 tests, 0 errors, 0 failures**，覆盖
  EPC 归一化、普通段解析、重复 EPC 去重、bit6 扩展 7 字节跳过、截断缓冲安全、
  集合 TAKEN/ADDED diff、核验矩阵各分支、波特率编码与错误名映射。

### 10.2 硬件 E2E（静止标签，无人取货）

- 节点以默认参数启动：`RFID reader opened: /dev/ttyUSB10 @ 115200 8N1, addr=0x00`；
- `inventory antenna detection: OFF (SetCheckAnt=0x00)`；
- 空闲基线窗口：首轮并集 18，随后稳定到 **19** 张；
- 发布会话（`duration_ms=6000`，空授权）后：
  `pre-pick baseline locked ... 19 tags (idle_window_union=19, immediate_ok_rounds=2/2)`；
  窗口内按 1s 节流发布 MIDDLE 帧；
  最终 **`FINAL baseline=19 current=19 diff=0 verdict=MATCH`**；
- 加固后整轮运行统计：**`ret=0xF8` 次数 0、inventory 失败次数 0、非预期重连 0**。

### 10.3 无硬件 dry_run 复验

`dry_run:=true` 下发布 4s 会话：基线 2 张 → 窗口内 **4 条 MIDDLE**（约 1s 间隔）→ **1 条 FINAL**，diff=0/MATCH，验证节流修复与会话状态机。

### 10.4 Docker 完整构建与镜像核验

- 执行完整干净多阶段构建（非 restart 容器）：
  `docker build -t roto-builder-fixed:rfid-verify -f Dockerfile .`，全量 colcon 成功（`driver_rfid Finished [30.5s]`），镜像约 803MB；
- 镜像内核验：
  - `install/driver_rfid/lib/driver_rfid/driver_rfid_node`（约 788KB）与 `libUHFReader.so`（约 568KB）同目录；
  - 节点 `RUNPATH=$ORIGIN`，source ROS 与工作空间后 `ldd` 无 `not found`，厂家 so 解析到同目录；
  - `install/robot_msgs/.../msg/rfid_session.hpp` 已生成；
  - 镜像内 `launch/launch_board.launch.py` 含 driver_rfid 节点与 115200 默认值；
  - `ros2 pkg list` 含 `driver_rfid` / `robot_msgs` / `app_order_task`，`app_order_task_node` 已安装；
- 验证镜像已打 tag `roto-builder-fixed:latest`（与 `roto-builder-fixed:rfid-verify` 同一镜像 ID）。

> 注意：构建与打 tag **不会停止或重建正在运行的 `roto-builder` 容器**，该容器当时仍运行旧镜像（旧 mock 栈）。
> 新镜像需在维护窗口 `docker stop/rm` 后重新 `docker run` 才会生效；RFID 阶段二的固化部署入口是独立新脚本 `scripts/docker_setup_phase2.sh`（真机 `launch_board.launch.py` + SQLite 挂载，详见 §14.6），原 `scripts/docker_setup.sh` 保留为 sim 开发脚本。

---

## 11. 部署与运维要点

- 容器以 `--privileged` 或 `-v /dev:/dev` 运行，保证 `/dev/ttyUSB10` 可见；设备权限属 `root:dialout`。
- 串口为 CH340 USB 转换器外接读写器（非板载原生 UART），USB 重插拔后编号可能变化：
  优先用 `udev/99-cart.rules` 固化别名，或通过 `rfid_serial_port` / launch 参数调整。
- 驱动节点串口打开失败时**不退出进程**，后台 5s 退避重连，兼容读写器晚上电与 USB 热插。
- 云端侧无需改动：`service_cloud_comm` 订阅 `/cloud/rfid` 后经 `encode_rfid_inventory()` 发 MQTT `rfid/inventory`（QoS1），中间帧与最终帧都会转发，消费端应以 `is_final=true` 作为结算依据。
- 回退手段：
  - 临时停用：`rfid_enabled:=false`（app_order_task 仍会尝试发会话，但无订阅者，不影响其他链路）；
  - 回退 mock：将 launch 中 `rfid_external_enabled` 置回 `false` 并停用 driver_rfid；
  - 波特率回退：`RFID_BAUDRATE=57600`。

---

## 12. 已知限制与后续可扩展

| 方向 | 现状 | 可扩展点 |
|---|---|---|
| 天线 | 固定单天线 `0x80`，天线检测关闭 | 多天线柜改用 `SetCheckAnt(1)` + 天线位图/轮询，按天线分区定位 |
| 功率 | 默认出厂 20dBm，预留 `power_dbm` 参数 | 现场按标签密度/柜体材质调功率并固化到 params.yaml |
| 复位自愈 | 仅 close/reopen 串口 | 链路持续异常时可调用 `ResetReader`（遵守 ≥300ms 等待） |
| 盘点协议 | Gen2 EPC 盘点 | 需要 TID/用户区时启用 `AdrTID/TIDFlag` 或读标签内存 |
| 授权判定 | 空授权即 MATCH，有授权做集合核验 | 可接入云端实时授权/黑名单与单件商品 SN 级核销 |
| 中间帧频率 | 固定 1s 节流 | 可按窗口阶段动态调频（前段高频、临结束降频） |
| 标签绑定 | 仅 EPC 集合 | 与商品 SKU/货位映射（`InventoryModule`）结合输出库存差异明细 |

---

## 13. 关键文件索引

| 用途 | 路径 |
|---|---|
| ROS 节点（状态机/worker/发布） | `src/hal/driver_rfid/src/node/driver_rfid_node.cpp` |
| 协议解析与核验纯逻辑 | `src/hal/driver_rfid/src/core/rfid_codec.cpp` |
| 纯类型与函数声明 | `src/hal/driver_rfid/include/driver_rfid/core/rfid_types.hpp` |
| 厂家 SDK RAII 封装 | `src/hal/driver_rfid/src/core/uhf_sdk_reader.cpp`、`include/driver_rfid/core/uhf_sdk_reader.hpp` |
| 构建/安装规则 | `src/hal/driver_rfid/CMakeLists.txt` |
| 单元测试 | `src/hal/driver_rfid/test/test_rfid_codec.cpp` |
| 厂家库与头 | `src/hal/driver_rfid/third_party/lib/libUHFReader.so`、`third_party/include/UHFReader.h` |
| 触发消息 | `src/robot_msgs/msg/RfidSession.msg` |
| 结果消息 | `src/robot_msgs/msg/RfidInventory.msg`、`src/robot_msgs/msg/RfidDiff.msg` |
| 订单联动 | `src/app/app_order_task/src/node/order_task_node.cpp` |
| 板端 launch | `launch/launch_board.launch.py` |
| 仿真 launch（保持 mock） | `launch/launch_board_sim.launch.py` |
| 云端编码转发 | `src/serv/service_cloud_comm/src/core/cloud_codec.cpp`（`encode_rfid_inventory`） |

---

## 14. 阶段二：结算软门控、Alarm 上报、授权标签持久化（2026-12-20）

阶段一解决"FINAL 事后权威裁决"，但执行器秒级回流仍会把 UNLOCKED/PICKED_UP 提前置终态并 `all_final via executor` 收尾。阶段二在**不做门锁前硬门控**（不拦截解锁动作本身）的前提下，把 RFID FINAL 确立为数量/成功态的权威结算来源，并补齐异常告警与授权标签持久化。

### 14.1 软门控语义（事后裁决 + 超时兜底）

实现：`OrderBook::enable_rfid_gate()` 与 `OrderBook::apply_rfid_gate_timeout()`（`src/app/app_order_task/src/core/order_book.cpp`），编排态集合 `TaskRecord.rfid_gated_actions`（**仅内存**，节点重启后由 node 按订单中的 `ACTION_UNLOCK` 动作重新使能）。

- 门控动作在收到 `/cloud/rfid` 的 `is_final=true` 权威裁决前，执行器回流的 `UNLOCKED(3)/DOOR_CLOSED(4)/PICKED_UP(5)` **只刷新 `status/stage/progress` 展示字段**：不采纳其 `success_qty`、强制 `is_final=false`。`task/event` 不再出现"解锁即 success=qty 且全部终态"的提前谎报。
- **真实失败不拦**：`FAILED(6)` 等失败终态不走门控，仍按常规路径立即结算；`CANCELLED/EXPIRED` 不被 RFID 帧翻转（阶段一约束保持）。
- FINAL 到达后仍由 `OrderBook::apply_rfid_inventory()` 按授权清单与集合差异裁决为 `PICKED_UP(5)/UNKNOWN(9)/FAILED(6)`，裁决规则与阶段一完全一致。
- **超时兜底**：每任务一个一次性 `wall_timer`（参数 `rfid_final_timeout_sec`，默认 60s）。FINAL 缺失（读写器静默、基线不可得会话中止、FINAL 连续失败被抑制）时，把仍未终结的门控动作置 `ST_UNKNOWN(9) + is_final=true + error_code=RFID_UNSTABLE`，残量经 `enforce_quantity_invariant()` 计入 `unknown_qty`，逐条产生告警，并以 `via rfid-timeout` 收尾回 IDLE。超时处理幂等：已终态动作跳过，重复进入不产生重复版本/告警。
- 正常 FINAL 收尾、取消或失败收尾时，`finalize_task_to_idle()` 在 `rfid_ctx_mu_` 内 cancel+erase 对应定时器。

### 14.2 新参数与 launch 接线

节点 `app_order_task_node` 新增两个 ROS 参数（构造函数 declare，均有默认值，旧 launch 不传也能按新语义运行）：

| ROS 参数 | 类型 | 默认 | 说明 |
|---|---|---|---|
| `rfid_settlement_gate_enabled` | bool | `true` | 是否对 `ACTION_UNLOCK` 动作启用 RFID 结算软门控；置 `false` 即回退阶段一"执行器乐观终态"语义 |
| `rfid_final_timeout_sec` | double | `60.0` | FINAL 等待超时秒数；`<=0` 表示不挂超时（异常静默时任务可能不收尾，仅调试用） |

`launch/launch_board.launch.py` 按既有 `RFID_*` 环境变量范式显式透传（app_order_task 参数块）：

- `RFID_SETTLEMENT_GATE_ENABLED`（`_env_bool`，默认 `true`）→ `rfid_settlement_gate_enabled`；
- `RFID_FINAL_TIMEOUT_SEC`（浮点，默认 `60`）→ `rfid_final_timeout_sec`；
- 既有 `rfid_external_enabled: True`（真机走 driver_rfid）保持不变；`launch_board_sim.launch.py` 不改，继续使用内置 mock。

临时覆盖（不改文件，容器启动前设环境变量）：

```bash
# 回退阶段一乐观终态语义
RFID_SETTLEMENT_GATE_ENABLED=false ros2 launch /opt/roto_ws/launch/launch_board.launch.py
# 弱网/大柜把 FINAL 兜底放宽到 120s
RFID_FINAL_TIMEOUT_SEC=120 ros2 launch /opt/roto_ws/launch/launch_board.launch.py
```

### 14.3 Alarm 告警字典（`/cloud/alarm` → `alarm/notify`）

两类节点都发布 `robot_msgs/msg/AlarmEvent` 到 `/cloud/alarm`（QoS10）；`service_cloud_comm` 的 `mqtt_cloud_bridge.cpp` 已订阅该 topic（约 L171），经 `encode_alarm_event()` 编码后按 `alarm/notify`（QoS1，含限速）上云，**桥接层无需改动**。

> 常量以 `src/robot_msgs/msg/AlarmEvent.msg` 为准：`level`：`INFO=0 / WARNING=1 / CRITICAL=2`；`status`：`ACTIVE=0 / CLEARED=1`。

| code | 发布节点（module_id） | level | 触发时机 | alarm_id / 去重与恢复 |
|---|---|---|---|---|
| `RFID_UNSTABLE` | `app_order_task` | CRITICAL(2) | FINAL 裁决落入 `ST_UNKNOWN`：差异自相矛盾、`VR_MISMATCH`、外单标签被拿、多拿混入（`appeared`），或 FINAL 超时兜底 | `rfid-RFID_UNSTABLE-<task_id>-<action_id>`；仅在账本本次实际变化时发，FINAL 重放幂等不重复 |
| `PICKUP_UNVERIFIED` | `app_order_task` | WARNING(1) | 集合干净但授权标签缺失，动作落 `ST_FAILED` + `error_code=PICKUP_UNVERIFIED` | `rfid-PICKUP_UNVERIFIED-<task_id>-<action_id>`，同上幂等 |
| `RFID_BASELINE_UNAVAILABLE` | `driver_rfid` | CRITICAL(2) | 开门前基线完全不可得，会话中止且**不发布任何结算帧**（避免被误读为全部取走） | `rfid-baseline-unavailable-<task>-<cabinet>`，ACTIVE |
| `RFID_FINAL_SCAN_FAILED` | `driver_rfid` | CRITICAL(2) | FINAL 确认连续 `final_confirm_rounds_`(=5) 轮盘存全败，抑制 FINAL 帧以防伪造 TAKEN | `rfid-final-scan-failed-<task>-<cabinet>`，ACTIVE |
| `RFID_READER_LINK` | `driver_rfid` | CRITICAL(2) | 连续 ≥3 次 `0x30/0x37` 链路错误（`0xF8/0xFA` 瞬时射频错不触发），边沿触发一次，消息含次数与 `scan.sdk_ret` 两位 HEX | 固定 id `rfid-reader-link`：故障边沿 ACTIVE(0)，下一次成功盘存发同 id `CLEARED(1)`，不每轮刷屏 |

说明：`RFID_UNSTABLE`、`PICKUP_UNVERIFIED` 同时是 `src/robot_msgs/msg/ErrorCode.msg` 中登记的错误码（动作帧 `error_code` 使用）；三个 `RFID_*` 设备/会话码是 `AlarmEvent.code` 自由字符串，**未加入 ErrorCode.msg**，云端工单/告警字典需另行登记。

### 14.4 授权标签 SQLite 持久化（新表，老库自动建表）

`src/app/app_order_task/src/core/sqlite_store.cpp` schema 新增（`init_schema_locked()` 内 `CREATE TABLE IF NOT EXISTS`，老库启动自动建表，无需手工 migration）：

```sql
CREATE TABLE IF NOT EXISTS action_authorized_tags (
  task_id   TEXT NOT NULL,
  action_id TEXT NOT NULL,
  tag       TEXT NOT NULL,
  PRIMARY KEY (task_id, action_id, tag)
);
```

- `upsert_task()`：原 tasks 行写入成功后、**同一事务**内 `DELETE FROM action_authorized_tags WHERE task_id=?` 再对 `TaskRecord.authorized_tags_by_action` 逐 tag `INSERT OR IGNORE`，失败整体 ROLLBACK；
- `delete_task()`：单条 `sqlite3_exec` 顺序删除子表行与 tasks 行；
- `find_task()`：tasks 行 finalize 后按 `task_id` 装载 `action_id → [tag...]`；
- `load_all_tasks()`：tasks 循环后建 `task_id → TaskRecord*` 索引，一次 `SELECT ... ORDER BY task_id, action_id, rowid` 批量装回；
- 节点启动 `sqlite_store_.open(db_path)` 成功后 `attach_store()` + `restore_from_store()`，日志 `账本已从 SQLite 恢复（task_count=N, db=...）`。重启后 RFID FINAL 可继续做**标签级**裁决（外单错拿/授权缺失），不再退化为"空授权清单 → verdict 粗裁"。
- 注意：门控编排集合 `rfid_gated_actions` 与 RFID 会话上下文仍是内存态，不落库。

### 14.5 测试、镜像与隔离 E2E 证据

**单元测试（容器内直编 + 完整 docker build 双重确认）**：

- `test_order_book_rfid`：**21 tests 全 PASSED**。阶段二新增用例：`GateHoldsOptimisticFinalUntilRfid`（UNLOCKED/DOOR_CLOSED 不终态不采纳 success，FINAL 后 PICKED_UP）、`GateTimeoutSettlesUnknownWithAlarm`（UNKNOWN + unknown_qty=2 + 幂等）、`GateTimeoutOnlyTouchesGatedActions`（非门控咖啡动作保持 QUEUED）、`EnableGateUnknownTaskReturnsFalse`、`SettlementAlarmsCarriedInResult`（外单 → RFID_UNSTABLE L2 且重放无 alarm；少拿 → PICKUP_UNVERIFIED L1）；
- `test_sqlite_store`：**6 tests 全 PASSED**，新增 `AuthorizedTagsPersistAndRestore`（写入含小写/重复标签 → 新 store/book `restore_from_store()` → 恢复为有序去重列表，再注入外单 FINAL 得标签级 UNKNOWN + 1 条 RFID_UNSTABLE alarm）；
- 原 `test_order_book`：**14 tests 全 PASSED** 无回归；
- `order_task_node.cpp`、`driver_rfid_node.cpp` 以 `-fsyntax-only -Wall -Wextra -Wpedantic` 语法检查通过。

**完整干净多阶段构建**（工作区根 `docker build`，builder 阶段全量 colcon `--parallel-workers 2`）：

- 交付镜像：`roto-builder-fixed:rfid-phase2` = `sha256:a5133c9d46292315960af5750e8ceb2922a0475bf0902e10911cd69261c03d2f`（短 ID `a5133c9d4629`，2026-12-20 14:47，804MB；含 launch 接线的缓存重建层）；
- builder target：`roto-builder-builder:rfid-phase2` = `sha256:54f9d2973f6f3b8e374bf1e060ea623cd03de5910a2214a124776f109ea55bad`；
- 镜像内 `/opt/roto_ws/launch/launch_board.launch.py` 已含上述两个新参数透传（镜像内 grep 4 处命中），节点二进制 strings 可查 `rfid settlement gate ARMED` 日志串。

**隔离 E2E**（一次性容器名 `rfid-phase2-e2e`，`--network host -e ROS_DOMAIN_ID=47 -e RMW_IMPLEMENTATION=rmw_fastrtps_cpp --entrypoint sleep`；临时 Python 假状态服务 `/state/get=IDLE(1)`、`/state/set` 全 accepted；节点用 `-p sqlite_db_path:=/tmp/e2e_*.db`）：

- 用例 A（默认参数，内置 mock FINAL；任务 `TASK-SMOKE-P2`/动作 `ACT-SMOKE-P2`）：**PASS**。节点日志 `rfid settlement gate ARMED: ... actions=1 final_timeout_ms=60000`；`/task/event` 动作帧序列为 v1 `status=0` → v2 `status=1` → v3 `status=3 success_qty=0 is_final=false`（门控挂住 UNLOCKED 乐观回流，阶段一此处会提前 `is_final=true`）→ v4 `status=5 success_qty=1 is_final=true`（mock FINAL 裁决 `verdict=0 targets=1 alarms=0`）；日志 `all actions final via rfid-final (v4), back to IDLE` 先于 0.9s 后 executor 晚到帧触发的**幂等重复收尾**（同 v4，非提前收尾）。
- 用例 B（`rfid_external_enabled:=true rfid_final_timeout_sec:=3.0`，容器内无 driver → `/cloud/rfid` 静默；任务 `TASK-TIMEOUT-P2`）：**PASS**。ARMED 日志 `final_timeout_ms=3000`，外部模式打印 `rfid session START ... authorized=1 window=10000ms` 后静默；3.003s 后 `rfid alarm published ... level=2 code=RFID_UNSTABLE`、`rfid FINAL TIMEOUT settled to UNKNOWN: ... alarms=1`、`via rfid-timeout (v6), back to IDLE`。末帧 v6 `status=9 success_qty=0 unknown_qty=1 is_final=true error_code=RFID_UNSTABLE`（其前 v5 为门控展示态 `status=5 success_qty=0 is_final=false`，乐观数量未被采纳）。`/cloud/alarm` 实采到且仅采到 1 帧：`alarm_id=rfid-RFID_UNSTABLE-TASK-TIMEOUT-P2-ACT-TIMEOUT-P2`、`module_id=app_order_task`、`level=2`、`code=RFID_UNSTABLE`、`status=0`(ACTIVE)，message 指向人工/售后。
- 持久化核验：用例 B 的 `/tmp/e2e_b.db` 中 `action_authorized_tags` 表由 `CREATE TABLE IF NOT EXISTS` 自动建立，实查行 `('TASK-TIMEOUT-P2','ACT-TIMEOUT-P2','RFID_M_001')`，`tasks` 行 `event_version=6`；用同一 db 重启节点打印 `账本已从 SQLite 恢复（task_count=1, db=/tmp/e2e_b.db）`，证明落库→重启装回链路在镜像内可用（标签级裁决本身由 `test_sqlite_store` 用例 `AuthorizedTagsPersistAndRestore` 覆盖）。

### 14.6 部署 / 验证 / 回滚 Runbook

> 约束：助手/开发期**未经用户明确同意不要重启或重建生产容器 `roto-builder`**。该容器已于 2026-12-20 15:05 由用户在维护窗口重建为 `roto-builder-fixed:rfid-phase2`（`a5133c9d4629`，显式真机 launch；但此次重建**未带 `/var/lib/roto` 挂载**，SQLite 仍降级纯内存）。固化后的重建流程见【新增独立脚本】`scripts/docker_setup_phase2.sh`（不改动原有 `scripts/docker_setup.sh`；phase2 脚本含 phase2 tag + 真机 launch + `data/roto` 挂载 + 回滚锚点，支持 `SKIP_BUILD=1`）；执行该脚本会 stop/rm 当前容器，须由用户确认维护窗口后手动执行，本节不代替该脚本。

1. **构建/分发镜像**：在板端工作区根执行 `docker build -t roto-builder-fixed:rfid-phase2 -f Dockerfile .`（约 8~12 分钟，RK 板 `-j2`）；需要 builder 阶段产物时追加 `docker build --target builder -t roto-builder-builder:rfid-phase2 .`。
2. **保护当前回滚镜像**：`scripts/docker_setup_phase2.sh` 在 stop/rm 前会自动把当前容器镜像 tag 为 `roto-builder-fixed:rollback-pre-phase2-<时间戳>`，无需手动操作。若还要锚定 2026-12-18 的旧生产镜像，仅当 image ID `bc5fb38baac6` 仍留在本地 store 时可手动 `docker tag bc5fb38baac6 roto-builder-fixed:rollback-running-20261220`（2026-12-20 核查：该 tag 当时并未创建，旧容器已删除）。
   本地已确认可用于回滚的 RFID 阶段镜像：`roto-builder-fixed:rfid-closure`（`sha256:9cc701635aaf630dcc62a23b966490e333c8d826ffe1c30dfa6644a9357a11cf`，阶段一：FINAL 裁决 + 节点订阅，**无**软门控/Alarm/标签持久化）；`roto-builder-fixed:latest` 已于 2026-12-20 15:05 随重建与 `:rfid-phase2` 一同指向 `a5133c9d4629`（`docker images` 实证两个 tag 同 ID；此前 latest 曾指向 `4e34532da879`）。
3. **换容器**：执行 `bash scripts/docker_setup_phase2.sh`（镜像已存在时可用 `SKIP_BUILD=1 bash scripts/docker_setup_phase2.sh` 跳过 8~12 分钟构建；原有 `scripts/docker_setup.sh` 保持不动）。脚本会先给旧容器当前镜像打 `roto-builder-fixed:rollback-pre-phase2-<时间戳>` 锚点，再 `docker stop/rm` 并用 `roto-builder-fixed:rfid-phase2` 重新 `docker run`：保留 `--network host --privileged`、`--env-file /etc/roto/mqtt-auth.env`、`-v /dev:/dev`、工作区/ota/voice/localtime 挂载，**新增 `-v <工作区>/data/roto:/var/lib/roto`**；启动命令显式为 `bash -c "source /opt/ros/humble/setup.bash && source /opt/roto_ws/install/setup.bash && ros2 launch /opt/roto_ws/launch/launch_board.launch.py"`（真机 launch，不是历史脚本里的 `launch_board_sim.launch.py`）。脚本末尾检查容器 running 态并 grep 云连接 / SQLite / driver 启动日志。
4. **启动后验证**：
   - 节点日志出现 `rfid settlement gate ARMED: task=... actions=N final_timeout_ms=60000`（有柜类解锁单时）；
   - SQLite（容器内默认 `/var/lib/roto/book.db`；`scripts/docker_setup_phase2.sh` 已固化挂载宿主 `<工作区>/data/roto` → `/var/lib/roto` 并自动 `mkdir -p`。注意 2026-12-20 15:05 在运行的容器早于脚本此次修改、尚无该挂载，需执行一次新脚本重建后持久化才生效）新表自动建立：`python3 -c "import sqlite3;print(sqlite3.connect('/var/lib/roto/book.db').execute(\"select name from sqlite_master where type='table' and name='action_authorized_tags'\").fetchall())"`；
   - `ros2 topic echo /cloud/alarm` 可看到告警；云端 `alarm/notify`（限速 250ms）收到同 `alarm_id` 报文；
   - 下一单 RFID 正常闭环后日志含 `rfid FINAL applied ... changed=1 all_final=1` 与 `via rfid-final`；读写器静默场景 60s 后出现 `rfid FINAL TIMEOUT settled to UNKNOWN` 与 `via rfid-timeout`，整车状态仍能回 IDLE 接下一单。
5. **回滚**：`docker stop/rm` 当前容器 → 优先用新脚本自动打的 `roto-builder-fixed:rollback-pre-phase2-<时间戳>`（若有），或用 `roto-builder-fixed:rfid-closure`（阶段一，`9cc701635aaf`）按 `scripts/docker_setup_phase2.sh` 中的 `docker run` 参数重新启动；2026-12-18 的旧生产镜像 `bc5fb38baac6` 无 repo tag、其容器已于 2026-12-20 被删除，仅当该 image ID 仍留在本地镜像 store 时可直接按 ID 引用（原 runbook 建议的 `rollback-running-20261220` tag 实际未执行，不存在）。数据库向前兼容：`action_authorized_tags` 是附加表，旧二进制不读也不维护它，回滚后残留行不影响旧逻辑；再次升级到阶段二镜像后，各任务首次 `upsert_task` 会先 DELETE 再重写该任务的标签行。
6. **参数应急**：现场若需临时恢复"执行器即终态"的旧体感，在容器环境设 `RFID_SETTLEMENT_GATE_ENABLED=false` 后重启容器（env 仅 `docker run` 时读取，`docker restart` 不重读，需重建容器或改用 launch 参数/params.yaml）；`RFID_FINAL_TIMEOUT_SEC` 同理。

### 14.7 风险、边界与后续

- **真机仅做短窗口探针，未做订单全链路/长窗口验证**：阶段二 E2E 走内置 mock 与"外部模式静默 + 超时注入"；2026-12-20 15:09 在生产容器对真机 `/dev/ttyUSB10`（115200）做过一次 8s 手动 `/rfid/session/start` 探针（基线 19 张真实标签，ROS `/cloud/rfid` 与正式云 `cart/MC-TEST-001/rfid/inventory` 均实抓到含 FINAL MATCH 的完整报文），但未走真实订单解锁全链路（当时整车 FAULT：BMS 心跳超时 >1500ms、底盘 RS485 code=257，接单门禁仅接受 IDLE/ORDERING），也未做约 30s 取货长窗口验证；三个驱动侧设备告警发布点仅通过语法检查与代码审查，未做硬件故障注入。
- **语义变更需云端/APK 配合**：门控默认开启后，无有效 FINAL 时柜类动作在 60s 后转为 `UNKNOWN(9)` + `RFID_UNSTABLE`（而非乐观 `PICKED_UP` 成功）；云端/APK 需具备 UNKNOWN/告警的人工核验与售后分支，告警码字典需登记 §14.3 的五个 code（其中三个设备码不在 ErrorCode.msg）。
- **门控不是安全联锁**：本次是事后结算软门控，不控制真实门锁/电磁锁的开门时刻；"先核验授权再开门"的硬门控（如需）属于后续硬件/协议改造。
- 2026-12-20 15:05 已由用户手动重建并部署到运行中容器（镜像 `a5133c9d4629`，但该容器无 `/var/lib/roto` 挂载，SQLite 仍为内存降级态）；`latest` 已随此次重建指向 phase2 镜像；新增独立部署脚本 `scripts/docker_setup_phase2.sh`（phase2 tag + 真机 launch + SQLite 挂载 + 回滚锚点，`bash -n` 通过），原 `scripts/docker_setup.sh` 按用户要求原样保留（仍是 sim 启动脚本；其中用户自行加入的 `data/roto` 行位于镜像名之后，docker 不会将其识别为 `-v` 选项，直接执行该脚本时挂载不生效）；助手未执行任何部署脚本，未执行 git commit/push。
- **2026-12-21 TCP 通道真机验证（隔离环境，生产镜像未重建）**：读写器 IP 已改为 `192.168.2.190`，物理接入 RK eth0（非规划的 eth1）；已用 NetworkManager 固化 eth0 `192.168.2.200/32` + `/32` 主机路由（见 §3.2）。厂家 `OpenNetPort` 返回 0，`/ws` 新构建节点在 `ROS_DOMAIN_ID=47` + FastRTPS 下以 `transport=tcp`/默认 auto 均首次打开 `tcp://192.168.2.190:6000`，真机会话基线 19 标签、9 条 MIDDLE 后唯一 FINAL `verification_result=MATCH baseline=19 current=19 diff=0`。期间发现并修复：TCP 预探（默认 1500ms）的短连接快速 FIN 会诱发读写器单连接桥随后对 `OpenNetPort` 稳定回 `0x30`，已将 `tcp_connect_timeout_ms` 默认改为 `0`（重编译 + 19/19 单测通过）。**待办：用户确认后跑 `bash scripts/docker_setup_phase2.sh` 全量重建镜像/容器，再用 skill `all` 完成 TCP 路径的云端 MQTT + retained 复验；当前运行中生产容器仍是 ab6d455 旧镜像，只支持串口。**
