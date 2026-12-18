"""Kiosk 客户端模拟器（对齐协议 v1.3 §3.2）.

职责（仅"屏幕显示 + 存活心跳"，不是下单入口）：
- 连接 RK3588 内网 Broker（网线直连常用 192.168.2.2:1883；RNDIS USB 默认 192.168.100.1）
- 启动 2s 心跳线程，发 local/ui/heartbeat（§3.2.5）
- 订阅 RK 下行：
    local/cart/status  整车/界面状态（§3.2.1）
    local/task/event   任务进度（§3.2.2，v1.3 与 WAN 同构：event_version + actions[]）
    local/time/sync    时间同步（§3.2.6）
- send_order_start/send_order_cancel 仅模拟"进入/退出点单界面"意图（§3.2.3/3.2.4），
  不携带商品；真实带商品的订单由安卓 APP/云端后台经 cmd/order 下发给 RK。

v1.3 变更（相对旧 v1.2 模拟器）：
- local/task/event 不再是扁平 {task_id, action_id, status}，而是
  {task_id, order_id, event_version, actions:[{action_id, sku, status, progress,
    stage, pickup_code, ...}]}，本版本按 actions[] 逐杯渲染，并按 event_version
  做单调不倒退处理（RK 重连补发的同版本快照允许重绘，保证幂等）。

优先复用同仓库 cloud_simulator 的 MqttClient + logger；被复制出去时回退到内置实现.
"""

from __future__ import annotations

import os
import threading
import time
import uuid
from dataclasses import dataclass, field
from datetime import datetime, timedelta, timezone
from typing import Callable, Optional

# ---------------------------------------------------------------------------
# 优先复用 cloud_simulator 已封装的 MqttClient + logger
# ---------------------------------------------------------------------------
try:
    from cloud_simulator.mqtt_client import MqttClient
    from cloud_simulator.logger import logger
except ImportError:  # 被单独复制出去时回退
    import json
    import logging

    import paho.mqtt.client as mqtt

    logging.basicConfig(
        level=logging.INFO,
        format="%(asctime)s [%(levelname)s] %(message)s",
        datefmt="%H:%M:%S",
    )
    logger = logging.getLogger("kiosk_sim")
    # 兼容 cloud_simulator 使用的 loguru 风格 logger.success(...)
    if not hasattr(logger, "success"):
        logger.success = logger.info  # type: ignore[attr-defined]

    from . import local_protocol as _lp_fb

    class MqttClient:  # type: ignore[no-redef]
        """极简 MQTT client 回退，仅实现本包用到的 connect/publish/on/disconnect."""

        def __init__(self, broker, port=1883, cart_id="", username=None, password=None,
                     use_tls=False, keepalive=60, topic_prefix=None):
            self.broker, self.port = broker, port
            self.topic_prefix = topic_prefix or ""
            self._client = mqtt.Client(
                client_id=f"kiosk_{uuid.uuid4().hex[:8]}", protocol=mqtt.MQTTv5,
            )
            if username:
                self._client.username_pw_set(username, password)
            self._connected = threading.Event()
            self._handlers: dict = {}
            self._pending_subs: list = []
            self._client.on_connect = self._on_connect
            self._client.on_message = self._on_message

        def _on_connect(self, client, userdata, flags, reason_code, properties=None):
            if reason_code == 0 or (hasattr(reason_code, "value") and reason_code.value == 0):
                self._connected.set()
                for t, q in self._pending_subs:
                    client.subscribe(t, qos=q)
                self._pending_subs.clear()
                logger.info("MQTT 已连接 %s:%s", self.broker, self.port)
            else:
                logger.error("连接被拒绝 reason=%s", reason_code)

        def _on_message(self, client, userdata, msg):
            suffix = msg.topic[len(self.topic_prefix):] if self.topic_prefix else msg.topic
            try:
                payload = json.loads(msg.payload.decode("utf-8"))
                handler = self._handlers.get(suffix)
                if handler:
                    handler(suffix, payload)
            except Exception as e:
                logger.error("RX 解析失败: %s", e)

        def connect(self):
            self._client.connect_async(self.broker, self.port, 60)
            self._client.loop_start()
            if not self._connected.wait(timeout=10):
                raise ConnectionError(f"连接 {self.broker}:{self.port} 超时")

        def disconnect(self):
            self._client.loop_stop()
            self._client.disconnect()

        def is_connected(self):
            return self._connected.is_set()

        def on(self, topic_suffix, handler):
            self._handlers[topic_suffix] = handler
            full = f"{self.topic_prefix}{topic_suffix}"
            qos = _lp_fb.default_topic_qos.get(topic_suffix, 1)
            if self._connected.is_set():
                self._client.subscribe(full, qos=qos)
            else:
                self._pending_subs.append((full, qos))

        def publish(self, topic_suffix, payload, qos=None):
            qos = qos if qos is not None else _lp_fb.default_topic_qos.get(topic_suffix, 1)
            self._client.publish(
                f"{self.topic_prefix}{topic_suffix}",
                json.dumps(payload, ensure_ascii=False), qos=qos, retain=False,
            )


from . import local_protocol as lp
from . import local_messages as msg


# ---------------------------------------------------------------------------
# 协议常量解析：优先用同包 local_protocol 的定义；旧/差异版本缺属性时用 v1.3
# 字面量兜底，保证覆盖单个 kiosk_client.py 后仍可直接运行。
# ---------------------------------------------------------------------------
def _lp_const(name: str, default):
    return getattr(lp, name, default)


def _topic(name: str, default: str) -> str:
    topics = getattr(lp, "Topics", None)
    return getattr(topics, name, default) if topics is not None else default


T_CART_STATUS = _topic("CART_STATUS", "local/cart/status")
T_TASK_EVENT = _topic("TASK_EVENT", "local/task/event")
T_TIME_SYNC = _topic("TIME_SYNC", "local/time/sync")
T_ORDER_START = _topic("ORDER_START", "local/order/start")
T_ORDER_CANCEL = _topic("ORDER_CANCEL", "local/order/cancel")
T_UI_HEARTBEAT = _topic("UI_HEARTBEAT", "local/ui/heartbeat")
HEARTBEAT_PERIOD_SEC = _lp_const("HEARTBEAT_PERIOD_SEC", 2)
DEFAULT_CANCEL_REASON = "USER_CANCEL"


def _now_ms() -> int:
    return int(time.time() * 1000)


def _new_msg_id() -> str:
    return f"kiosk-{uuid.uuid4().hex[:12]}"


def _heartbeat_payload() -> dict:
    # 优先复用同包构造器；签名/版本不一致时按协议 v1.3 §3.2.5 直接构造
    try:
        return msg.make_heartbeat()
    except Exception:
        return {"msg_id": _new_msg_id(), "timestamp": _now_ms(), "status": "ALIVE"}


def _order_start_payload(session_id: str) -> dict:
    try:
        return msg.make_order_start(session_id)
    except Exception:
        return {"msg_id": _new_msg_id(), "timestamp": _now_ms(),
                "session_id": session_id}


def _order_cancel_payload(session_id: str, reason: str, order_id: Optional[str]) -> dict:
    try:
        return msg.make_order_cancel(session_id, reason=reason, order_id=order_id)
    except TypeError:
        try:
            return msg.make_order_cancel(session_id, reason, order_id)
        except Exception:
            pass
    except Exception:
        pass
    # 协议 v1.3 §3.2.4：reason ∈ USER_CANCEL/TIMEOUT，order_id 可空
    return {"msg_id": _new_msg_id(), "timestamp": _now_ms(),
            "session_id": session_id, "reason": reason, "order_id": order_id}


# ---------------------------------------------------------------------------
# v1.3 状态展示映射（仅用于屏幕/日志中文渲染，不改变任何业务判定）
# ---------------------------------------------------------------------------

CART_STATE_CN = {
    "IDLE": "待机可下单",
    "ORDERING": "点单界面",
    "MAKING": "制作中",
    "REMOTE_DRIVE": "远程驾驶",
    "FAULT": "故障",
    # 兼容 RK 旧版数字枚举（ROS 消息里 state 是 1..5，但 MQTT JSON 已编码为字符串）
    1: "IDLE 待机",
    2: "ORDERING 点单",
    3: "MAKING 制作",
    4: "REMOTE_DRIVE 远控",
    5: "FAULT 故障",
}

TASK_STATUS_CN = {
    "QUEUED": "已排队",
    "EXECUTING": "制作/执行中",
    "MAKING": "制作中",            # 兼容 v1.2 旧枚举
    "PRODUCED": "已出杯·待取餐",
    "UNLOCKED": "柜门已解锁",
    "DOOR_CLOSED": "柜门已关闭",
    "PICKED_UP": "已取餐",
    "FAILED": "失败",
    "CANCELLED": "已取消",
    "EXPIRED": "已过期",
}

# 终态：到达这些状态后该 action 不再有后续进度（RK 补发缓存也会在宽限期后清理）
TERMINAL_TASK_STATUSES = {"PICKED_UP", "FAILED", "CANCELLED", "EXPIRED"}


@dataclass
class UiSession:
    """一次点单界面会话 UI 侧记录（仅界面意图，不是支付订单）."""
    session_id: str
    state: str = "OPEN"       # OPEN / ORDERING / CANCELLED
    order_id: Optional[str] = None
    created_at: int = field(default_factory=lambda: int(time.time() * 1000))


class KioskSimulator:
    """Kiosk 屏幕模拟器（只显示 + 心跳）.

    用法:
        kiosk = KioskSimulator(broker="192.168.2.2", port=1883)
        kiosk.start()
        # 云端模拟器下发 cmd/order 后，这里会自动打印每杯咖啡进度与取餐码
        print(kiosk.cart_state)      # 来自 RK 下行
        print(kiosk.tasks)          # task_id -> 最新 v1.3 task/event
        kiosk.stop()
    """

    def __init__(
        self,
        broker: str = "192.168.100.1",
        port: int = 1883,
        username: Optional[str] = None,
        password: Optional[str] = None,
        topic_prefix: str = "",   # 内网 Broker 默认无前缀
    ):
        self.broker = broker
        self.port = port

        # 账号缺省时从环境变量读取，Windows 侧无需改 main.py 启动参数：
        #   KIOSK_MQTT_USERNAME/KIOSK_MQTT_PASSWORD（kiosk 最小权限账号），
        #   兼容 LOCAL_MQTT_USERNAME/LOCAL_MQTT_PASSWORD。
        # 用 falsy 判断而非 is None：Windows main.py/工厂可能显式传 ""，
        # 此时同样需要回退到环境变量，否则会以无账号方式连接被 broker 拒绝。
        if not username:
            username = (
                os.environ.get("KIOSK_MQTT_USERNAME")
                or os.environ.get("LOCAL_MQTT_USERNAME")
                or None
            )
        if not password:
            password = (
                os.environ.get("KIOSK_MQTT_PASSWORD")
                or os.environ.get("LOCAL_MQTT_PASSWORD")
                or None
            )

        self.client = MqttClient(
            broker=broker, port=port, cart_id="",
            username=username, password=password, topic_prefix=topic_prefix,
        )

        # 状态观测
        self.cart_state: Optional[dict] = None
        self.latest_task: Optional[dict] = None
        self.latest_time_sync: Optional[dict] = None
        self.sessions: dict[str, UiSession] = {}

        # v1.3：每个 task 保留最新一帧富结构事件，以及已渲染的 event_version
        self.tasks: dict[str, dict] = {}
        self._task_versions: dict[str, int] = {}

        self._hb_stop = threading.Event()
        self._hb_thread: Optional[threading.Thread] = None
        self._lock = threading.Lock()

        # 回调（供 UI 层挂载）
        self.on_cart_status: Optional[Callable[[dict], None]] = None
        self.on_task_event: Optional[Callable[[dict], None]] = None
        self.on_time_sync: Optional[Callable[[dict], None]] = None

    # ------------------------------------------------------------------
    # 生命周期
    # ------------------------------------------------------------------

    def start(self) -> None:
        # 订阅 RK 下行（QoS 由 local_protocol.default_topic_qos 决定）
        self.client.on(T_CART_STATUS, self._on_cart_status)
        self.client.on(T_TASK_EVENT,  self._on_task_event)
        self.client.on(T_TIME_SYNC,   self._on_time_sync)
        self.client.connect()
        self._start_heartbeat()
        logger.success(f"Kiosk 屏幕模拟器已启动 broker={self.broker}:{self.port}（仅显示+心跳，下单走云端）")

    def stop(self) -> None:
        self._hb_stop.set()
        if self._hb_thread:
            self._hb_thread.join(timeout=2)
        self.client.disconnect()
        logger.info("Kiosk 已停止")

    # ------------------------------------------------------------------
    # 对外 API（界面意图，非下单）
    # ------------------------------------------------------------------

    def send_order_start(self, session_id: str) -> dict:
        """用户进入点单界面（§3.2.3）：仅让车端 IDLE→ORDERING，不含商品."""
        payload = _order_start_payload(session_id)
        self.client.publish(T_ORDER_START, payload)
        with self._lock:
            self.sessions[session_id] = UiSession(session_id)
        logger.info(f"→ order/start（进入点单界面） session={session_id}")
        return payload

    def send_order_cancel(
        self, session_id: str,
        order_id: Optional[str] = None,
        reason: Optional[str] = None,
    ) -> dict:
        """用户退出/取消点单界面意图（§3.2.4）；reason ∈ USER_CANCEL/TIMEOUT."""
        reason = reason or DEFAULT_CANCEL_REASON
        payload = _order_cancel_payload(session_id, reason, order_id)
        self.client.publish(T_ORDER_CANCEL, payload)
        with self._lock:
            sess = self.sessions.get(session_id)
            if sess:
                sess.state = "CANCELLED"
                sess.order_id = order_id
        logger.info(f"→ order/cancel（退出点单界面） session={session_id} order_id={order_id} reason={reason}")
        return payload

    # ------------------------------------------------------------------
    # 内部：心跳线程（§3.2.5，2s 一帧 ALIVE）
    # ------------------------------------------------------------------

    def _start_heartbeat(self) -> None:
        def _loop():
            while not self._hb_stop.is_set():
                payload = _heartbeat_payload()
                self.client.publish(T_UI_HEARTBEAT, payload)
                self._hb_stop.wait(HEARTBEAT_PERIOD_SEC)
        self._hb_thread = threading.Thread(target=_loop, name="kiosk-hb", daemon=True)
        self._hb_thread.start()
        logger.info(f"心跳已启动，周期 {HEARTBEAT_PERIOD_SEC}s（RK 端 6s 无心跳判屏幕断开）")

    # ------------------------------------------------------------------
    # RK 下行：整车/界面状态（§3.2.1）
    # ------------------------------------------------------------------

    def _on_cart_status(self, topic: str, payload: dict) -> None:
        self.cart_state = payload
        state = payload.get("state")
        state_cn = CART_STATE_CN.get(state, "")
        message = payload.get("message", "")
        if state_cn:
            logger.info(f"← cart/status  state={state}({state_cn})  msg={message}")
        else:
            logger.info(f"← cart/status  state={state}  msg={message}")
        if self.on_cart_status:
            self.on_cart_status(payload)

    # ------------------------------------------------------------------
    # RK 下行：任务状态（§3.2.2，v1.3 富结构 actions[]）
    # ------------------------------------------------------------------

    def _on_task_event(self, topic: str, payload: dict) -> None:
        if not isinstance(payload, dict):
            logger.warning(f"← task/event 非 JSON 对象，已忽略: {payload!r}")
            return

        task_id = str(payload.get("task_id") or "-")
        version = payload.get("event_version")

        # 协议：任务版本不倒退。RK 重连补发的是同一 event_version 最新快照，
        # 这里允许同版本重绘（幂等），只丢弃更旧的版本。
        prev_version = self._task_versions.get(task_id)
        if isinstance(version, int) and isinstance(prev_version, int) and version < prev_version:
            logger.info(
                f"← task/event 忽略旧版本 task={task_id} v{version}（当前已显示 v{prev_version}）"
            )
            return
        if isinstance(version, int):
            self._task_versions[task_id] = version

        self.latest_task = payload
        with self._lock:
            self.tasks[task_id] = payload

        self._render_task_event(payload)

        if self.on_task_event:
            self.on_task_event(payload)

    def _render_task_event(self, p: dict) -> None:
        """把 v1.3 完整任务快照渲染成多行屏幕日志（安卓 APP 可照此绑定 UI 控件）."""
        task_id = p.get("task_id", "-")
        order_id = p.get("order_id") or "-"
        version = p.get("event_version", "?")
        actions = p.get("actions")

        if not isinstance(actions, list) or not actions:
            # 兼容异常/旧版单动作报文：尽量打印顶层字段
            logger.info(
                f"← task/event task={task_id} order={order_id} v{version} "
                f"action={p.get('action_id')} status={p.get('status')} "
                f"pickup={p.get('pickup_code')}（无 actions[]，按扁平报文显示）"
            )
            return

        logger.info(
            f"← task/event task={task_id} order={order_id} v{version} 共 {len(actions)} 个动作"
        )
        for a in actions:
            if not isinstance(a, dict):
                continue
            action_id = a.get("action_id", "-")
            sku = a.get("sku") or a.get("order_item_id") or "-"
            status = a.get("status", "?")
            status_cn = TASK_STATUS_CN.get(status, "")
            progress = a.get("progress")
            stage = a.get("stage")
            pickup_code = a.get("pickup_code")

            # 数量账本（协议 §2.2.12）：请求/成功/失败/取消/待处理
            qty_req = a.get("requested_qty")
            qty_ok = a.get("success_qty")

            line = f"      └ [{action_id}] {sku}  {status}"
            if status_cn:
                line += f"（{status_cn}）"
            if isinstance(progress, (int, float)) and progress >= 0:
                line += f"  {progress}%"
            if stage:
                line += f"  stage={stage}"
            if isinstance(qty_req, int) and qty_req > 0:
                line += f"  数量 {qty_ok if isinstance(qty_ok, int) else 0}/{qty_req}"
            if pickup_code:
                line += f"  ★取餐码 {pickup_code}"
            if a.get("error_code"):
                line += f"  error={a.get('error_code')}"
            logger.info(line)

    # ------------------------------------------------------------------
    # RK 下行：时间同步（§3.2.6），可用于屏幕时钟校准
    # ------------------------------------------------------------------

    def _on_time_sync(self, topic: str, payload: dict) -> None:
        self.latest_time_sync = payload
        clock_text = ""
        try:
            ts_ms = payload.get("server_time_utc") or payload.get("timestamp")
            offset_str = payload.get("timezone_offset") or "+00:00"
            if isinstance(ts_ms, (int, float)):
                sign = 1 if offset_str.startswith("+") else -1
                hh, mm = offset_str[1:].split(":")[:2]
                tz = timezone(sign * timedelta(hours=int(hh), minutes=int(mm)))
                clock_text = datetime.fromtimestamp(ts_ms / 1000.0, tz=tz).strftime("%H:%M:%S")
        except Exception:
            clock_text = ""
        if clock_text:
            logger.info(
                f"← time/sync  屏幕时钟={clock_text} "
                f"tz={payload.get('timezone_id')}({payload.get('timezone_offset')})"
            )
        else:
            logger.info(
                f"← time/sync  utc={payload.get('server_time_utc')} tz={payload.get('timezone_id')}"
            )
        if self.on_time_sync:
            self.on_time_sync(payload)
