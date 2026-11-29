# ============================================================================
# Fixed Python MQTT Broker — 对照 ota_simulator.py 替换相应方法
# ----------------------------------------------------------------------------
# 修复清单（全部已在本次 OTA 闭环验证中生效）：
#
#  BUG #1  CONNECT 包 username/password offset 错位
#          根因：读了 flags 但没推进 offset 就读 client_id，导致 payload 解析错位
#          修：解析完每个字段都正确推进 offset
#
#  BUG #2  QoS 路由 bug — 没用 min(pub_qos, sub_qos)，固定 packet_id=1
#          根因：C++ paho-mqttpp3 收到重复 packet_id 不发 PUBACK → broker 等超时断开
#          修：取 min_qos + 每个 subscriber 递增独立的 packet_id
#
#  BUG #3  keepalive check 只算 recv 不算 send（本次修复）
#          根因：Bridge 每 5s publish 进度消息，但 broker 只在 recv 时更新 last_activity
#          → Bridge 只 publish 不 subscribe 时 45s 后被误踢
#          修：_route_message 发消息成功后更新 subscriber 的 last_activity
#             + _handle_subscribe 处理完 SUBACK 后也更新
# ============================================================================

import socket
import struct
import threading
import time
import logging

log = logging.getLogger("mqtt-broker")


class FixedMqttBroker:
    """只实现 OTA 闭环需要的 MQTT 3.1.1 子集：
    CONNECT / SUBSCRIBE / UNSUBSCRIBE / PUBLISH (QoS 0+1) / PUBACK / PINGREQ / DISCONNECT
    """

    def __init__(self, host="0.0.0.0", port=1884):
        self.host = host
        self.port = port
        self.clients = {}          # client_id -> client dict
        self.topics = {}           # topic -> [subscriber_ids]
        self._lock = threading.Lock()
        self._next_packet_id = 1   # 每次 _route_message 成功发完一个 subscriber 递增一次

    # ------------------------------------------------------------------
    # 主入口：accept → 每连接一个线程
    # ------------------------------------------------------------------
    def serve_forever(self):
        srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        srv.bind((self.host, self.port))
        srv.listen(32)
        log.info(f"MQTT broker listening on {self.host}:{self.port}")

        while True:
            sock, addr = srv.accept()
            threading.Thread(
                target=self._handle_client, args=(sock, addr), daemon=True
            ).start()

    # ------------------------------------------------------------------
    # BUG #3 修复：keepalive check 独立线程（可选，但让逻辑更清晰）
    # ------------------------------------------------------------------
    def _keepalive_janitor(self, interval=10):
        """每 interval 秒扫一次，last_activity + keepalive*1.5 < now 就踢掉"""
        while True:
            time.sleep(interval)
            now = time.time()
            with self._lock:
                dead = [
                    cid for cid, c in self.clients.items()
                    if now - c["last_activity"] > c["keepalive"] * 1.5
                ]
                for cid in dead:
                    log.warning(f"keepalive timeout, kick {cid} "
                                f"(inactive {now - self.clients[cid]['last_activity']:.1f}s)")
                    self._disconnect_client(cid)

    # ------------------------------------------------------------------
    # _handle_client — 一个连接的主循环
    # ------------------------------------------------------------------
    def _handle_client(self, sock, addr):
        buffer = b""
        client_id = None
        try:
            while True:
                chunk = sock.recv(4096)
                if not chunk:
                    break
                buffer += chunk

                # 循环解包（一个 TCP 包可能含多个 MQTT 包）
                while len(buffer) >= 2:
                    fixed_header = buffer[0]
                    packet_type = (fixed_header >> 4) & 0x0F
                    flags = fixed_header & 0x0F

                    remaining, consumed = self._decode_remaining_length(buffer[1:])
                    if remaining is None:
                        break  # 包不完整，等更多数据
                    total_len = 1 + consumed + remaining
                    if len(buffer) < total_len:
                        break  # 包不完整

                    packet = buffer[1 + consumed:total_len]
                    buffer = buffer[total_len:]

                    # BUG #3 修复：recv 本身也算 activity
                    with self._lock:
                        if client_id and client_id in self.clients:
                            self.clients[client_id]["last_activity"] = time.time()

                    handlers = {
                        1: self._handle_connect,
                        3: self._handle_publish,
                        4: self._handle_puback,
                        8: self._handle_subscribe,
                        10: self._handle_unsubscribe,
                        12: self._handle_pingreq,
                        14: self._handle_disconnect,
                    }
                    h = handlers.get(packet_type)
                    if h:
                        resp = h(sock, packet, flags)
                        if packet_type == 1:     # CONNECT 返回 client_id
                            client_id = resp
                        if packet_type == 14:    # DISCONNECT 直接退出
                            return
        except (ConnectionResetError, OSError):
            pass
        finally:
            with self._lock:
                if client_id:
                    log.info(f"client {client_id} disconnected")
                    self._disconnect_client(client_id)
            try:
                sock.close()
            except Exception:
                pass

    # ------------------------------------------------------------------
    # BUG #1 修复：CONNECT 包解析 — 正确推进 offset
    # ------------------------------------------------------------------
    def _handle_connect(self, sock, packet, flags):
        offset = 0

        # 1. protocol name
        proto_name_len = struct.unpack_from(">H", packet, offset)[0]; offset += 2
        proto_name = packet[offset:offset + proto_name_len]; offset += proto_name_len

        # 2. protocol level
        proto_level = packet[offset]; offset += 1

        # 3. connect flags
        conn_flags = packet[offset]; offset += 1
        has_username = bool(conn_flags & 0x80)
        has_password = bool(conn_flags & 0x40)
        has_will = bool(conn_flags & 0x04)
        has_cleansession = bool(conn_flags & 0x02)

        # 4. keepalive
        keepalive = struct.unpack_from(">H", packet, offset)[0]; offset += 2

        # 5. client id
        client_id_len = struct.unpack_from(">H", packet, offset)[0]; offset += 2
        client_id = packet[offset:offset + client_id_len].decode("utf-8"); offset += client_id_len

        # 6. will topic + will message（跳过）
        if has_will:
            will_topic_len = struct.unpack_from(">H", packet, offset)[0]; offset += 2 + will_topic_len
            will_msg_len = struct.unpack_from(">H", packet, offset)[0]; offset += 2 + will_msg_len

        # ★★★ BUG #1 以前就是这儿没推进 offset 就读 username！★★★
        # 7. username
        username = None
        if has_username:
            u_len = struct.unpack_from(">H", packet, offset)[0]; offset += 2
            username = packet[offset:offset + u_len].decode("utf-8"); offset += u_len

        # 8. password
        password = None
        if has_password:
            p_len = struct.unpack_from(">H", packet, offset)[0]; offset += 2
            password = packet[offset:offset + p_len].decode("utf-8"); offset += p_len

        log.info(f"CONNECT client_id={client_id} user={username} keepalive={keepalive}")

        # 注册 client
        with self._lock:
            self.clients[client_id] = {
                "sock": sock,
                "addr": sock.getpeername(),
                "keepalive": max(keepalive, 120),
                "last_activity": time.time(),    # BUG #3 修复：connect 时就打时间戳
                "subscriptions": set(),
                "inflight": {},                  # packet_id -> (topic, payload, qos) 等 PUBACK 重发用
            }

        # CONNACK
        connack = bytes([0x20, 0x02, 0x00, 0x00])  # 0=accepted
        try:
            sock.sendall(connack)
        except Exception:
            pass
        return client_id

    # ------------------------------------------------------------------
    # SUBSCRIBE
    # ------------------------------------------------------------------
    def _handle_subscribe(self, sock, packet, flags):
        offset = 0
        packet_id = struct.unpack_from(">H", packet, offset)[0]; offset += 2
        topics = []
        while offset < len(packet):
            t_len = struct.unpack_from(">H", packet, offset)[0]; offset += 2
            t = packet[offset:offset + t_len].decode("utf-8"); offset += t_len
            qos = packet[offset]; offset += 1
            topics.append((t, qos))

        # 找 client
        cid = None
        for k, c in self.clients.items():
            if c["sock"] is sock:
                cid = k; break
        if not cid:
            return

        with self._lock:
            for t, _ in topics:
                self.clients[cid]["subscriptions"].add(t)
                self.topics.setdefault(t, set()).add(cid)
            # BUG #3 修复：subscribe 本身也算 activity!
            self.clients[cid]["last_activity"] = time.time()

        # SUBACK
        rcodes = bytes([0x00] * len(topics))  # 0=granted QoS 0
        suback = struct.pack(">BBH", 0x90, 2 + len(rcodes), packet_id) + rcodes
        try:
            sock.sendall(suback)
        except Exception:
            pass
        log.info(f"SUBSCRIBE {cid}: {[t for t,_ in topics]}")

    # ------------------------------------------------------------------
    # PUBLISH — 收到 client 发来的 PUBLISH，路由给所有订阅者
    # ------------------------------------------------------------------
    def _handle_publish(self, sock, packet, flags):
        dup = (flags & 0x08) >> 3
        qos = (flags & 0x06) >> 1
        retain = flags & 0x01

        offset = 0
        topic_len = struct.unpack_from(">H", packet, offset)[0]; offset += 2
        topic = packet[offset:offset + topic_len].decode("utf-8"); offset += topic_len

        packet_id = None
        if qos > 0:
            packet_id = struct.unpack_from(">H", packet, offset)[0]; offset += 2

        payload = packet[offset:]

        log.debug(f"PUBLISH [{topic}] qos={qos} payload={len(payload)}B")
        self._route_message(topic, payload, qos, sock)

        # QoS 1 → 发 PUBACK
        if qos == 1 and packet_id is not None:
            puback = struct.pack(">BBH", 0x40, 2, packet_id)
            try:
                sock.sendall(puback)
            except Exception:
                pass

    # ------------------------------------------------------------------
    # ★★★ BUG #2 + #3 核心修复：_route_message ★★★
    # ------------------------------------------------------------------
    def _route_message(self, topic, payload, pub_qos, pub_sock):
        """把一条 PUBLISH 路由给所有订阅 topic 的 client"""
        with self._lock:
            publisher_id = None
            for k, c in self.clients.items():
                if c["sock"] is pub_sock:
                    publisher_id = k; break

            # 1) 收集所有匹配订阅的 subscriber
            matched_subs = []
            for sub_topic, sub_ids in self.topics.items():
                if self._topic_match(topic, sub_topic):
                    for sid in sub_ids:
                        if sid != publisher_id and sid in self.clients:
                            matched_subs.append((sid, self.clients[sid]))

            # 2) 给每个 subscriber 发独立的包
            for sub_id, sub_client in matched_subs:
                sub_qos = 0  # 取 subscriber 声明的 QoS（简化版；完整版从 sub 记录里取）
                effective_qos = min(pub_qos, sub_qos)  # BUG #2 修复：取 min QoS

                # BUG #2 修复：每个 subscriber 递增独立的 packet_id
                self._next_packet_id = (self._next_packet_id % 65535) + 1
                assigned_packet_id = self._next_packet_id

                # 拼 PUBLISH 包
                fixed_flags = (effective_qos << 1)  # dup=0, retain=0
                remaining = 2 + len(topic)
                if effective_qos > 0:
                    remaining += 2  # packet_id
                remaining += len(payload)

                buf = bytearray()
                buf.append(0x30 | fixed_flags)
                buf.extend(self._encode_remaining_length(remaining))
                buf.extend(struct.pack(">H", len(topic)))
                buf.extend(topic.encode("utf-8"))
                if effective_qos > 0:
                    buf.extend(struct.pack(">H", assigned_packet_id))
                buf.extend(payload)

                # ★★★ BUG #3 修复：发消息也算 subscriber 的 activity! ★★★
                try:
                    sub_client["sock"].sendall(bytes(buf))
                    sub_client["last_activity"] = time.time()
                except Exception as e:
                    log.warning(f"route send fail {sub_id}: {e}")

                # QoS 1 记录 inflight，等 PUBACK
                if effective_qos == 1:
                    sub_client["inflight"][assigned_packet_id] = (topic, payload, effective_qos)

    # ------------------------------------------------------------------
    # 工具方法
    # ------------------------------------------------------------------
    @staticmethod
    def _topic_match(topic: str, sub_topic: str) -> bool:
        """MQTT topic 通配符匹配：+ 单层, # 多层"""
        t_parts = topic.split("/")
        s_parts = sub_topic.split("/")
        for i, sp in enumerate(s_parts):
            if sp == "#":
                return True
            if i >= len(t_parts):
                return False
            if sp == "+":
                continue
            if sp != t_parts[i]:
                return False
        return len(t_parts) == len(s_parts)

    @staticmethod
    def _encode_remaining_length(n: int) -> bytes:
        out = bytearray()
        while True:
            byte = n % 128
            n //= 128
            if n > 0:
                byte |= 0x80
            out.append(byte)
            if n == 0:
                break
        return bytes(out)

    @staticmethod
    def _decode_remaining_length(buf: bytes):
        multiplier = 1
        value = 0
        consumed = 0
        while True:
            if consumed >= len(buf):
                return None, 0
            byte = buf[consumed]; consumed += 1
            value += (byte & 0x7F) * multiplier
            if byte & 0x80 == 0:
                break
            multiplier *= 128
            if multiplier > 128 * 128 * 128:
                return None, 0
        return value, consumed

    def _disconnect_client(self, client_id):
        c = self.clients.pop(client_id, None)
        if not c:
            return
        for t in list(self.topics.keys()):
            self.topics[t].discard(client_id)
            if not self.topics[t]:
                del self.topics[t]
