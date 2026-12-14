#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
modbus_scan.py — Modbus RTU 单设备探测 & 原始字节监听工具
为 roto_mobile_sales_cart 的 RK3588 485 外设逐个验证而写。

功能:
  scan   扫描 (波特率 × 从站地址) 组合，找出设备默认参数
  read   读保持寄存器 (FC03) / 输入寄存器 (FC04)，验证通断
  write  写单个寄存器 (FC06)，用于改从站地址/波特率等配置
  listen 打开端口抓 N 秒原始字节（自定义协议设备：逆变器/灯带K8/咖啡机/冷藏箱）

依赖: 零第三方依赖！优先用 pyserial（若已装），否则自动回退到 Python 内置 termios。
      所以 RK3588 上 apt/pip 都不可用时也能直接跑。

示例:
  # 扫底盘（已知在某个口，找出波特率+从站号）
  python3 modbus_scan.py scan --port /dev/cart_485_port0

  # 限定范围快扫
  python3 modbus_scan.py scan --port /dev/cart_485_port0 --baud 9600,115200 --slaves 1-8

  # 读 BMS 电压寄存器
  python3 modbus_scan.py read --port /dev/cart_485_port2 --baud 9600 --slave 2 --reg 0 --count 4

  # 抓自定义协议设备的原始响应（先发一帧再听，或纯监听）
  python3 modbus_scan.py listen --port /dev/cart_485_port3 --baud 115200 --seconds 5
"""

import argparse
import os
import select
import sys
import time
import struct
import termios


# ---------------------------------------------------------------------------
# 串口抽象：优先 pyserial，回退到内置 termios（零依赖）
# ---------------------------------------------------------------------------

try:
    import serial as _pyserial  # type: ignore
    _HAVE_PYSERIAL = True
except ImportError:
    _pyserial = None
    _HAVE_PYSERIAL = False


class _StdSerial:
    """用内置 termios 实现的最小串口类，API 与 pyserial 兼容到够用的程度。"""

    _BAUD_MAP = {
        0: termios.B0, 50: termios.B50, 75: termios.B75, 110: termios.B110,
        134: termios.B134, 150: termios.B150, 200: termios.B200, 300: termios.B300,
        600: termios.B600, 1200: termios.B1200, 1800: termios.B1800, 2400: termios.B2400,
        4800: termios.B4800, 9600: termios.B9600, 19200: termios.B19200,
        38400: termios.B38400, 57600: termios.B57600, 115200: termios.B115200,
        230400: termios.B230400, 460800: getattr(termios, "B460800", 0),
    }

    def __init__(self, port, baudrate=9600, bytesize=8, parity="N",
                 stopbits=1, timeout=0.3):
        if baudrate not in self._BAUD_MAP:
            raise ValueError(f"不支持的波特率: {baudrate}")
        self.port = port
        self._timeout = timeout
        self._fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        try:
            attrs = termios.tcgetattr(self._fd)
            # c_iflag / c_oflag / c_cflag / c_lflag / ispeed / ospeed / cc
            attrs[0] = 0  # input flags raw
            attrs[1] = 0  # output flags raw
            attrs[2] = termios.CLOCAL | termios.CREAD
            csize = {5: termios.CS5, 6: termios.CS6, 7: termios.CS7,
                     8: termios.CS8}.get(bytesize, termios.CS8)
            attrs[2] |= csize
            if parity == "E":
                attrs[2] |= termios.PARENB
            elif parity == "O":
                attrs[2] |= termios.PARENB | termios.PARODD
            if stopbits == 2:
                attrs[2] |= termios.CSTOPB
            attrs[3] = 0  # local flags raw (no echo, no signals)
            attrs[4] = self._BAUD_MAP[baudrate]
            attrs[5] = self._BAUD_MAP[baudrate]
            attrs[6][termios.VMIN] = 0
            attrs[6][termios.VTIME] = 0
            termios.tcsetattr(self._fd, termios.TCSANOW, attrs)
            termios.tcflush(self._fd, termios.TCIOFLUSH)
        except Exception:
            os.close(self._fd)
            raise

    def reset_input_buffer(self):
        try:
            termios.tcflush(self._fd, termios.TCIFLUSH)
        except Exception:
            pass

    def reset_output_buffer(self):
        try:
            termios.tcflush(self._fd, termios.TCOFLUSH)
        except Exception:
            pass

    def write(self, data):
        return os.write(self._fd, data)

    def flush(self):
        try:
            termios.tcdrain(self._fd)
        except Exception:
            pass

    def read(self, size):
        # 用 select 实现超时
        if self._timeout is None or self._timeout <= 0:
            try:
                return os.read(self._fd, size)
            except BlockingIOError:
                return b""
        r, _, _ = select.select([self._fd], [], [], self._timeout)
        if not r:
            return b""
        try:
            return os.read(self._fd, size)
        except BlockingIOError:
            return b""

    def close(self):
        try:
            os.close(self._fd)
        except Exception:
            pass


def _make_serial(port, baud, timeout):
    if _HAVE_PYSERIAL:
        return _pyserial.Serial(
            port=port, baudrate=baud,
            bytesize=_pyserial.EIGHTBITS,
            parity=_pyserial.PARITY_NONE,
            stopbits=_pyserial.STOPBITS_ONE,
            timeout=timeout,
        )
    return _StdSerial(port, baudrate=baud, timeout=timeout)


# ---------------------------------------------------------------------------
# Modbus RTU 核心
# ---------------------------------------------------------------------------

def crc16_modbus(data: bytes) -> bytes:
    """Modbus CRC16 (多项式 0xA001)，返回低字节在前的 2 字节。"""
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            if crc & 0x0001:
                crc = (crc >> 1) ^ 0xA001
            else:
                crc >>= 1
    return bytes([crc & 0xFF, (crc >> 8) & 0xFF])


def build_frame(slave: int, fc: int, payload: bytes) -> bytes:
    frame = bytes([slave, fc]) + payload
    return frame + crc16_modbus(frame)


def read_holding(ser, slave: int, reg: int, count: int, timeout: float) -> bytes | None:
    """FC03 读保持寄存器，返回完整响应帧（含 CRC），失败返回 None。"""
    req = build_frame(slave, 0x03, struct.pack(">HH", reg & 0xFFFF, count & 0xFFFF))
    return _transaction(ser, req, slave, 0x03, timeout)


def read_input(ser, slave: int, reg: int, count: int, timeout: float) -> bytes | None:
    """FC04 读输入寄存器。"""
    req = build_frame(slave, 0x04, struct.pack(">HH", reg & 0xFFFF, count & 0xFFFF))
    return _transaction(ser, req, slave, 0x04, timeout)


def write_single(ser, slave: int, reg: int, value: int, timeout: float) -> bool:
    """FC06 写单个寄存器，成功返回 True。"""
    req = build_frame(slave, 0x06, struct.pack(">HH", reg & 0xFFFF, value & 0xFFFF))
    resp = _transaction(ser, req, slave, 0x06, timeout)
    if resp is None:
        return False
    # 正常回显与请求一致（去掉 CRC 也应相等）
    return resp[:6] == req[:6]


def _transaction(ser, req: bytes, slave: int, fc: int, timeout: float) -> bytes | None:
    """发一帧，收响应，校验 slave/fc/CRC。返回原始响应或 None。"""
    ser.reset_input_buffer()
    ser.reset_output_buffer()
    try:
        ser.write(req)
        ser.flush()
    except Exception:
        return None

    # 收够至少 5 字节（slave+fc+len+crc2）或超时
    deadline = time.time() + timeout
    buf = bytearray()
    while time.time() < deadline:
        chunk = ser.read(64)
        if chunk:
            buf.extend(chunk)
            # Modbus RTU 用 3.5 字符间隔分帧，这里简化：收到 >=5 字节且
            # 再等一小段无新数据即认为帧结束
            if len(buf) >= 5:
                time.sleep(0.01)
                more = ser.read(64)
                if more:
                    buf.extend(more)
                break
        else:
            time.sleep(0.002)

    if len(buf) < 5:
        return None
    resp = bytes(buf)
    # 校验：首字节是 slave，第二字节 & 0x7F == fc（去掉异常位）
    if resp[0] != slave:
        return None
    if (resp[1] & 0x7F) != fc:
        return None
    # CRC 校验（最后两字节）
    if len(resp) >= 2 and crc16_modbus(resp[:-2]) != resp[-2:]:
        return None
    # 异常响应（fc 最高位=1）
    if resp[1] & 0x80:
        return None
    return resp


# ---------------------------------------------------------------------------
# 子命令实现
# ---------------------------------------------------------------------------

def open_port(port: str, baud: int, timeout: float = 0.3):
    return _make_serial(port, baud, timeout)


def cmd_scan(args):
    bauds = [int(b) for b in args.baud.split(",") if b.strip()]
    lo, hi = _parse_range(args.slaves)
    print(f"[SCAN] port={args.port}  baud={bauds}  slaves={lo}~{hi}  fc=0x03 reg=0 count=1")
    print("-" * 55)
    hits = []
    for baud in bauds:
        try:
            ser = open_port(args.port, baud, timeout=args.timeout)
        except Exception as e:
            print(f"  baud {baud:>6}: 打开端口失败: {e}")
            continue
        for slave in range(lo, hi + 1):
            resp = read_holding(ser, slave, 0, 1, args.timeout)
            if resp is not None:
                data = resp[3:-2] if len(resp) >= 5 else b""
                print(f"  [HIT]  baud={baud:>6}  slave=0x{slave:02X}({slave})  resp={resp.hex()}  data={data.hex()}")
                hits.append((baud, slave))
            else:
                # 失败的不打印，保持输出干净；用 -v 看全量
                if args.verbose:
                    print(f"  baud={baud:>6} slave=0x{slave:02X}  无响应")
        ser.close()
    print("-" * 55)
    if hits:
        print(f"[DONE] 命中 {len(hits)} 个: " + ", ".join(f"{b}/0x{s:02X}" for b, s in hits))
        # 推荐第一组用于后续 read
        b, s = hits[0]
        print(f"       下一步示例: python3 {sys.argv[0]} read --port {args.port} --baud {b} --slave {s} --reg 0 --count 4")
    else:
        print("[DONE] 未命中。检查：① 485 A/B 线是否接反  ② 设备是否上电  ③ 是否是自定义协议设备（用 listen 抓包）")


def cmd_read(args):
    ser = open_port(args.port, args.baud, timeout=args.timeout)
    fn = read_holding if args.fc == 3 else read_input
    resp = fn(ser, args.slave, args.reg, args.count, args.timeout)
    ser.close()
    if resp is None:
        print(f"[FAIL] 无响应或 CRC 错误 (port={args.port} baud={args.baud} slave={args.slave} fc={args.fc} reg={args.reg})")
        sys.exit(1)
    # 解析寄存器值
    nbytes = resp[2]
    regs = []
    for i in range(0, nbytes, 2):
        if i + 1 < len(resp) - 2:
            regs.append((resp[3 + i] << 8) | resp[3 + i + 1])
    print(f"[OK]   resp={resp.hex()}")
    for idx, val in enumerate(regs):
        print(f"       reg[{args.reg + idx}] = 0x{val:04X} ({val})")


def cmd_write(args):
    ser = open_port(args.port, args.baud, timeout=args.timeout)
    ok = write_single(ser, args.slave, args.reg, args.value, args.timeout)
    ser.close()
    if ok:
        print(f"[OK]   写入成功 reg[{args.reg}]=0x{args.value:04X} ({args.value})")
    else:
        print(f"[FAIL] 写入无响应 (port={args.port} baud={args.baud} slave={args.slave} reg={args.reg} value={args.value})")
        sys.exit(1)


def cmd_listen(args):
    ser = open_port(args.port, args.baud, timeout=0.05)
    print(f"[LISTEN] {args.port} @ {args.baud}  监听 {args.seconds}s ... (Ctrl-C 提前结束)")
    print("-" * 60)
    deadline = time.time() + args.seconds
    total = 0
    while time.time() < deadline:
        chunk = ser.read(256)
        if chunk:
            total += len(chunk)
            ts = time.strftime("%H:%M:%S")
            print(f"{ts}  +{len(chunk):>3}B  {chunk.hex(' ')}  ", end="")
            # 尝试打印可打印 ASCII
            ascii_part = "".join(chr(b) if 32 <= b < 127 else "." for b in chunk)
            print(f"| {ascii_part}")
    print("-" * 60)
    print(f"[DONE] 共收到 {total} 字节")
    ser.close()


def _parse_range(s: str) -> tuple[int, int]:
    if "-" in s:
        lo, hi = s.split("-", 1)
        return int(lo), int(hi)
    v = int(s)
    return v, v


def main():
    p = argparse.ArgumentParser(description="Modbus RTU 扫描 & 监听工具")
    sub = p.add_subparsers(dest="cmd", required=True)

    p_scan = sub.add_parser("scan", help="扫描波特率×从站地址")
    p_scan.add_argument("--port", required=True)
    p_scan.add_argument("--baud", default="9600,19200,38400,57600,115200,4800,2400")
    p_scan.add_argument("--slaves", default="1-16", help="从站范围，如 1-10 或 1-247 或 5")
    p_scan.add_argument("--timeout", type=float, default=0.25, help="每帧等待秒数")
    p_scan.add_argument("-v", "--verbose", action="store_true", help="打印无响应项")
    p_scan.set_defaults(func=cmd_scan)

    p_read = sub.add_parser("read", help="读寄存器 (FC03/FC04)")
    p_read.add_argument("--port", required=True)
    p_read.add_argument("--baud", type=int, required=True)
    p_read.add_argument("--slave", type=int, required=True)
    p_read.add_argument("--reg", type=int, default=0)
    p_read.add_argument("--count", type=int, default=1)
    p_read.add_argument("--fc", type=int, default=3, choices=[3, 4])
    p_read.add_argument("--timeout", type=float, default=0.3)
    p_read.set_defaults(func=cmd_read)

    p_write = sub.add_parser("write", help="写单个寄存器 (FC06)")
    p_write.add_argument("--port", required=True)
    p_write.add_argument("--baud", type=int, required=True)
    p_write.add_argument("--slave", type=int, required=True)
    p_write.add_argument("--reg", type=int, required=True)
    p_write.add_argument("--value", type=int, required=True)
    p_write.add_argument("--timeout", type=float, default=0.3)
    p_write.set_defaults(func=cmd_write)

    p_listen = sub.add_parser("listen", help="抓原始字节（自定义协议设备）")
    p_listen.add_argument("--port", required=True)
    p_listen.add_argument("--baud", type=int, required=True)
    p_listen.add_argument("--seconds", type=int, default=5)
    p_listen.set_defaults(func=cmd_listen)

    args = p.parse_args()
    args.func(args)


if __name__ == "__main__":
    main()
