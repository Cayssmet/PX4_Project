#!/usr/bin/env python3
"""假小车 —— 连上树莓派的 pos_link 端口，双向收发、校验、打印。

用途：手边没有真板子时，验证「服务端在下发、帧收全了、序号连续」，
并模拟小车按键上行发送 `0x10 MISSION_START`。

    python3 tools/pos_link_sim.py                     # 默认连 192.168.50.1:5000
    python3 tools/pos_link_sim.py --host 127.0.0.1    # 在本机连本机
    python3 tools/pos_link_sim.py --seconds 20 --quiet
    python3 tools/pos_link_sim.py --start 1           # 连上后发 3 次选项 1
    python3 tools/pos_link_sim.py --start 4 --start-repeat 5 --start-delay 1.0

真 ESP32-P4 走的是同一套流程（TCP 客户端 + 逐字节找 `AA 55`）；
ESP32-C6 只做 WiFi 透传，不解析字节，所以这个脚本收得对，板子基本也就收得对。

故意**不 import** `pos_link.frame`：没 `colcon build` 也能直接跑，
顺便当第二份独立实现，和包里的实现互相印证。

v4 帧格式见 docs/v4_总体方案与软件框架.md §五.1。
"""

from __future__ import annotations

import argparse
import socket
import struct
import sys
import time
from typing import Dict, List, Optional, Tuple

HEAD = b"\xAA\x55"
TAIL = b"\x0D\x0A"
FRAME_LEN = 12

TYPE_UAV_POS = 0x01
TYPE_FIRE_POS = 0x02
TYPE_UAV_STATE = 0x03
TYPE_MISSION_START = 0x10
MISSION_START_MAGIC = 0x5A5A

#: 本脚本是假小车，只关心派 → 车的三种下行帧
DOWNLINK_TYPES = frozenset({TYPE_UAV_POS, TYPE_FIRE_POS, TYPE_UAV_STATE})

#: (msg_type, seq, p1, p2)
Frame = Tuple[int, int, int, int]


def crc16_ccitt(data: bytes) -> int:
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def parse_frame(frame: bytes) -> Optional[Frame]:
    if len(frame) != FRAME_LEN or frame[:2] != HEAD or frame[10:] != TAIL:
        return None
    if frame[2] not in DOWNLINK_TYPES:
        return None
    if crc16_ccitt(frame[:8]) != struct.unpack_from("<H", frame, 8)[0]:
        return None
    msg_type, seq, p1, p2 = struct.unpack("<BBhh", frame[2:8])
    return msg_type, seq, p1, p2


def build_mission_start_frame(mission_id: int, seq: int = 0) -> bytes:
    """独立实现 0x10：p1=mission_id，p2=magic 0x5A5A。"""
    body = HEAD + struct.pack(
        "<BBhh", TYPE_MISSION_START, seq & 0xFF, mission_id, MISSION_START_MAGIC
    )
    return body + struct.pack("<H", crc16_ccitt(body)) + TAIL


class Reader:
    """把 TCP 字节流切成帧，并统计好帧/坏帧/序号跳变。"""

    def __init__(self) -> None:
        self._buf = bytearray()
        self.good = 0
        self.bad = 0
        self.gaps = 0
        self.by_type: Dict[int, int] = {}
        self._last_seq: Optional[int] = None

    def feed(self, data: bytes) -> List[Frame]:
        out: List[Frame] = []
        self._buf.extend(data)
        while True:
            start = self._buf.find(HEAD)
            if start < 0:
                if len(self._buf) > 1:
                    del self._buf[:-1]
                return out
            if start:
                del self._buf[:start]
            if len(self._buf) < FRAME_LEN:
                return out

            frame = bytes(self._buf[:FRAME_LEN])
            parsed = parse_frame(frame)
            if parsed is None:
                # 只丢假帧头 2 字节，避免吞掉紧邻的真帧
                self.bad += 1
                del self._buf[:2]
                continue

            del self._buf[:FRAME_LEN]
            msg_type, seq = parsed[0], parsed[1]
            if self._last_seq is not None:
                expected = (self._last_seq + 1) & 0xFF
                if seq != expected:
                    self.gaps += 1
            self._last_seq = seq
            self.good += 1
            self.by_type[msg_type] = self.by_type.get(msg_type, 0) + 1
            out.append(parsed)


def describe(msg_type: int, seq: int, p1: int, p2: int) -> str:
    if msg_type == TYPE_UAV_POS:
        return f"UAV_POS   seq={seq:3d} x={p1:6d} y={p2:6d} cm"
    if msg_type == TYPE_FIRE_POS:
        return f"FIRE_POS  seq={seq:3d} x={p1:6d} y={p2:6d} cm"
    u16 = p2 & 0xFFFF
    mission_id = u16 & 0xFF
    flags = (u16 >> 8) & 0xFF
    return (
        f"UAV_STATE seq={seq:3d} state={p1:3d} "
        f"mission_id={mission_id:3d} flags=0x{flags:02X}"
    )


def parse_args(argv: Optional[List[str]] = None) -> argparse.Namespace:
    ap = argparse.ArgumentParser(description="假小车：双向收发 pos_link v4 帧")
    ap.add_argument("--host", default="192.168.50.1", help="树莓派地址（默认 192.168.50.1）")
    ap.add_argument("--port", type=int, default=5000, help="桥接端口（默认 5000）")
    ap.add_argument("--seconds", type=float, default=0.0, help="跑多久后退出，0 = 一直跑")
    ap.add_argument("--quiet", action="store_true", help="不逐帧打印，只打统计")
    ap.add_argument(
        "--start",
        type=int,
        choices=range(1, 6),
        default=None,
        metavar="1..5",
        help="连上后发送 0x10 MISSION_START 的任务号",
    )
    ap.add_argument(
        "--start-repeat",
        type=int,
        default=3,
        help="MISSION_START 连发次数（相同 seq，默认 3）",
    )
    ap.add_argument(
        "--start-delay",
        type=float,
        default=0.5,
        help="连上后等多少秒再发 MISSION_START（默认 0.5）",
    )
    return ap.parse_args(argv)


def main(argv: Optional[List[str]] = None) -> int:
    args = parse_args(argv)
    reader = Reader()
    deadline = None if args.seconds <= 0 else time.monotonic() + args.seconds

    def time_left() -> bool:
        return deadline is None or time.monotonic() < deadline

    sock: Optional[socket.socket] = None
    try:
        while time_left():
            if sock is None:
                try:
                    sock = socket.create_connection((args.host, args.port), timeout=5.0)
                except OSError as exc:
                    print(f"连接 {args.host}:{args.port} 失败：{exc}（1 秒后重试）", file=sys.stderr)
                    time.sleep(1.0)
                    continue
                print(f"已连接 {args.host}:{args.port}，等帧……（Ctrl-C 退出）")
                sock.settimeout(3.0)

                if args.start is not None:
                    if args.start_delay > 0:
                        time.sleep(args.start_delay)
                    repeats = max(1, int(args.start_repeat))
                    payload = build_mission_start_frame(args.start, seq=0) * repeats
                    try:
                        sock.sendall(payload)
                        print(
                            f"已发送 MISSION_START mission_id={args.start} "
                            f"seq=0 × {repeats}（0x10，magic=0x5A5A）"
                        )
                    except OSError as exc:
                        print(f"发送 MISSION_START 失败：{exc}", file=sys.stderr)
                        sock.close()
                        sock = None
                        continue

            try:
                data = sock.recv(256)
            except socket.timeout:
                print("3 秒没收到数据：树莓派那边还没有坐标源？", file=sys.stderr)
                continue
            except OSError as exc:
                print(f"接收出错：{exc}", file=sys.stderr)
                sock.close()
                sock = None
                continue

            if not data:
                print("对端关闭了连接（桥接节点重启了？），重连中……", file=sys.stderr)
                sock.close()
                sock = None
                continue

            for frame in reader.feed(data):
                if not args.quiet:
                    msg_type, seq, p1, p2 = frame
                    print(f"[0x{msg_type:02X}] {describe(msg_type, seq, p1, p2)}")
    except KeyboardInterrupt:
        print()
    finally:
        if sock is not None:
            sock.close()

    counts = " / ".join(
        f"0x{t:02X}={reader.by_type.get(t, 0)}"
        for t in (TYPE_UAV_POS, TYPE_FIRE_POS, TYPE_UAV_STATE)
    )
    print(
        f"共收到 {reader.good} 个好帧（{counts}），{reader.bad} 个坏帧，"
        f"{reader.gaps} 次序号跳变"
    )
    return 0 if reader.good else 1


if __name__ == "__main__":
    raise SystemExit(main())
