#!/usr/bin/env python3
"""
UDP 链路测试工具 —— 在电脑或树莓派上跑，模拟「树莓派发坐标给车」。

用法：
    python udp_test.py                # 连续发 PING，看有没有 PONG
    python udp_test.py --fire 23 31   # 发一次火源坐标 (23, 31) dm
    python udp_test.py --fire 23 31 --loop   # 持续发坐标

前提：电脑的 WiFi 已经连上车的热点 FIRE-CAR（密码 12345678），
      拿到 192.168.4.x 的地址。
"""

import argparse
import socket
import sys
import time

CAR_IP = "192.168.4.1"
CAR_PORT = 3333


def local_ip():
    """拿到本机在热点网段里的地址（不实际发包，靠路由表探测）"""
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.connect((CAR_IP, CAR_PORT))
        return s.getsockname()[0]
    except OSError:
        return "?"
    finally:
        s.close()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--ip", default=CAR_IP)
    ap.add_argument("--port", type=int, default=CAR_PORT)
    ap.add_argument("--fire", nargs=2, type=float, metavar=("X", "Y"),
                    help="发火源坐标（dm），例如 --fire 23 31")
    ap.add_argument("--loop", action="store_true", help="持续发送")
    args = ap.parse_args()

    me = local_ip()
    print(f"本机地址 {me}  ->  目标 {args.ip}:{args.port}")
    if not me.startswith("192.168.4."):
        print("⚠ 本机不在 192.168.4.x 网段：WiFi 可能没连上 FIRE-CAR 热点")
        print("  Windows: 连 WiFi 后 ipconfig 看一下无线网卡的地址")
        print()

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.settimeout(1.5)

    def send(payload):
        sock.sendto(payload.encode(), (args.ip, args.port))
        try:
            data, _ = sock.recvfrom(256)
            return data.decode(errors="replace").strip()
        except socket.timeout:
            return None

    if args.fire:
        msg = f"FIRE,{args.fire[0]},{args.fire[1]}\n"
        print(f"发送 {msg.strip()}")
        reply = send(msg)
        print("回包:", reply if reply else "无（P4 不回坐标，正常）")
        if not args.loop:
            return
        while True:
            time.sleep(0.2)
            sock.sendto(msg.encode(), (args.ip, args.port))
        return

    print("每 1 秒发一次 PING，等 PONG（Ctrl+C 退出）")
    n_ok = 0
    n_sent = 0
    while True:
        n_sent += 1
        reply = send("PING\n")
        if reply:
            n_ok += 1
            print(f"[{n_sent}] PONG  ✓  累计 {n_ok}/{n_sent}")
        else:
            print(f"[{n_sent}] 无回包  累计 {n_ok}/{n_sent}")
        time.sleep(1.0)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\n退出")
        sys.exit(0)
