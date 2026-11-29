#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
持续监听 STATUSTEXT（飞控 mavlink_log 消息），带超时自动退出。

用途：加速度计六面标定时，PX4 会通过 mavlink_log 发
  "[cal] calibration started: 2 accel"
  "[cal] down orientation detected"
  "[cal] down side done, rotate to a different side"
  "[cal] calibration done: 2 accel"
这类消息。把它们打到 stdout，就能实时知道标定走到哪一步。

用法：
  python px4_status_text_watch.py COM9 --seconds 300
"""
import argparse
import sys
import time

from pymavlink import mavutil


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("port", nargs="?", default="COM9")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--seconds", type=float, default=300.0)
    args = ap.parse_args()

    conn = mavutil.mavlink_connection(args.port, baud=args.baud)
    if conn.wait_heartbeat(timeout=20) is None:
        print("FAIL: 收不到心跳", flush=True)
        return 1

    t0 = time.time()
    n = 0
    while time.time() - t0 < args.seconds:
        msg = conn.recv_match(type="STATUSTEXT", blocking=True, timeout=1.0)
        if msg is None:
            continue
        text = msg.text
        if isinstance(text, bytes):
            text = text.decode("utf-8", "ignore")
        text = text.rstrip("\x00")
        n += 1
        print("[%6.1fs] sev=%d %s" % (time.time() - t0, msg.severity, text), flush=True)

    print("== 监听结束，共 %d 条 STATUSTEXT ==" % n, flush=True)
    conn.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
