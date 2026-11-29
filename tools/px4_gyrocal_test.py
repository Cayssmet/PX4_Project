#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
陀螺仪标定"是否真的执行"的数值判据实验。

原理：陀螺仪标定只需 2-3 秒，且一定会重写 CAL_GYRO*_XOFF/YOFF/ZOFF（量级 1e-3）。
所以「标定前读参数 → 发 param1=1 → 等 8 秒 → 再读参数」，比较数值即可判定标定到底跑没跑，
完全不依赖 STATUSTEXT / 控制台。

用法：
  python px4_gyrocal_test.py COM9
"""
import sys
import time
import struct

from pymavlink import mavutil

NAMES = [
    "CAL_GYRO0_XOFF", "CAL_GYRO0_YOFF", "CAL_GYRO0_ZOFF", "CAL_GYRO0_ID",
    "CAL_GYRO1_XOFF", "CAL_GYRO1_YOFF", "CAL_GYRO1_ZOFF", "CAL_GYRO1_ID",
]


def read_param(conn, ts, tc, name, timeout=3.0):
    """读一个参数；INT32 参数会以 float32 位模式回来，需要还原。"""
    conn.mav.param_request_read_send(ts, tc, name.encode(), -1)
    t0 = time.time()
    while time.time() - t0 < timeout:
        msg = conn.recv_match(type="PARAM_VALUE", blocking=True, timeout=0.5)
        if msg is None:
            continue
        pname = msg.param_id
        if isinstance(pname, bytes):
            pname = pname.decode("utf-8", "ignore")
        pname = pname.rstrip("\x00")
        if pname != name:
            continue
        raw = msg.param_value
        as_int = struct.unpack("<i", struct.pack("<f", raw))[0]
        kind = "INT" if (msg.param_type == 6 or name.endswith("_ID")) else "FLT"
        return raw, as_int, kind
    return None, None, None


def main():
    port = sys.argv[1] if len(sys.argv) > 1 else "COM9"
    conn = mavutil.mavlink_connection(port, baud=115200)
    hb = conn.wait_heartbeat(timeout=15)
    if hb is None:
        print("FAIL: 收不到心跳")
        return 1
    ts, tc = hb.get_srcSystem(), hb.get_srcComponent()
    print("connected sysid=%d compid=%d" % (ts, tc), flush=True)

    before = {}
    for n in NAMES:
        raw, as_int, kind = read_param(conn, ts, tc, n)
        before[n] = raw
        if raw is None:
            print("%-16s READ-FAIL" % n, flush=True)
        elif kind == "INT":
            print("%-16s int=%d" % (n, as_int), flush=True)
        else:
            print("%-16s %.9g" % (n, raw), flush=True)

    print("\n>>> 发陀螺仪标定 param1=1 ...", flush=True)
    conn.mav.command_long_send(ts, tc, 241, 0, 1, 0, 0, 0, 0, 0, 0)

    t0 = time.time()
    acked = False
    while time.time() - t0 < 5:
        m = conn.recv_match(type="COMMAND_ACK", blocking=True, timeout=0.5)
        if m and m.command == 241:
            print("ACK result=%d" % m.result, flush=True)
            acked = True
            break
    if not acked:
        print("ACK 未收到", flush=True)

    print("\n等 8 秒（标定本身只要 2-3 秒）...", flush=True)
    time.sleep(8)

    print("\n=== 标定后 ===", flush=True)
    changed = []
    for n in NAMES:
        raw, as_int, kind = read_param(conn, ts, tc, n)
        if raw is None:
            print("%-16s READ-FAIL" % n, flush=True)
            continue
        if kind == "INT":
            print("%-16s int=%d" % (n, as_int), flush=True)
        else:
            print("%-16s %.9g" % (n, raw), flush=True)
        if before[n] is not None and raw != before[n]:
            changed.append(n)

    print("\n变化了的参数：%s" % (", ".join(changed) if changed else "无"), flush=True)
    if changed:
        print("结论：陀螺仪标定确实执行了并写入了新参数。", flush=True)
    else:
        print("结论：参数零变化 ⇒ 标定没有真正跑起来（不是反馈通道的问题）。", flush=True)
    conn.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
