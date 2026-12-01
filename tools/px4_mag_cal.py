#!/usr/bin/env python3
"""罗盘标定 v2：由「检测到机身被转动」自动触发，避免人工对时。

用法：
    python px4_mag_cal.py COM9 --auto-start [--wait 600] [--rotate 60]

为什么要自动触发：
  PX4 的六面罗盘标定在**下发命令后 35 s 内**必须检测到旋转（否则报
  "Failed: This calibration requires rotation"）。人手和命令之间很难对时，
  所以这里改成：脚本一直等，一旦从 ATTITUDE 里看到角速率持续超过阈值，
  立刻下发标定命令 —— 用户只要「拿着飞机开始翻滚」即可。

流程：
  1. 连 COM9，打印标定前 CAL_MAG0_*
  2. 等机身被转动（角速率 > 0.4 rad/s 持续 0.3 s）→ 下发 param2=1
  3. 打印收到的 STATUSTEXT（本链路可能收不到，不代表失败）
  4. 转满 --rotate 秒后重读 CAL_MAG0_*，与标定前对比：
     OFF 变了 ⇒ 标定成功；没变 ⇒ 失败（再查 nsh dmesg）

★ 6 面：机头朝上 / 朝下 / 左侧朝下 / 右侧朝下 / 水平 / 倒扣，
  每面停稳 2–3 s，总时长要够 42 s。
"""
import math
import struct
import sys
import time

from pymavlink import mavutil

MAG_CAL_PARAMS = (
    "CAL_MAG0_XOFF", "CAL_MAG0_YOFF", "CAL_MAG0_ZOFF",
    "CAL_MAG0_XSCALE", "CAL_MAG0_YSCALE", "CAL_MAG0_ZSCALE",
    "CAL_MAG0_ROT", "CAL_MAG0_ID",
)
_INT_TYPES = {1: "<B", 2: "<b", 3: "<H", 4: "<h", 5: "<I", 6: "<i", 7: "<Q", 8: "<q"}

ROT_THRESHOLD = 0.4      # rad/s，单轴超过即认为开始转动
ROT_HOLD_S = 0.3         # 需要持续多久


def decode_param(msg):
    if msg.param_type in _INT_TYPES:
        fmt = _INT_TYPES[msg.param_type]
        return struct.unpack(fmt, struct.pack("<f", msg.param_value)[:struct.calcsize(fmt)])[0]
    return msg.param_value


def read_params(conn, ts, tc, names, timeout=20.0):
    out = {}
    for name in names:
        conn.mav.param_request_read_send(ts, tc, name.encode(), -1)
    t0 = time.time()
    while time.time() - t0 < timeout and len(out) < len(names):
        msg = conn.recv_match(type="PARAM_VALUE", blocking=True, timeout=0.4)
        if msg is None:
            continue
        pname = msg.param_id
        if isinstance(pname, bytes):
            pname = pname.decode("utf-8", "ignore")
        pname = pname.rstrip("\x00")
        if pname in names:
            out[pname] = decode_param(msg)
    return out


def show_params(tag, p):
    print("\n===== %s =====" % tag, flush=True)
    for name in MAG_CAL_PARAMS:
        print("  %-16s = %s" % (name, p.get(name, "读取失败")), flush=True)
    if all(k in p for k in ("CAL_MAG0_XOFF", "CAL_MAG0_YOFF", "CAL_MAG0_ZOFF")):
        off = [float(p["CAL_MAG0_XOFF"]), float(p["CAL_MAG0_YOFF"]), float(p["CAL_MAG0_ZOFF"])]
        print("  |硬磁偏移| = %.4f G" % (sum(v * v for v in off) ** 0.5), flush=True)
    print(flush=True)


def main():
    port = "COM9"
    auto_start = False
    wait_s = 600.0
    rotate_s = 60.0
    args = sys.argv[1:]
    for i, a in enumerate(args):
        if a == "--auto-start":
            auto_start = True
        elif a == "--wait":
            wait_s = float(args[i + 1])
        elif a == "--rotate":
            rotate_s = float(args[i + 1])
        elif not a.startswith("--") and args.index(a) == 0:
            port = a

    # 必须用 mavserial()：mavlink_connection('COM9') 在 Windows 下会把串口
    # 当成日志文件 open，收不到任何字节。
    conn = mavutil.mavserial(port, baud=115200, autoreconnect=False)
    hb = conn.wait_heartbeat(timeout=15)
    if hb is None:
        print("连不上 %s：收不到心跳" % port, flush=True)
        return 3
    ts, tc = hb.get_srcSystem(), hb.get_srcComponent()
    print("已连接 %s sysid=%d compid=%d" % (port, ts, tc), flush=True)

    before = read_params(conn, ts, tc, MAG_CAL_PARAMS)
    show_params("标定前", before)

    triggered = False
    t_wait0 = time.time()

    if auto_start:
        print("等待机身被转动（看到这句话就可以开始翻滚了，最多等 %d s）..." % wait_s, flush=True)
        hold = 0.0
        last_t = time.time()
        while time.time() - t_wait0 < wait_s:
            msg = conn.recv_match(type="ATTITUDE", blocking=True, timeout=0.5)
            now = time.time()
            dt = max(1e-3, now - last_t)
            last_t = now
            if msg is None:
                continue
            rate = max(abs(msg.rollspeed), abs(msg.pitchspeed), abs(msg.yawspeed))
            if rate > ROT_THRESHOLD:
                hold += dt
            else:
                hold = 0.0
            if hold >= ROT_HOLD_S:
                triggered = True
                break
        if not triggered:
            print("等了 %.0f s 没检测到转动，放弃。" % wait_s, flush=True)
            return 4
        print("检测到转动，立刻下发标定命令（此时才允许 35 s 检测窗口）", flush=True)

    if not triggered:
        input("按回车下发标定命令，然后立刻开始翻滚：")

    conn.mav.command_long_send(ts, tc, 241, 0, 0, 1, 0, 0, 0, 0, 0)
    print("已发 MAV_CMD_PREFLIGHT_CALIBRATION(param2=1)", flush=True)

    t0 = time.time()
    acked = False
    while time.time() - t0 < 5:
        msg = conn.recv_match(blocking=True, timeout=0.3)
        if msg is None:
            continue
        if msg.get_type() == "COMMAND_ACK" and msg.command == 241:
            print("标定命令 ACK result=%d（0=ACCEPTED）" % msg.result, flush=True)
            acked = True
    if not acked:
        print("（没收到 ACK，可能链路不转发 COMMAND_ACK，继续）", flush=True)

    print("现在请按 6 个面连续翻滚，持续 %.0f s ..." % rotate_s, flush=True)
    t1 = time.time()
    n_txt = 0
    while time.time() - t1 < rotate_s:
        msg = conn.recv_match(blocking=True, timeout=0.5)
        el = time.time() - t1
        if msg is not None and msg.get_type() == "STATUSTEXT":
            s = msg.text
            if isinstance(s, bytes):
                s = s.decode("utf-8", "ignore")
            s = s.rstrip("\x00")
            if s:
                n_txt += 1
                print("[%5.1fs] %s" % (el, s), flush=True)
        elif int(el) % 10 == 0 and el - int(el) < 0.5:
            print("  ...已转 %.0f s / %.0f s" % (el, rotate_s), flush=True)
    print("翻滚阶段结束，收到 STATUSTEXT %d 条" % n_txt, flush=True)

    time.sleep(1.0)
    after = read_params(conn, ts, tc, MAG_CAL_PARAMS)
    show_params("标定后", after)

    ok = False
    if before and after and "CAL_MAG0_ID" in after:
        changed = before.get("CAL_MAG0_ID") != after.get("CAL_MAG0_ID")
        off_moved = any(abs(float(after.get(k, 0)) - float(before.get(k, 0))) > 1e-3
                        for k in ("CAL_MAG0_XOFF", "CAL_MAG0_YOFF", "CAL_MAG0_ZOFF"))
        ok = changed or off_moved
        print("ID: %s -> %s，OFF 变化=%s ⇒ %s"
              % (before.get("CAL_MAG0_ID"), after.get("CAL_MAG0_ID"), off_moved,
                 "标定写入了" if ok else "没写入（失败）"), flush=True)
    conn.close()
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
