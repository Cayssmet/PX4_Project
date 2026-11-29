#!/usr/bin/env python3
"""
px4_accel_cal_nsh.py -- 触发 PX4 加速度计六面标定，并通过 nsh 控制台（而不是
MAVLink STATUSTEXT）实时回显 [cal] 进度。

存在理由
--------
这台飞机的 USB MAVLink 口跑在 Onboard 模式（/dev/ttyACM0, instance #3），
STATUSTEXT 流根本发不到地面站 —— 实测 169 秒 6 万条报文里 0 条 STATUSTEXT。
所以 px4_accel_cal.py 那套"打印 STATUSTEXT"的路子在这里是瞎的。

但 nsh 控制台是好的（走 SERIAL_CONTROL 126）。而 PX4 把每一条 mavlink_log
（也就是本该变成 STATUSTEXT 的那些字）同时发布到 uORB 主题 mavlink_log 上。
于是：开一个 `listener mavlink_log` 挂在控制台里，再扣扳机触发标定，
就能从控制台这一侧看到完整的 [cal] 进度。

用法
----
    set PYTHONPATH=D:\\09_PX4\\PX4_Project\\tools\\.pylibs
    python px4_accel_cal_nsh.py COM9
    python px4_accel_cal_nsh.py COM9 --timeout 300

参数
----
    --timeout  最长等待秒数（默认 300）
    --baud     串口波特率（默认 115200）

★ 前置条件
  - 飞机上锁（disarmed）、拆桨、USB 线留足余量
  - 人拿稳机身，六个面各停 6 秒左右

★ 会被自动识别的结束标志
    "[cal] calibration done: accel"    成功，参数已写 flash
    "[cal] calibration failed"         失败
    "[cal] calibration cancelled"      取消
"""

import argparse
import sys
import time

try:
    from pymavlink import mavutil
except ImportError:
    sys.exit("缺少 pymavlink。先运行：\n"
             "  python -m pip install --target D:\\09_PX4\\PX4_Project\\tools\\.pylibs pymavlink\n"
             "并设置 PYTHONPATH=D:\\09_PX4\\PX4_Project\\tools\\.pylibs")

SERIAL_CONTROL_DEV_SHELL = 10
FLAG_RESPOND = 2
FLAG_EXCLUSIVE = 4

MAV_CMD_PREFLIGHT_CALIBRATION = 241

DONE_MARKERS = ("calibration done: accel", "calibration failed", "calibration cancelled")


def nsh_payload(cmd):
    """把一条 nsh 命令打包成 SERIAL_CONTROL 的 70 字节定长负载。"""
    raw = (cmd.rstrip("\n") + "\n").encode("utf-8")
    return len(raw), raw.ljust(70, b"\x00")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("port", nargs="?", default="COM9")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--timeout", type=float, default=300.0)
    args = ap.parse_args()

    m = mavutil.mavserial(args.port, baud=args.baud, autoreconnect=False)
    m.port.flushInput()
    print(f"[连接] {args.port} @ {args.baud} ...", flush=True)
    hb = m.wait_heartbeat(timeout=20)
    if hb is None:
        sys.exit("[失败] 没收到心跳。检查飞控是否上电、QGC 是否占着串口。")
    ts, tc = hb.get_srcSystem(), hb.get_srcComponent()
    print(f"[连接] 成功 system={ts}", flush=True)

    m.mav.heartbeat_send(
        mavutil.mavlink.MAV_TYPE_GCS,
        mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)

    # ---- 第一步：在控制台里挂上 mavlink_log 监听 ----
    print("[步骤] 控制台挂载 listener mavlink_log", flush=True)
    n, pad = nsh_payload("listener mavlink_log")
    m.mav.serial_control_send(SERIAL_CONTROL_DEV_SHELL, FLAG_RESPOND | FLAG_EXCLUSIVE,
                              0, 0, n, pad)
    time.sleep(2.0)

    # ---- 第二步：扣扳机 ----
    print("[步骤] MAV_CMD_PREFLIGHT_CALIBRATION param5=1 (accel)", flush=True)
    m.mav.command_long_send(ts, tc, MAV_CMD_PREFLIGHT_CALIBRATION, 0,
                            1, 0, 0, 0, 0, 0, 0)

    # ---- 第三步：一边泵控制台输出，一边等结束标志 ----
    print("-" * 60, flush=True)
    chunks = []
    deadline = time.time() + args.timeout
    last_pump = 0.0
    finished = False

    while time.time() < deadline:
        # 控制台只在收到请求时才回吐缓冲，所以空闲 1.5 s 就补一次空请求
        if time.time() - last_pump > 1.5:
            m.mav.serial_control_send(SERIAL_CONTROL_DEV_SHELL,
                                      FLAG_RESPOND | FLAG_EXCLUSIVE, 0, 0, 0,
                                      b"\x00" * 70)
            last_pump = time.time()

        msg = m.recv_match(blocking=True, timeout=0.3)
        if msg is None:
            continue

        if msg.get_type() == "COMMAND_ACK" and msg.command == MAV_CMD_PREFLIGHT_CALIBRATION:
            print(f"[  ACK] result={msg.result} (0=接受 3=暂拒/正忙)", flush=True)
            if msg.result != 0:
                sys.exit("[失败] 飞控拒绝了标定请求。常见原因：正在解锁、另一个标定在跑。")

        elif msg.get_type() == "SERIAL_CONTROL" and msg.count and msg.data:
            chunk = bytes(msg.data[:msg.count])
            chunks.append(chunk)
            text = chunk.decode("utf-8", "replace")
            sys.stdout.write(text)
            sys.stdout.flush()
            tail = b"".join(chunks[-8:]).decode("utf-8", "replace")
            if any(k in tail for k in DONE_MARKERS):
                finished = True
                break

    print("-" * 60, flush=True)
    print("[结果] " + ("收到结束标志，标定流程已结束" if finished
                       else f"超时 {args.timeout:.0f}s，未见结束标志"), flush=True)
    m.close()


if __name__ == "__main__":
    main()
