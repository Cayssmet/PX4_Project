#!/usr/bin/env python3
"""
px4_accel_cal.py -- 通过 MAVLink 触发 PX4 加速度计（六面）标定，并实时打印飞控的
STATUSTEXT 提示，不依赖 QGroundControl。

存在理由
--------
QGC 的"标定"页面在这台机器上时不时抢串口/起不来，而 PX4 的加速度计标定本身
完全可以由 MAV_CMD_PREFLIGHT_CALIBRATION(param5=1) 触发。触发之后 PX4 会自己
检测机身姿态（自动识别 6 个面），不需要按键盘回 ack，只需要人把飞机摆好、
每个面停稳几秒。

用法
----
    set PYTHONPATH=D:\\09_PX4\\PX4_Project\\tools\\.pylibs
    python px4_accel_cal.py COM9
    python px4_accel_cal.py COM9 --timeout 300

参数
----
    --timeout  最长等待秒数（默认 240）
    --baud     串口波特率（默认 115200）

★ 标定前置条件
  - 飞机必须上锁（disarmed）
  - 必须拆桨（要翻到倒扣）
  - 人在旁边，按提示翻转机身

★ 飞控会自己报这些提示（本脚本原样转发）
  [cal] calibration started: 2 accel
  [cal] <side> orientation detected
  [cal] <side> side done, rotate to a different side
  [cal] progress <n>
  [cal] calibration done: accel
  side 取值: down(水平正放) / left(左侧立) / right(右侧立) /
             up(倒扣) / front(机头朝下) / back(机尾朝下)
  顺序不限 —— PX4 会接受任意尚未做过的面，只要求每个面都做一次。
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

MAV_CMD_PREFLIGHT_CALIBRATION = 241

DONE_MARKERS = ("calibration done: accel", "calibration failed", "calibration cancelled")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("port", nargs="?", default="COM9")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--timeout", type=float, default=240.0)
    args = ap.parse_args()

    print(f"[连接] {args.port} @ {args.baud} ...", flush=True)
    master = mavutil.mavlink_connection(args.port, baud=args.baud)

    hb = master.wait_heartbeat(timeout=15)
    if hb is None:
        sys.exit("[失败] 没有收到心跳")

    target_system = hb.get_srcSystem()
    target_component = hb.get_srcComponent()
    print(f"[连接] 成功 system={target_system} component={target_component}", flush=True)

    # 确认已上锁，避免在解锁状态下开始标定
    master.mav.request_data_stream_send(target_system, target_component,
                                        mavutil.mavlink.MAV_DATA_STREAM_EXTENDED_STATUS, 4, 1)
    t0 = time.time()
    armed = None
    while time.time() - t0 < 3.0:
        msg = master.recv_match(type="HEARTBEAT", blocking=True, timeout=0.5)
        if msg is not None and msg.get_srcComponent() == 1:
            armed = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
    if armed:
        sys.exit("[中止] 飞控处于解锁状态，拒绝标定。请先上锁。")
    print("[状态] 已上锁，可以开始", flush=True)

    print("[命令] MAV_CMD_PREFLIGHT_CALIBRATION param5=1 (accel)", flush=True)
    master.mav.command_long_send(
        target_system, target_component,
        MAV_CMD_PREFLIGHT_CALIBRATION, 0,
        0, 0, 0, 0, 1, 0, 0,
    )

    start = time.time()
    finished = False
    nmsg = 0
    nstatus = 0
    last_report = 0.0
    while time.time() - start < args.timeout:
        msg = master.recv_match(blocking=True, timeout=1.0)
        if msg is None:
            continue
        nmsg += 1

        mtype = msg.get_type()
        elapsed = time.time() - start

        if elapsed - last_report >= 5.0:
            last_report = elapsed
            print(f"[{elapsed:6.1f}s] (链接存活: 收到 {nmsg} 条报文, 其中 STATUSTEXT {nstatus} 条)", flush=True)

        if mtype == "STATUSTEXT":
            nstatus += 1
            text = msg.text
            if isinstance(text, bytes):
                text = text.decode("utf-8", "replace")
            print(f"[{elapsed:6.1f}s] {text}", flush=True)
            if any(m in text for m in DONE_MARKERS):
                finished = True
                break

        elif mtype == "COMMAND_ACK" and msg.command == MAV_CMD_PREFLIGHT_CALIBRATION:
            print(f"[{elapsed:6.1f}s] COMMAND_ACK result={msg.result}", flush=True)
            if msg.result != 0:
                print("[失败] 飞控拒绝了标定命令", flush=True)
                break

    print("=" * 60, flush=True)
    if finished:
        print("[完成] 标定流程结束，请回读 CAL_ACC* 参数核对", flush=True)
        return 0
    print("[超时] 未收到完成消息，可能仍有面未采集。请看上面的 pending 提示", flush=True)
    return 2


if __name__ == "__main__":
    sys.exit(main())
