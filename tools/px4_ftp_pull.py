#!/usr/bin/env python3
"""px4_ftp_pull.py -- 经 MAVLink FTP 从飞控 SD 卡拉取 .ulg 日志。

用法:
  set PYTHONPATH=D:\\09_PX4\\PX4_Project\\tools\\.pylibs
  python px4_ftp_pull.py COM9 /fs/microsd/log/sess107/log100.ulg D:\\09_PX4\\_logs\\log100.ulg
"""
import argparse
import os
import sys
import time

from pymavlink import mavutil
from pymavlink.mavftp import MAVFTP, FtpError, MAVFTPSettings


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("port")
    ap.add_argument("remote")
    ap.add_argument("local")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--timeout", type=float, default=900.0)
    args = ap.parse_args()

    os.makedirs(os.path.dirname(os.path.abspath(args.local)), exist_ok=True)

    m = mavutil.mavlink_connection(args.port, baud=args.baud, source_system=255)
    print(f"[连接] {args.port} ...", flush=True)
    m.wait_heartbeat(timeout=20)
    print(f"[心跳] system={m.target_system} component={m.target_component}", flush=True)

    settings = MAVFTPSettings([
        ("debug", int, 0),
        ("pkt_loss_tx", int, 0),
        ("pkt_loss_rx", int, 0),
        ("max_backlog", int, 20),
        ("burst_read_size", int, 239),
        ("write_size", int, 80),
        ("write_qsize", int, 5),
        ("idle_detection_time", float, 3.7),
        ("read_retry_time", float, 1.0),
        ("retry_time", float, 0.5),
    ])

    ftp = MAVFTP(m, m.target_system, m.target_component, settings=settings)

    t0 = time.time()
    ret = ftp.cmd_get([args.remote, args.local])
    error_code = getattr(ret, "error_code", None)
    if error_code != FtpError.Success:
        print(f"[打开失败] {ret}", flush=True)
        return 1

    ret = ftp.process_ftp_reply("get", timeout=args.timeout)
    dt = time.time() - t0
    size = os.path.getsize(args.local) if os.path.exists(args.local) else 0
    print(f"[结果] error={getattr(ret, 'error_code', ret)} size={size} 用时={dt:.1f}s 平均={size/max(dt,1e-9)/1024:.1f} KB/s", flush=True)
    return 0 if size > 0 else 1


if __name__ == "__main__":
    sys.exit(main())
