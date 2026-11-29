#!/usr/bin/env python3
"""ulog_scan.py -- 批量扫描 .ulg，找"Position 模式起飞 / 炸机"的日志。

用法: python ulog_scan.py '<目录>/*.ulg'
      python ulog_scan.py                # 不给参数则扫 logs/ _logs/ 当前目录
"""
import glob
import os
import sys

import numpy as np
from pyulog import ULog


def get(ulog, name, mid=0):
    for d in ulog.data_list:
        if d.name == name and d.multi_id == mid:
            return d.data
    return None


def q2euler(q):
    w, x, y, z = q["q[0]"], q["q[1]"], q["q[2]"], q["q[3]"]
    roll = np.degrees(np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)))
    pitch = np.degrees(np.arcsin(np.clip(2 * (w * y - z * x), -1, 1)))
    return roll, pitch


def main():
    pats = sys.argv[1:]
    if not pats:
        # 不给参数时，扫工作目录下常见的两个日志位置（不再硬编码某台机器的绝对路径）
        pats = ["logs/*.ulg", "_logs/*.ulg", "*.ulg"]
        print("未给路径，按以下模式查找：" + "，".join(pats))
    files = []
    for p in pats:
        files.extend(sorted(glob.glob(p)))
    if not files:
        print("没找到 .ulg，请显式给路径：python3 ulog_scan.py '<目录>/*.ulg'")
        return 1
    for f in files:
        try:
            u = ULog(f)
        except Exception as e:  # noqa: BLE001
            print(f"{f}: 解析失败 {e}")
            continue
        tb = u.start_timestamp
        dur = (u.last_timestamp - tb) / 1e6
        st = get(u, "vehicle_status")
        at = get(u, "vehicle_attitude")
        lp = get(u, "vehicle_local_position")
        print(f"\n=== {os.path.basename(f)}  时长 {dur:.1f}s ===")
        if st is not None:
            navs = [f"{int(v)}@{(st['timestamp'][i]-tb)/1e6:.1f}s"
                    for i, v in enumerate(st["nav_state"]) if i == 0 or v != st["nav_state"][i - 1]]
            arms = [f"{int(v)}@{(st['timestamp'][i]-tb)/1e6:.1f}s"
                    for i, v in enumerate(st["arming_state"]) if i == 0 or v != st["arming_state"][i - 1]]
            print(f"  nav: {' '.join(navs[:8])}")
            print(f"  arm: {' '.join(arms[:8])}")
        if at is not None:
            r, p = q2euler(at)
            print(f"  roll {np.nanmin(r):7.1f}..{np.nanmax(r):7.1f}   pitch {np.nanmin(p):7.1f}..{np.nanmax(p):7.1f}")
            print(f"  末帧 roll={r[-1]:7.1f} pitch={p[-1]:7.1f}")
        if lp is not None:
            print(f"  x {np.nanmin(lp['x']):6.2f}..{np.nanmax(lp['x']):6.2f}  y {np.nanmin(lp['y']):6.2f}..{np.nanmax(lp['y']):6.2f}  z {np.nanmin(lp['z']):6.2f}..{np.nanmax(lp['z']):6.2f}")


if __name__ == "__main__":
    main()
