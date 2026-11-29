#!/usr/bin/env python3
"""ulog_zoom.py -- 任意字段组合的高密度缩放视图。"""
import argparse
import sys

import numpy as np
from pyulog import ULog


def get(u, name, mid=0):
    for d in u.data_list:
        if d.name == name and d.multi_id == mid:
            return d.data
    return None


def q2euler(q):
    pre = "q" if "q[0]" in q else ("q_d" if "q_d[0]" in q else "q_d")
    w, x, y, z = q[f"{pre}[0]"], q[f"{pre}[1]"], q[f"{pre}[2]"], q[f"{pre}[3]"]
    roll = np.degrees(np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)))
    pitch = np.degrees(np.arcsin(np.clip(2 * (w * y - z * x), -1, 1)))
    yaw = np.degrees(np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))
    return roll, pitch, yaw


def ip(d, ts, tb, key):
    if d is None or key not in d:
        return np.full(len(ts), np.nan)
    return np.interp(ts, (np.asarray(d["timestamp"], dtype=np.float64) - float(tb)) / 1e6, np.asarray(d[key], float))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("file")
    ap.add_argument("--from", dest="t0", type=float, default=0.0)
    ap.add_argument("--to", dest="t1", type=float, default=5.5)
    ap.add_argument("--hz", type=float, default=20.0)
    a = ap.parse_args()

    u = ULog(a.file)
    tb = u.start_timestamp
    ts = np.arange(a.t0, a.t1 + 1e-9, 1.0 / a.hz)

    at = get(u, "vehicle_attitude")
    asp = get(u, "vehicle_attitude_setpoint")
    av = get(u, "vehicle_angular_velocity")
    sp = get(u, "vehicle_angular_velocity") or get(u, "vehicle_rates_setpoint")
    rsp = get(u, "vehicle_rates_setpoint")
    lp = get(u, "vehicle_local_position")
    lv = get(u, "vehicle_local_position")
    mo = get(u, "actuator_motors")
    th = get(u, "vehicle_thrust_setpoint")
    tq = get(u, "vehicle_torque_setpoint")

    r, p, y = q2euler(at)
    att = {"timestamp": at["timestamp"], "r": r, "p": p, "y": y}
    rs, ps, ys = q2euler(asp) if asp is not None else (None, None, None)

    cols = [("x", ip(lp, ts, tb, "x")), ("y", ip(lp, ts, tb, "y")), ("z", ip(lp, ts, tb, "z")),
            ("vx", ip(lv, ts, tb, "vx")), ("vy", ip(lv, ts, tb, "vy")), ("vz", ip(lv, ts, tb, "vz")),
            ("rol", ip(att, ts, tb, "r")), ("pit", ip(att, ts, tb, "p")), ("yaw", ip(att, ts, tb, "y"))]
    if asp is not None:
        sa = {"timestamp": asp["timestamp"], "r": rs, "p": ps, "y": ys}
        cols += [("sR", ip(sa, ts, tb, "r")), ("sP", ip(sa, ts, tb, "p")), ("sY", ip(sa, ts, tb, "y"))]
    if av is not None:
        cols += [("gx", ip(av, ts, tb, "xyz[0]")), ("gy", ip(av, ts, tb, "xyz[1]")), ("gz", ip(av, ts, tb, "xyz[2]"))]
    if rsp is not None:
        cols += [("rR", ip(rsp, ts, tb, "xyz[0]")), ("rP", ip(rsp, ts, tb, "xyz[1]")), ("rY", ip(rsp, ts, tb, "xyz[2]"))]
    if tq is not None:
        cols += [("tq0", ip(tq, ts, tb, "xyz[0]")), ("tq1", ip(tq, ts, tb, "xyz[1]")), ("tq2", ip(tq, ts, tb, "xyz[2]"))]
    if th is not None:
        cols += [("thZ", ip(th, ts, tb, "xyz[2]"))]
    if mo is not None:
        for i in range(4):
            cols.append((f"m{i}", ip(mo, ts, tb, f"control[{i}]")))

    hdr = f"{'t':>6} " + " ".join(f"{n:>5}" for n, _ in cols)
    print(hdr)
    print("-" * len(hdr))
    for i, t in enumerate(ts):
        print(f"{t:6.2f} " + " ".join(f"{c[i]:5.2f}" for _, c in cols))


if __name__ == "__main__":
    sys.exit(main())
