#!/usr/bin/env python3
"""ulog_window.py -- 把若干 topic 重采样到统一时间轴，打印窗口内的时序表。

用法:
  python ulog_window.py <file.ulg> --from 0 --to 20 --hz 5
  python ulog_window.py <file.ulg> --events        # 只打印状态切换点
"""
import argparse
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
    roll = np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = np.arcsin(np.clip(2 * (w * y - z * x), -1, 1))
    yaw = np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return np.degrees(roll), np.degrees(pitch), np.degrees(yaw)


def interp_on(data, ts, tb, key, nan_ok=True):
    if data is None or key not in data:
        return np.full(len(ts), np.nan)
    t = (np.asarray(data["timestamp"], dtype=np.float64) - float(tb)) / 1e6
    v = np.asarray(data[key], dtype=float)
    if len(t) < 2:
        return np.full(len(ts), v[0] if len(v) else np.nan)
    return np.interp(ts, t, v)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("file")
    ap.add_argument("--from", dest="t0", type=float, default=0.0)
    ap.add_argument("--to", dest="t1", type=float, default=None)
    ap.add_argument("--hz", type=float, default=4.0)
    ap.add_argument("--events", action="store_true")
    args = ap.parse_args()

    ulog = ULog(args.file)
    tb = ulog.start_timestamp
    t_end = (ulog.last_timestamp - tb) / 1e6

    st = get(ulog, "vehicle_status")
    lp = get(ulog, "vehicle_local_position")
    ld = get(ulog, "vehicle_land_detected")

    if args.events:
        print("=== nav_state / arming 切换 ===")
        for i in range(1, len(st["timestamp"])):
            if st["nav_state"][i] != st["nav_state"][i - 1] or st["arming_state"][i] != st["arming_state"][i - 1]:
                print(f"  t={(float(st['timestamp'][i])-float(tb))/1e6:7.2f}s  nav={int(st['nav_state'][i])}  armed={int(st['arming_state'][i])}  preflight_ok={int(st['pre_flight_checks_pass'][i])}")
        print("=== 起降检测切换 ===")
        for i in range(1, len(ld["timestamp"])):
            if ld["landed"][i] != ld["landed"][i - 1]:
                print(f"  t={(float(ld['timestamp'][i])-float(tb))/1e6:7.2f}s  landed={int(ld['landed'][i])}  maybe={int(ld['maybe_landed'][i])}  at_rest={int(ld['at_rest'][i])}  ground_contact={int(ld['ground_contact'][i])}")
        print(f"  首帧: t={(float(ld['timestamp'][0])-float(tb))/1e6:.2f}s landed={int(ld['landed'][0])}")
        print("=== yaw 重置 ===")
        rc = lp["heading_reset_counter"]
        for i in range(1, len(rc)):
            if rc[i] != rc[i - 1]:
                print(f"  t={(float(lp['timestamp'][i])-float(tb))/1e6:7.2f}s  reset#{int(rc[i])} delta_heading={np.degrees(lp['delta_heading'][i]):.1f}deg")
        print("=== 位置/速度重置 ===")
        for key in ["xy_reset_counter", "vxy_reset_counter", "z_reset_counter", "dist_bottom_reset_counter"]:
            rc = lp[key]
            for i in range(1, len(rc)):
                if rc[i] != rc[i - 1]:
                    print(f"  t={(float(lp['timestamp'][i])-float(tb))/1e6:7.2f}s  {key}={int(rc[i])}")
        return

    t0 = args.t0
    t1 = args.t1 if args.t1 is not None else t_end
    ts = np.arange(t0, t1 + 1e-9, 1.0 / args.hz)

    at = get(ulog, "vehicle_attitude")
    th = get(ulog, "vehicle_thrust_setpoint")
    mo = get(ulog, "actuator_motors")
    it = get(ulog, "estimator_innovation_test_ratios")
    hte = get(ulog, "hover_thrust_estimate")
    mcs = get(ulog, "manual_control_setpoint")
    asp = get(ulog, "vehicle_attitude_setpoint")

    if at is not None:
        r, p, y = q2euler(at)
        roll = interp_on({"timestamp": at["timestamp"], "v": r}, ts, tb, "v")
        pitch = interp_on({"timestamp": at["timestamp"], "v": p}, ts, tb, "v")
        yaw = interp_on({"timestamp": at["timestamp"], "v": y}, ts, tb, "v")
    else:
        roll = pitch = yaw = np.full(len(ts), np.nan)

    cols = [
        ("nav", interp_on(st, ts, tb, "nav_state")),
        ("arm", interp_on(st, ts, tb, "arming_state")),
        ("lnd", interp_on(ld, ts, tb, "landed")),
        ("x", interp_on(lp, ts, tb, "x")),
        ("y", interp_on(lp, ts, tb, "y")),
        ("z", interp_on(lp, ts, tb, "z")),
        ("vz", interp_on(lp, ts, tb, "vz")),
        ("dbv", interp_on(lp, ts, tb, "dist_bottom_valid")),
        ("thr", interp_on(mcs, ts, tb, "throttle")),
        ("roll", roll),
        ("pitch", pitch),
        ("yaw", yaw),
        ("thrZ", interp_on(th, ts, tb, "xyz[2]")),
        ("m1", interp_on(mo, ts, tb, "control[1]")),
        ("hdgR", interp_on(it, ts, tb, "heading")),
        ("magR", interp_on(it, ts, tb, "mag_field[0]")),
    ]

    widths = {"t": 6}
    hdr = f"{'t':>6} " + " ".join(f"{n:>5}" for n, _ in cols)
    print(hdr)
    print("-" * len(hdr))
    for i, t in enumerate(ts):
        row = [f"{t:6.2f}"]
        for n, v in cols:
            val = v[i]
            if n in ("arm", "lnd", "dbv", "nav"):
                row.append(f"{int(round(val)) if np.isfinite(val) else 0:>5d}")
            elif n in ("m0", "m1", "m2", "m3", "hte"):
                row.append(f"{val:5.2f}")
            elif n == "thrZ":
                row.append(f"{val:5.2f}")
            else:
                row.append(f"{val:5.2f}")
        print(" ".join(row))


if __name__ == "__main__":
    sys.exit(main())
