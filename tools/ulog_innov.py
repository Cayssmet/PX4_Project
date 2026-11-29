#!/usr/bin/env python3
"""ulog_innov.py -- 打印窗口内的 EKF 创新比 / 融合状态 / 位置设定值。"""
import argparse
import sys

import numpy as np
from pyulog import ULog


def get(u, name, mid=0):
    for d in u.data_list:
        if d.name == name and d.multi_id == mid:
            return d.data
    return None


def ip(d, ts, tb, key):
    if d is None or key not in d:
        return np.full(len(ts), np.nan)
    return np.interp(ts, (np.asarray(d["timestamp"], dtype=np.float64) - float(tb)) / 1e6, np.asarray(d[key], float))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("file")
    ap.add_argument("--from", dest="t0", type=float, default=0.0)
    ap.add_argument("--to", dest="t1", type=float, default=5.0)
    ap.add_argument("--hz", type=float, default=10.0)
    a = ap.parse_args()

    u = ULog(a.file)
    tb = u.start_timestamp
    ts = np.arange(a.t0, a.t1 + 1e-9, 1.0 / a.hz)

    it = get(u, "estimator_innovation_test_ratios")
    of = get(u, "estimator_aid_src_optical_flow")
    rg = get(u, "estimator_aid_src_rng_hgt")
    mg = get(u, "estimator_aid_src_mag_heading")
    sp = get(u, "vehicle_local_position_setpoint")

    cols = []
    for k in ["vel_pos[0]", "vel_pos[1]", "vel_pos[2]", "pos_horiz[0]", "pos_horiz[1]",
              "flow[0]", "flow[1]", "mag_field[0]", "mag_field[1]", "mag_field[2]",
              "heading", "hagl", "gravity[0]"]:
        cols.append((k.replace("vel_pos", "vpos").replace("pos_horiz", "phor")
                      .replace("mag_field", "mag").replace("[", "").replace("]", ""), ip(it, ts, tb, k)))
    if of is not None:
        cols += [("of_f", ip(of, ts, tb, "fused")),
                 ("of_ix", ip(of, ts, tb, "innovation[0]")),
                 ("of_iy", ip(of, ts, tb, "innovation[1]")),
                 ("of_q", ip(of, ts, tb, "quality"))]
    if rg is not None:
        cols += [("rg_f", ip(rg, ts, tb, "fused")), ("rg_i", ip(rg, ts, tb, "innovation"))]
    if mg is not None:
        cols += [("mg_f", ip(mg, ts, tb, "fused"))]
    if sp is not None:
        cols += [("spx", ip(sp, ts, tb, "x")), ("spy", ip(sp, ts, tb, "y")),
                 ("spvx", ip(sp, ts, tb, "vx")), ("spvy", ip(sp, ts, tb, "vy"))]

    hdr = f"{'t':>6} " + " ".join(f"{n:>6}" for n, _ in cols)
    print(hdr)
    print("-" * len(hdr))
    for i, t in enumerate(ts):
        print(f"{t:6.2f} " + " ".join(f"{c[i]:6.2f}" for _, c in cols))


if __name__ == "__main__":
    sys.exit(main())
