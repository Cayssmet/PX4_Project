#!/usr/bin/env python3
"""ulog_pos_quality.py -- 定点质量量化报告（用于调参前后对比）。

用法:
  python ulog_pos_quality.py <file.ulg>                      # 自动找 Position 段
  python ulog_pos_quality.py <file.ulg> --from 44 --to 72    # 指定相对时间段
  python ulog_pos_quality.py <file.ulg> --json               # 单行 JSON，便于批量对比

输出指标（Position 段）:
  半径 mean/max      距该段平均位置的水平距离
  慢漂/快抖          二次趋势（慢漂）与残差（快抖）的峰峰值
  vx/vy std          水平速度抖动
  eph/evh            EKF 自报的位置/速度精度
  航向漂移           该段内 heading 变化
  磁强/光流          飞行中磁强均值、光流融合率与 quality 均值
"""
import argparse
import json
import sys

import numpy as np
from pyulog import ULog


def load(path):
    return ULog(path)


def rel(ulog, name, mid=0):
    for d in ulog.data_list:
        if d.name == name and d.multi_id == mid:
            return d.data
    return None


def tsec(d, tb):
    return (np.asarray(d["timestamp"], dtype=np.float64) - float(tb)) / 1e6


def position_segments(ulog, tb):
    """返回 [(t0, t1), ...]：flag_control_position_enabled 为真的连续区间。"""
    cm = rel(ulog, "vehicle_control_mode")
    if cm is None:
        return []
    t = tsec(cm, tb)
    flag = cm["flag_control_position_enabled"].astype(int)
    segs, start = [], None
    for i in range(len(t)):
        if flag[i] and start is None:
            start = t[i]
        elif not flag[i] and start is not None:
            if t[i] - start > 5.0:
                segs.append((start, t[i]))
            start = None
    if start is not None and t[-1] - start > 5.0:
        segs.append((start, t[-1]))
    return segs


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("file")
    ap.add_argument("--from", dest="t0", type=float, default=None)
    ap.add_argument("--to", dest="t1", type=float, default=None)
    ap.add_argument("--json", action="store_true")
    args = ap.parse_args()

    ulog = load(args.file)
    tb = ulog.start_timestamp
    lp = rel(ulog, "vehicle_local_position")
    if lp is None:
        print("没有 vehicle_local_position", file=sys.stderr)
        return 1
    tl = tsec(lp, tb)

    if args.t0 is not None and args.t1 is not None:
        seg = (args.t0, args.t1)
    else:
        segs = position_segments(ulog, tb)
        # 只保留真正在空中（landed==0）的部分，避免把下降/落地后 yaw 重置算进来
        ld = rel(ulog, "vehicle_land_detected")
        if ld is not None:
            tld = tsec(ld, tb)
            landed = ld["landed"].astype(int)
            segs = [(a, b) for (a, b) in segs
                    if np.sum((tld >= a) & (tld <= b) & (landed == 0)) > 20]
        if not segs:
            print("没有找到 Position 段（flag_control_position_enabled）", file=sys.stderr)
            return 1
        seg = max(segs, key=lambda s: s[1] - s[0])
        if ld is not None:
            m0 = (tld >= seg[0]) & (tld <= seg[1]) & (landed == 0)
            if m0.sum() > 20:
                seg = (float(tld[m0][0]), float(tld[m0][-1]))

    m = (tl >= seg[0]) & (tl <= seg[1])
    if m.sum() < 20:
        print("区间内样本太少", file=sys.stderr)
        return 1

    out = {"file": args.file, "t0": round(float(seg[0]), 2), "t1": round(float(seg[1]), 2),
           "n": int(m.sum())}
    x, y = lp["x"][m], lp["y"][m]
    tt = tl[m]
    r = np.hypot(x - x.mean(), y - y.mean())
    out["radius_mean"] = round(float(r.mean()), 4)
    out["radius_max"] = round(float(r.max()), 4)

    for arr, nm in ((x, "x"), (y, "y")):
        k = np.polyfit(tt - tt.mean(), arr, 2)
        trend = np.polyval(k, tt - tt.mean())
        res = arr - trend
        out[f"{nm}_slow_p2p"] = round(float(np.ptp(trend)), 4)
        out[f"{nm}_fast_p2p"] = round(float(np.ptp(res)), 4)
        out[f"{nm}_fast_std"] = round(float(np.std(res)), 4)

    out["vx_std"] = round(float(np.std(lp["vx"][m])), 4)
    out["vy_std"] = round(float(np.std(lp["vy"][m])), 4)
    out["vx_mean"] = round(float(np.mean(lp["vx"][m])), 4)
    out["vy_mean"] = round(float(np.mean(lp["vy"][m])), 4)
    out["eph_mean"] = round(float(np.mean(lp["eph"][m])), 4)
    out["eph_max"] = round(float(np.max(lp["eph"][m])), 4)
    out["evh_mean"] = round(float(np.mean(lp["evh"][m])), 4)
    out["z_std"] = round(float(np.std(lp["z"][m])), 4)
    hd = np.degrees(lp["heading"][m])
    out["heading_drift"] = round(float(hd[-1] - hd[0]), 2)

    # 磁强 / 光流健康度
    es = rel(ulog, "estimator_status")
    if es is not None:
        te = tsec(es, tb)
        me = (te >= seg[0]) & (te <= seg[1])
        if me.sum() > 3:
            out["mag_strength"] = round(float(np.mean(es["mag_strength_gs"][me])), 4)
            out["mag_incl"] = round(float(np.mean(es["mag_inclination_deg"][me])), 2)
    af = rel(ulog, "estimator_aid_src_optical_flow")
    if af is not None:
        ta = tsec(af, tb)
        ma = (ta >= seg[0]) & (ta <= seg[1])
        if ma.sum() > 3:
            out["flow_fused_pct"] = round(100.0 * float(np.mean(af["fused"][ma])), 1)
            out["flow_test_ratio_max"] = round(float(np.max(af["test_ratio[0]"][ma])), 3)
    so = rel(ulog, "sensor_optical_flow")
    if so is not None:
        tso = tsec(so, tb)
        mso = (tso >= seg[0]) & (tso <= seg[1])
        if mso.sum() > 3:
            out["flow_quality_mean"] = round(float(np.mean(so["quality"][mso])), 1)

    if args.json:
        print(json.dumps(out, ensure_ascii=False))
        return 0

    print(f"[文件] {args.file}")
    print(f"[区间] {out['t0']} .. {out['t1']} s  (n={out['n']})")
    print()
    print(f"  定点半径       mean {out['radius_mean']:.3f} m   max {out['radius_max']:.3f} m")
    print(f"  x  慢漂/快抖   {out['x_slow_p2p']:.3f} / {out['x_fast_p2p']:.3f} m")
    print(f"  y  慢漂/快抖   {out['y_slow_p2p']:.3f} / {out['y_fast_p2p']:.3f} m")
    print(f"  速度抖动       vx std {out['vx_std']:.3f}  vy std {out['vy_std']:.3f} m/s")
    print(f"  速度偏置       vx mean {out['vx_mean']:+.3f}  vy mean {out['vy_mean']:+.3f} m/s")
    print(f"  高度抖动       z std {out['z_std']:.3f} m")
    print(f"  EKF 精度       eph {out['eph_mean']:.3f}/{out['eph_max']:.3f} m  evh {out['evh_mean']:.3f} m/s")
    print(f"  航向漂移       {out['heading_drift']:+.2f} deg")
    if "mag_strength" in out:
        print(f"  飞行中磁强     {out['mag_strength']:.3f} G  倾角 {out['mag_incl']:.1f} deg")
    if "flow_fused_pct" in out:
        print(f"  光流融合       {out['flow_fused_pct']:.0f}%  test_ratio max {out['flow_test_ratio_max']:.3f}"
              + (f"  quality {out['flow_quality_mean']:.0f}" if "flow_quality_mean" in out else ""))
    return 0


if __name__ == "__main__":
    sys.exit(main())
