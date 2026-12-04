#!/usr/bin/env python
"""
分析抓到的速度环阶跃数据，算出每一段阶跃的指标。

用法（工程根目录）：

    python tools\\analyze_pid.py logs\\serial_20260101_120000.csv

通道定义（和 pidtune.c 一致）：
    0 t_ms | 1 目标rpm | 2 左rpm | 3 右rpm | 4 左占空比% | 5 右占空比%

对每个「目标转速发生变化」的分段，分别给出左右轮的：
    稳态值 / 峰值 / 超调% / 上升时间(10%->90%) / 调节时间(进入±3%) / 稳态误差

单位：rpm，时间 ms。
"""

import argparse
import sys


def load(path):
    rows = []
    with open(path, "r", encoding="utf-8", errors="replace") as f:
        for line in f:
            parts = line.strip().split(",")
            if len(parts) < 6:
                continue
            try:
                vals = [float(p) for p in parts[:6]]
            except ValueError:
                continue          # 跳过表头 / 日志等非数据行
            rows.append(vals)
    return rows


def split_steps(rows):
    """按目标值变化切成若干段"""
    segs = []
    cur = [rows[0]]
    for r in rows[1:]:
        if r[1] != cur[-1][1]:
            segs.append(cur)
            cur = [r]
        else:
            cur.append(r)
    segs.append(cur)
    return segs


def metrics(seg, col):
    """seg 是同一目标值下的一段时间序列"""
    target = seg[0][1]
    t0 = seg[0][0]
    vals = [r[col] for r in seg]
    ts = [r[0] - t0 for r in seg]

    if len(vals) < 5:
        return None

    # 稳态：取最后 20% 的平均
    tail = vals[int(len(vals) * 0.8):]
    steady = sum(tail) / len(tail)

    # 段太短就没法判断稳态：4 秒的阶跃里如果只抓到最后 0.3 秒，
    # 那 0.3 秒很可能还在缓慢爬升，算出来的"稳态值"是假的。
    duration = ts[-1]
    reliable = duration >= 2000.0

    # 阶跃方向：用"段首值 -> 目标"判断是升还是降。
    # 这一步很关键：向下阶跃（150 -> 80）如果还按"最大值"算超调，
    # 会把段首的 150 当成超调，报出 88% 这种假数据。
    initial = vals[0]
    step_up = target >= initial

    # 超调：升阶跃看最大值，降阶跃看最小值
    peak = max(vals) if step_up else min(vals)
    if target != 0:
        overshoot = (peak - target) / abs(target) * 100.0
        if not step_up:
            overshoot = -overshoot        # 降阶跃低于目标时为正数
    else:
        overshoot = 0.0

    # 上升时间：从段首值走完到目标 90% 的行程
    travel = target - initial
    rise = None
    if abs(travel) > 1e-6:
        for t, v in zip(ts, vals):
            if (v - initial) * travel >= 0.9 * travel * travel:
                rise = t
                break

    # 调节时间：从最后一次「超出 ±3% 目标」之后算起
    band = max(abs(target) * 0.03, 2.0)
    settle = 0
    for i, t in enumerate(ts):
        if abs(vals[i] - target) > band:
            settle = t
    if settle == 0:
        settle = ts[-1]

    return {
        "target": target, "steady": steady, "peak": peak,
        "overshoot": overshoot, "rise_ms": rise, "settle_ms": settle,
        "err": steady - target, "duration": duration, "reliable": reliable,
    }


def fmt(v, unit="", nd=1):
    if v is None:
        return "  --  "
    return ("%." + str(nd) + "f%s") % (v, unit)


def main():
    ap = argparse.ArgumentParser(description="分析速度环阶跃响应")
    ap.add_argument("file", help="capture_serial.py 抓到的 csv")
    args = ap.parse_args()

    rows = load(args.file)
    if not rows:
        sys.exit("没读到数据")

    segs = [s for s in split_steps(rows) if len(s) >= 5]
    print("共 %d 行，%d 个阶跃段，总时长 %.1f s\n"
          % (len(rows), len(segs), (rows[-1][0] - rows[0][0]) / 1000.0))

    header = ("%-6s %-8s | %-8s %-8s %-8s %-8s %-8s %-8s"
              % ("段", "目标", "左稳态", "左超调", "左上升", "左调节", "右稳态", "右超调"))
    print(header)
    print("-" * len(header))

    for i, seg in enumerate(segs):
        ml = metrics(seg, 2)
        mr = metrics(seg, 3)
        if not ml or not mr:
            continue
        print("%-6d %-8s | %-8s %-8s %-8s %-8s %-8s %-8s"
              % (i, fmt(ml["target"]),
                 fmt(ml["steady"]), fmt(ml["overshoot"], "%"),
                 fmt(ml["rise_ms"], "ms", 0), fmt(ml["settle_ms"], "ms", 0),
                 fmt(mr["steady"]), fmt(mr["overshoot"], "%")))

    # 稳态误差单独列出来，方便判断 Ki 够不够
    print("\n稳态误差（稳态值 - 目标）：")
    for i, seg in enumerate(segs):
        ml = metrics(seg, 2)
        mr = metrics(seg, 3)
        if not ml or not mr:
            continue
        note = ""
        if not ml["reliable"]:
            note = "  <-- 该段只有 %.0f ms，还在过渡中，稳态值不可信" % ml["duration"]
        print("  段%-3d 目标 %-6s 左 %+7s  右 %+7s%s"
              % (i, fmt(ml["target"]), fmt(ml["err"]), fmt(mr["err"]), note))


if __name__ == "__main__":
    main()
