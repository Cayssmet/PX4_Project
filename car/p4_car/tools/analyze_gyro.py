#!/usr/bin/env python
"""
分析陀螺仪零漂测试数据。

用法：
    python tools\\analyze_gyro.py logs\\gyro.csv

数据格式（selftest_gyro_monitor 输出）：
    t_ms, 零偏°/s, 角速度°/s, 累积航向°

输出：
    - 采样统计（时长/帧数/丢帧）
    - 角速度均值、标准差、最大绝对值
    - 累积漂移、漂移率
    - 线性拟合斜率（最准的漂移率）
    - 结论
"""

import argparse
import sys


def load(path):
    """读取 CSV，只保留「时间戳递增」的测试段。

    板子测试结束后会继续输出「刻度自检」行，时间字段固定写 0，
    这些行不属于零漂测试，必须剔除，否则时长会变成负数、标准差被拉大。
    遇到时间戳回退就停止读取（后面都是别的段）。
    """
    rows = []
    last_t = None
    with open(path, "r", encoding="utf-8", errors="replace") as f:
        for line in f:
            parts = line.strip().split(",")
            if len(parts) < 4:
                continue
            try:
                t_ms = float(parts[0])
                bias = float(parts[1])
                rate = float(parts[2])
                yaw = float(parts[3])
            except ValueError:
                continue          # 跳过日志行/表头
            if last_t is not None and t_ms <= last_t:
                break             # 时间回退 = 进入了刻度自检段或新一轮，测试段到此为止
            last_t = t_ms
            rows.append((t_ms, bias, rate, yaw))
    return rows


def drop_spikes(rows, thresh=2.0):
    """剔除碰撞/晃动造成的尖峰（|角速度| 超过 thresh °/s 的样本）。

    静止时零漂测试的角速度应在 ±0.5 °/s 以内。超过的几乎都是有人碰车，
    积分进去会把航向拉歪，所以不能算进漂移。返回 (保留的行, 剔除的行数)。
    """
    kept = [r for r in rows if abs(r[2]) <= thresh]
    return kept, len(rows) - len(kept)


def linear_fit(xs, ys):
    """最小二乘拟合 y = a*x + b，返回 (a, b)"""
    n = len(xs)
    if n < 2:
        return 0.0, 0.0
    sx = sum(xs)
    sy = sum(ys)
    sxx = sum(x * x for x in xs)
    sxy = sum(x * y for x, y in zip(xs, ys))
    den = n * sxx - sx * sx
    if abs(den) < 1e-12:
        return 0.0, sy / n
    a = (n * sxy - sx * sy) / den
    b = (sy - a * sx) / n
    return a, b


def main():
    ap = argparse.ArgumentParser(description="分析 MPU6050 零漂测试数据")
    ap.add_argument("file", help="capture_gyro.bat 抓到的 csv")
    args = ap.parse_args()

    rows = load(args.file)
    if len(rows) < 10:
        sys.exit("有效数据太少（%d 行），检查串口是否抓到数据" % len(rows))

    rows, n_spike = drop_spikes(rows)
    if len(rows) < 10:
        sys.exit("剔除碰撞尖峰后数据太少（%d 行），这段数据不可用，请重测" % len(rows))
    if n_spike:
        print(" 已剔除碰撞/晃动尖峰 %d 行（|角速度| > 2°/s）" % n_spike)

    ts   = [(r[0] - rows[0][0]) / 1000.0 for r in rows]   # 秒
    bias = [r[1] for r in rows]
    rate = [r[2] for r in rows]
    yaw  = [r[3] for r in rows]

    dur = ts[-1]
    n   = len(rows)

    mean_rate = sum(rate) / n
    var_rate  = sum((r - mean_rate) ** 2 for r in rate) / n
    std_rate  = var_rate ** 0.5
    max_rate  = max(abs(r) for r in rate)

    slope, _ = linear_fit(ts, yaw)          # 度/秒
    total_drift = yaw[-1] - yaw[0]
    end_yaw = yaw[-1]

    print("=" * 58)
    print(" MPU6050 零漂测试结果")
    print("=" * 58)
    print(" 时长        : %.1f 秒（%d 帧，理论 %.1f 秒）" % (dur, n, n * 0.1))
    print(" 零偏        : %.4f °/s" % (bias[-1] if bias else 0.0))
    print()
    print(" 角速度均值  : %+.4f °/s" % mean_rate)
    print(" 角速度标准差: %.4f °/s" % std_rate)
    print(" 角速度最大  : %.4f °/s" % max_rate)
    print()
    print(" 累积漂移    : %+.3f 度（终点航向）" % end_yaw)
    print(" 首末变化    : %+.3f 度" % total_drift)
    print(" 平均漂移率  : %+.4f °/s" % (end_yaw / dur if dur > 0 else 0.0))
    print(" 线性拟合斜率: %+.4f °/s   <- 最可靠的漂移率" % slope)
    print()
    print(" 噪声水平    : %.4f °/s（越小越好，正常 0.01~0.1）" % std_rate)
    print("-" * 58)

    # 结论
    # 结论按「60 秒累积漂移的绝对值」分级，文字与数值保持一致
    drift_60 = abs(slope) * 60.0
    if drift_60 < 1.0:
        print(" 结论：合格。60 秒漂移 %.2f 度，单次 90° 转向误差可忽略。" % drift_60)
    elif drift_60 < 5.0:
        print(" 结论：偏大。60 秒漂移 %.2f 度，超过 1 度合格线。" % drift_60)
        print("   建议：重新上电标定（标定时别碰车），再测一次对比。")
    else:
        print(" 结论：不合格。60 秒漂移 %.2f 度，零偏或温漂明显。" % drift_60)
        print("   检查：① 上电标定时车是否在动  ② MPU 是否水平安装")
        print("         ③ I2C 接触是否良好（噪声 > 0.5 °/s 时怀疑接触）")
    if std_rate > 0.5:
        print(" 注意：噪声标准差 %.2f °/s 偏大，多半是接触不良或振动，漂移数据可能不可靠。" % std_rate)
    print("=" * 58)


if __name__ == "__main__":
    main()
