#!/usr/bin/env python3
"""PX4 MAVLink 链路质量评估（不依赖 ROS，直接开串口）。

目的：把「树莓派 ↔ 飞控这条线到底稳不稳」变成可重复的数字，而不是感觉。

测什么
------
1. 每个被点名消息的**实际频率**与请求频率的比值
2. 相邻两帧的**间隔分布**（p50 / p95 / 最大值）—— 最大值最能暴露卡顿
3. **请求→响应延迟**：发出 REQUEST_MESSAGE 到收到该消息的毫秒数
   （这是控制回路真正吃到的延迟，比"频率"更能解释"不跟手"）
4. 下行 / 上行**字节率**，以及占 115200 线路理论带宽（≈11520 B/s）的比例
5. **坏 CRC 数**与**解析器丢弃字节数** —— 出现任何一个都说明线上有噪声
6. 违约判据：实际频率 < 请求的 80%，或最大间隔 > max(3 个周期, 200 ms)

用法
----
    python3 tools/px4_link_quality.py --dev /dev/flight_controller --seconds 60
    python3 tools/px4_link_quality.py --lpn-hz 50 --seconds 60      # 测速率上限
    python3 tools/px4_link_quality.py --baud 230400 --seconds 60    # 换波特率

注意
----
* **必须先停掉抢占串口的东西**（历史上有过两个 MicroXRCEAgent 同时读同一个 tty，
  字节被劈成两半、方向性失效的惨案）。
* 本脚本只读，不发任何控制量。
"""

from __future__ import annotations

import argparse
import os
import statistics
import sys
import time

MSG_NAMES = {
    0: "HEARTBEAT",
    30: "ATTITUDE",
    32: "LOCAL_POSITION_NED",
    77: "COMMAND_ACK",
    230: "ESTIMATOR_STATUS",
    245: "EXTENDED_SYS_STATE",
    253: "STATUSTEXT",
}

LINE_CAPACITY = {115200: 11520.0, 230400: 23040.0, 460800: 46080.0, 921600: 92160.0}


def load_codec(codec_dir: str | None = None):
    here = os.path.dirname(os.path.abspath(__file__))
    candidates = [
        codec_dir,
        os.path.join(here, "..", "src", "flight", "px4_offboard"),
        "/home/ljz/ros2_ws/src/flight/px4_offboard",
    ]
    for c in candidates:
        if c and os.path.isdir(os.path.join(c, "px4_offboard")):
            sys.path.insert(0, os.path.abspath(c))
            break
    from px4_offboard import mavlink_codec  # noqa: E402

    return mavlink_codec


def pct(values, q):
    if not values:
        return float("nan")
    if len(values) == 1:
        return values[0]
    return statistics.quantiles(values, n=100)[min(q, 99) - 1]


def check_port_owners(dev: str):
    """开串口之前先看看有没有别人也在读。

    这条检查是被真实事故逼出来的：树莓派上曾经有两个 MicroXRCEAgent 同时读同一个
    tty，字节被劈成两半，表现为「频率极低 + 坏 CRC 一堆 + 解析出根本不存在的消息 ID」，
    看起来像"线材坏了/波特率不对"，实际是两个读者在抢。
    """
    import subprocess

    problems = []
    try:
        out = subprocess.run(
            ["pgrep", "-a", "-x", "MicroXRCEAgent"], capture_output=True, text=True
        ).stdout.strip()
        if out:
            problems.append("MicroXRCEAgent 正在运行（它会抢同一个串口）：\n    " + out.replace("\n", "\n    "))
    except FileNotFoundError:
        pass

    for path in {dev, os.path.realpath(dev)}:
        try:
            r = subprocess.run(["fuser", "-v", path], capture_output=True, text=True)
        except FileNotFoundError:
            break
        blob = (r.stdout or "") + (r.stderr or "")
        if r.returncode == 0 and ("pid=" in blob or "F...." in blob or "f...." in blob):
            problems.append(f"设备 {path} 已被占用：\n    " + blob.strip().replace("\n", "\n    "))
            break
    return problems


def _run_rtt_only(ser, enc, parser, args) -> int:
    """每 2 秒只发一次 REQUEST_MESSAGE(LOCAL_POSITION_NED)，最多一个未决请求 ⇒ 配对精确。

    为什么要单独一个模式：常频点名下 pending[msgid] 会被下一轮请求覆盖，
    「请求→响应」会配到错误的那一帧，量出来 0.0 ms（伪影）。
    """
    import serial

    period = 2.0
    t0 = time.time()
    next_hb = t0
    next_req = t0
    sent_at = None
    awaiting = False
    rtts: list[float] = []
    misses = 0
    tx_bytes = rx_bytes = 0

    print("RTT 模式：每 2 秒发一次 REQUEST_MESSAGE(32)，量到 LOCAL_POSITION_NED 出现为止")
    print("=" * 78)
    try:
        while True:
            now = time.time()
            if now - t0 >= args.seconds:
                break

            if now >= next_hb:
                f = enc.heartbeat()
                ser.write(f)
                tx_bytes += len(f)
                next_hb += 0.5

            if now >= next_req:
                if awaiting:  # 上一次还没回来
                    misses += 1
                f = enc.request_message(32)
                ser.write(f)
                tx_bytes += len(f)
                sent_at = now
                awaiting = True
                next_req += period

            try:
                data = ser.read(4096)
            except serial.SerialException as e:
                msg = str(e)
                if "returned no data" in msg or "device disconnected" in msg:
                    time.sleep(0.004)
                    continue
                raise
            if not data:
                continue

            rx_bytes += len(data)
            for msgid, _payload, crc_ok in parser.feed(data):
                if crc_ok is False:
                    continue
                if msgid == 32 and awaiting:
                    rtts.append((time.time() - sent_at) * 1000.0)
                    awaiting = False
    finally:
        try:
            ser.close()
        except Exception:  # noqa: BLE001
            pass

    print(f"\n往返延迟样本 {len(rtts)} 个（超时未回 {misses} 次）")
    if rtts:
        srt = sorted(rtts)
        print(
            f"  p50 {pct(srt, 50):.1f} ms   p95 {pct(srt, 95):.1f} ms   "
            f"max {max(srt):.1f} ms   min {min(srt):.1f} ms"
        )
        print(
            f"  上行 {tx_bytes / max(args.seconds, 1):.0f} B/s，"
            f"下行 {rx_bytes / max(args.seconds, 1):.0f} B/s"
        )
        print(
            "\n读法：这是『一个请求字节出到响应字节全回来』的时间，"
            "不含飞控内部处理排队，是控制环里真正吃到的下限。"
        )
        return 0 if (misses == 0 and max(rtts) < 200.0) else 1

    print("❌ 一次都没收到 LOCAL_POSITION_NED")
    return 1


def main() -> int:
    ap = argparse.ArgumentParser(description="PX4 MAVLink 链路质量评估（只读）")
    ap.add_argument("--dev", default="/dev/flight_controller")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--seconds", type=float, default=60.0)
    ap.add_argument("--lpn-hz", type=float, default=25.0, help="LOCAL_POSITION_NED 请求频率，0=不请求")
    ap.add_argument("--att-hz", type=float, default=10.0, help="ATTITUDE 请求频率")
    ap.add_argument("--ess-hz", type=float, default=2.0, help="EXTENDED_SYS_STATE 请求频率")
    ap.add_argument("--est-hz", type=float, default=2.0, help="ESTIMATOR_STATUS 请求频率")
    ap.add_argument("--hb-hz", type=float, default=2.0, help="自身心跳频率")
    ap.add_argument("--codec-dir", default=None, help="px4_offboard 包的父目录（一般不用给）")
    ap.add_argument("--force", action="store_true", help="即使检测到别的进程占用串口也强行跑")
    ap.add_argument(
        "--rtt-only",
        action="store_true",
        help="只测往返延迟：每 2 秒发一次 REQUEST_MESSAGE(32)，量到 LOCAL_POSITION_NED 出现的时间。"
        "（其它模式下的『延迟』列会被周期排队污染，只有这个模式是干净的 RTT）",
    )
    args = ap.parse_args()

    mc = load_codec(args.codec_dir)

    try:
        import serial
    except ImportError:
        print("缺少 pyserial：sudo apt install python3-serial", file=sys.stderr)
        return 2

    req = {}
    for msgid, hz in ((32, args.lpn_hz), (30, args.att_hz), (245, args.ess_hz), (230, args.est_hz)):
        if hz > 0:
            req[msgid] = hz

    owners = check_port_owners(args.dev)
    if owners:
        print("⚠ 开跑前发现串口可能有别的读者：")
        for p in owners:
            print("  " + p)
        if not args.force:
            print("\n两个读者会各拿到一半字节，测出来的数字毫无意义。")
            print("先停掉它（例如：sudo systemctl disable --now micro-xrce-agent），再跑一次。")
            print("确实要强行测：加 --force")
            return 3
        print("（--force：继续，但结果仅供参考）\n")

    print(f"设备 {args.dev} @ {args.baud}，时长 {args.seconds:.0f}s")
    if not args.rtt_only:
        print("点名：" + "，".join(f"{MSG_NAMES.get(m, m)}@{h}Hz" for m, h in req.items()))
    print("=" * 78)

    enc = mc.MavlinkEncoder()
    parser = mc.MavlinkParser()

    try:
        ser = serial.Serial(args.dev, args.baud, timeout=0.02)
    except Exception as e:  # noqa: BLE001
        print(f"打不开串口：{type(e).__name__}: {e}", file=sys.stderr)
        print("多半是别的进程占着（检查 fuser -v /dev/ttyUSB0）", file=sys.stderr)
        return 2

    if args.rtt_only:
        return _run_rtt_only(ser, enc, parser, args)

    arrivals: dict[int, list[float]] = {m: [] for m in req}
    latency: dict[int, list[float]] = {m: [] for m in req}
    others: dict[int, int] = {}
    pending: dict[int, float] = {}
    bad_crc = 0
    rx_bytes = tx_bytes = 0
    backoff_until = 0.0

    t0 = time.time()
    next_hb = t0
    next_due = {m: t0 for m in req}

    try:
        while True:
            now = time.time()
            if now - t0 >= args.seconds:
                break

            # 自身心跳
            if now >= next_hb:
                frame = enc.heartbeat()
                ser.write(frame)
                tx_bytes += len(frame)
                next_hb += 1.0 / args.hb_hz

            # 点名
            for msgid, hz in req.items():
                if now >= next_due[msgid]:
                    frame = enc.request_message(msgid)
                    ser.write(frame)
                    tx_bytes += len(frame)
                    pending[msgid] = now
                    next_due[msgid] += 1.0 / hz
                    if next_due[msgid] < now:  # 落后太多就别补发，避免风暴
                        next_due[msgid] = now + 1.0 / hz

            # 收
            try:
                data = ser.read(4096)
                if data:
                    rx_bytes += len(data)
                    backoff_until = 0.0
                elif now < backoff_until:
                    time.sleep(0.002)
            except serial.SerialException as e:
                msg = str(e)
                if "returned no data" in msg or "device disconnected" in msg:
                    # pyserial 的经典瞬时错误：select 说可读，read 拿到 0 字节
                    backoff_until = now + 0.05
                    continue
                raise
            if not data:
                continue

            for msgid, _payload, crc_ok in parser.feed(data):
                if crc_ok is False:
                    bad_crc += 1
                    continue
                if msgid in req:
                    arrivals[msgid].append(now)
                    sent_at = pending.pop(msgid, None)
                    if sent_at is not None and now - sent_at < 1.0:
                        latency[msgid].append((now - sent_at) * 1000.0)
                else:
                    others[msgid] = others.get(msgid, 0) + 1
    finally:
        try:
            ser.close()
        except Exception:  # noqa: BLE001
            pass

    dur = time.time() - t0
    cap = LINE_CAPACITY.get(args.baud, args.baud / 10.0)

    print(f"\n{'消息':<22}{'实际Hz':>9}{'目标Hz':>9}{'达标':>7}{'间隔p50':>10}{'间隔p95':>10}{'间隔max':>10}{'延迟p95':>9}")
    print("-" * 78)
    verdict_ok = True
    for msgid, hz in req.items():
        times = arrivals[msgid]
        gaps = [ (b - a) * 1000.0 for a, b in zip(times, times[1:]) ]
        got = len(times) / dur if dur > 0 else 0.0
        period_ms = 1000.0 / hz
        allowed_max = max(3 * period_ms, 200.0)
        max_gap = max(gaps) if gaps else float("inf")
        ok = (got >= 0.8 * hz) and (max_gap <= allowed_max)
        verdict_ok = verdict_ok and ok
        lat95 = pct(latency[msgid], 95) if latency[msgid] else float("nan")
        print(
            f"{MSG_NAMES.get(msgid, str(msgid)):<22}"
            f"{got:>9.2f}{hz:>9.1f}{('✅' if ok else '❌'):>7}"
            f"{pct(gaps, 50):>10.1f}{pct(gaps, 95):>10.1f}{max_gap:>10.1f}{lat95:>9.1f}"
        )

    print("-" * 78)
    print(f"下行 {rx_bytes / dur:8.0f} B/s（占线路 {rx_bytes / dur / cap * 100:4.1f}%）")
    print(f"上行 {tx_bytes / dur:8.0f} B/s（占线路 {tx_bytes / dur / cap * 100:4.1f}%）")
    print(f"未被点名的消息：{sum(others.values())} 条 / {len(others)} 种"
          + (f"  → " + "，".join(f"{MSG_NAMES.get(k, k)}×{v}" for k, v in sorted(others.items(), key=lambda kv: -kv[1])[:6]) if others else ""))
    print(f"坏 CRC：{bad_crc}    解析器丢弃字节：{parser.dropped_bytes}")
    if bad_crc or parser.dropped_bytes:
        verdict_ok = False
        print("  ⚠ 出现坏帧/丢字节 ⇒ 线上有噪声或波特率不匹配")

    print("=" * 78)
    print("结论：" + ("✅ 全部达标" if verdict_ok else "❌ 有项目未达标，见上表 ❌ 行"))
    return 0 if verdict_ok else 1


if __name__ == "__main__":
    sys.exit(main())
