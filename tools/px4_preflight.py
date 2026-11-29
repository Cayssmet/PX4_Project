#!/usr/bin/env python3
"""PX4 飞行前检查（地面、装桨、未解锁状态）。

用法：
    python px4_preflight.py COM9

检查项：
  1. 链路（心跳 / 报文速率）
  2. 解锁状态、导航模式
  3. 姿态是否水平（roll / pitch，判据 ±0.6°）
  4. EKF 各创新比（vel / pos_horiz / mag / hagl，门限 1.0）
  5. 磁强 |B| 与拟合参考值的偏差
  6. 光流 / 测距 / 气压传感器是否在发布
  7. RC 通道与当前飞行模式槽位
  8. 电机输出是否为零（装桨后必须确认）
  9. 关键参数与期望值对照

退出码：0 = 全部通过，1 = 有告警，2 = 有致命项，3 = 连不上。
"""
import math
import sys
import time

from pymavlink import mavutil

# 期望值（按当前调参基线）
EXPECT_PARAMS = {
    "COM_FLTMODE1": 1,      # 低档 = Altitude
    "COM_FLTMODE6": 2,      # 高档 = Position
    "RC_MAP_FLTMODE": 5,
    "COM_MOT_TEST_EN": 0,   # 装桨后必须为 0
    "EKF2_HGT_REF": 2,
    "EKF2_RNG_CTRL": 1,
    "EKF2_OF_CTRL": 1,
    "EKF2_EV_CTRL": 1,
    "SYS_AUTOSTART": 4001,
    "MAV_1_CONFIG": 102,
    "MAV_2_CONFIG": 103,
    "SER_TEL2_BAUD": 115200,
}

MODE_NAMES = {
    -1: "未分配", 0: "Manual", 1: "Altitude", 2: "Position", 3: "Mission",
    4: "Hold", 5: "Return", 6: "Acro", 7: "Offboard", 8: "Stabilized",
    10: "Takeoff", 11: "Land", 18: "Land(descend)", 12: "Descend",
}

results = []   # (level, name, ok, detail)  level: OK / WARN / FAIL


def add(level, name, ok, detail=""):
    results.append((level if not ok else "OK", name, ok, detail))


def read_param(conn, ts, tc, name, timeout=4.0):
    conn.mav.param_request_read_send(ts, tc, name.encode(), -1)
    t0 = time.time()
    while time.time() - t0 < timeout:
        msg = conn.recv_match(type="PARAM_VALUE", blocking=True, timeout=0.4)
        if msg is None:
            continue
        pname = msg.param_id
        if isinstance(pname, bytes):
            pname = pname.decode("utf-8", "ignore")
        if pname.rstrip("\x00") == name:
            # INT32 参数经 float32 位模式返回，需要还原
            if msg.param_type == 6:
                import struct
                return struct.unpack("<i", struct.pack("<f", msg.param_value))[0]
            return msg.param_value
    return None


def main():
    port = sys.argv[1] if len(sys.argv) > 1 else "COM9"
    try:
        conn = mavutil.mavlink_connection(port, baud=115200)
        hb = conn.wait_heartbeat(timeout=15)
    except Exception as e:
        print("连不上 %s: %s %s" % (port, type(e).__name__, e))
        print("提示：串口是独占的，QGC / 其它脚本占用时打不开。")
        return 3

    if hb is None:
        print("连不上 %s：收不到心跳" % port)
        return 3

    ts, tc = hb.get_srcSystem(), hb.get_srcComponent()
    print("已连接 %s  sysid=%d compid=%d\n" % (port, ts, tc))

    # 让 SCALED_IMU 上来（拿原始磁强）
    conn.mav.command_long_send(ts, tc, 511, 0, 26, 100000, 0, 0, 0, 0, 0)

    att = []
    est = []
    vs = None
    rc = None
    bat = None
    texts = []
    act = None
    mag_raw = []
    flow_seen = False
    rng_seen = False
    n_msg = 0

    t0 = time.time()
    while time.time() - t0 < 10:
        msg = conn.recv_match(blocking=True, timeout=0.5)
        if msg is None:
            continue
        n_msg += 1
        t = msg.get_type()
        if t == "ATTITUDE":
            att.append((msg.roll, msg.pitch))
        elif t == "ESTIMATOR_STATUS":
            est.append(msg)
        elif t == "HEARTBEAT" and msg.get_srcComponent() == 1:
            vs = msg
        elif t == "RC_CHANNELS":
            rc = msg
        elif t == "BATTERY_STATUS":
            bat = msg
        elif t == "STATUSTEXT":
            s = msg.text
            s = s.decode("utf-8", "ignore") if isinstance(s, bytes) else s
            texts.append(s.rstrip("\x00"))
        elif t == "ACTUATOR_OUTPUT_STATUS":
            act = msg
        elif t == "SCALED_IMU":
            if msg.xmag or msg.ymag or msg.zmag:
                mag_raw.append(math.sqrt(msg.xmag ** 2 + msg.ymag ** 2 + msg.zmag ** 2) / 1000.0)
        elif t == "OPTICAL_FLOW":
            flow_seen = True
        elif t == "DISTANCE_SENSOR":
            rng_seen = True

    print("[-] 链路：%.0f 条报文/10s" % n_msg)
    add("OK", "链路", n_msg > 200, "%.0f 条/10s" % n_msg)

    # --- 解锁状态 ---
    armed = bool(vs.base_mode & 128) if vs else None
    nav = vs.custom_mode if vs else -1
    add("OK", "未解锁", armed is False, "已解锁！" if armed else "Disarmed")
    print("[%s] 解锁状态：%s，导航模式：%s(%s)"
          % ("OK" if armed is False else "WARN", "Armed" if armed else "Disarmed",
             MODE_NAMES.get(nav, "?"), nav))

    # --- 姿态水平 ---
    if att:
        r = math.degrees(sum(a[0] for a in att) / len(att))
        p = math.degrees(sum(a[1] for a in att) / len(att))
        ok = abs(r) < 0.6 and abs(p) < 0.6
        print("[%s] 姿态：roll %+.2f°  pitch %+.2f°  (判据 ±0.6°)" % ("OK" if ok else "WARN", r, p))
        add("WARN", "姿态水平", ok, "roll %+.2f pitch %+.2f" % (r, p))
    else:
        add("FAIL", "姿态水平", False, "收不到 ATTITUDE")

    # --- EKF 创新比 ---
    if est:
        e = est[-1]
        for label, val in (("vel", e.vel_ratio), ("pos_horiz", e.pos_horiz_ratio),
                           ("mag", e.mag_ratio), ("hagl", e.hagl_ratio)):
            if val == val:   # nan 表示该辅助源当前未使用
                ok = val < 1.0
                print("[%s] EKF %-9s ratio = %.2f  (门限 1.0)" % ("OK" if ok else "FAIL", label, val))
                add("FAIL", "EKF " + label, ok, "%.2f" % val)
            else:
                print("[--] EKF %-9s ratio = nan（该源当前未融合）" % label)
    else:
        add("FAIL", "EKF 状态", False, "收不到 ESTIMATOR_STATUS")

    # --- 磁强 ---
    if mag_raw:
        mn, mx = min(mag_raw), max(mag_raw)
        mean = sum(mag_raw) / len(mag_raw)
        print("[--] 磁强 |B|：min %.3f / mean %.3f / max %.3f G  (上海地磁总量约 0.49 G)"
              % (mn, mean, mx))
        # 只提示不阻塞：不同场地环境磁场不同
        ratio = mean / 0.49
        add("WARN" if ratio > 1.6 else "OK", "磁强量级", ratio <= 1.6,
            "|B|=%.3f G，参考值 %.2f 倍" % (mean, ratio))

    # --- 传感器 ---
    # 注意：Onboard 模式的 MAVLink 流表里没有 OPTICAL_FLOW 消息，这里收不到不代表光流坏了。
    # 光流是否存活要用 uORB 确认（脚本外单独跑 listener sensor_optical_flow）。
    print("[--] 测距：%s（MAVLink DISTANCE_SENSOR）" % ("在发布" if rng_seen else "未见"))
    print("[--] 光流：MAVLink 流表无 OPTICAL_FLOW 消息，需用 uORB 确认（不算告警）")
    add("WARN", "测距", rng_seen, "未见 DISTANCE_SENSOR")

    # --- 电池（4S：满 16.8 V，空 14.0 V） ---
    # 65535 (0xFFFF) 是 MAVLink 的“未知”哨兵值，绝不能当成 65.5 V 处理。
    if bat is None:
        add("WARN", "电池", False, "10 s 内未收到 BATTERY_STATUS")
    else:
        mv = bat.voltages[0] if bat.voltages else 0
        if mv == 65535 or mv <= 0 or bat.battery_remaining < 0:
            print("[FAIL] 电池：监视器无读数 (voltage=%d, remaining=%d%%)"
                  " —— 电池未接通/未上电" % (mv, bat.battery_remaining))
            add("FAIL", "电池", False, "电池未接通，无法起飞")
        else:
            volts = mv / 1000.0
            per_cell = volts / 4.0
            print("[%s] 电池：%.2f V = %.2f V/节  (4S：低于 14.4 V 告警)"
                  % ("OK" if per_cell >= 3.6 else "WARN", volts, per_cell))
            add("WARN", "电压", per_cell >= 3.6, "%.2f V/节" % per_cell)

    # --- 电机输出（装桨后必须为零） ---
    if act:
        outs = list(act.actuator)[:4]
        mx_out = max(outs) if outs else 0
        ok = mx_out < 0.02
        print("[%s] 电机输出：%s  (装桨必须为 0)" % ("OK" if ok else "FAIL",
                                                   " ".join("%.2f" % o for o in outs)))
        add("FAIL", "电机输出为零", ok, "%.2f" % mx_out)
    else:
        print("[--] 电机输出：未收到 ACTUATOR_OUTPUT_STATUS（可选）")

    # --- RC 与模式槽位 ---
    if rc:
        ch5 = rc.chan5_raw
        dist = (ch5 - 172) / (1811 - 172)   # 归一化到 0..1 粗估
        slot = 1 if ch5 < 1500 else 6
        print("[--] RC ch5=%d -> 槽 %d = %s" % (ch5, slot, MODE_NAMES.get(1 if slot == 1 else 2, "?")))
        print("[--] RC 各通道：%s" % ", ".join("ch%d=%d" % (i + 1, v) for i, v in
                                              enumerate([rc.chan1_raw, rc.chan2_raw, rc.chan3_raw,
                                                         rc.chan4_raw, rc.chan5_raw, rc.chan6_raw,
                                                         rc.chan7_raw, rc.chan8_raw])))
    else:
        add("WARN", "RC", False, "收不到 RC_CHANNELS")

    # --- 关键参数 ---
    print("\n[-] 关键参数核对：")
    for name, want in EXPECT_PARAMS.items():
        got = read_param(conn, ts, tc, name)
        if got is None:
            print("    %-16s 读取失败" % name)
            add("WARN", "参数 " + name, False, "读取失败")
            continue
        same = (abs(float(got) - float(want)) < 1e-6)
        print("    %-16s = %-10s 期望 %-10s %s"
              % (name, got, want, "OK" if same else "<-- 不一致"))
        if not same:
            add("FAIL" if name == "COM_MOT_TEST_EN" else "WARN", "参数 " + name,
                False, "%s != %s" % (got, want))

    # --- offboard 安全位：COM_RC_OVERRIDE bit1 ---
    # bit0 = 自动模式打杆夺回，bit1 = **offboard 模式打杆夺回**。出厂默认 1（只开 bit0），
    # 也就是说进了 offboard 推摇杆完全没反应 —— 只有拨模式开关有用。
    # 只要树莓派可能发设定点，就必须是 3。这里常读、只在不对时告警。
    rc_ov = read_param(conn, ts, tc, "COM_RC_OVERRIDE")
    if rc_ov is None:
        add("WARN", "COM_RC_OVERRIDE", False, "读取失败")
    else:
        ok = int(rc_ov) & 0b10
        print("    %-16s = %-10s 期望 含 bit1(值 3) %s"
              % ("COM_RC_OVERRIDE", rc_ov, "OK" if ok else "<-- offboard 打杆夺回没开"))
        if not ok:
            add("WARN", "COM_RC_OVERRIDE", False,
                "%s 缺 bit1：offboard 下推摇杆夺不回控制权，试 offboard 前改成 3" % rc_ov)

    # --- STATUSTEXT ---
    if texts:
        print("\n[-] STATUSTEXT：")
        for s in sorted(set(texts)):
            print("    " + s)
    else:
        print("\n[-] STATUSTEXT：0 条（这条 USB 链路经常收不到，不代表没问题）")

    # --- 汇总 ---
    fails = [r for r in results if r[0] == "FAIL"]
    warns = [r for r in results if r[0] == "WARN"]
    print("\n================ 汇总 ================")
    print("通过 %d 项，告警 %d 项，致命 %d 项"
          % (len([r for r in results if r[0] == "OK"]), len(warns), len(fails)))
    for lvl, name, ok, detail in results:
        if lvl != "OK":
            print("  [%s] %s  %s" % (lvl, name, detail))
    if fails:
        print("\n结论：有致命项，不要起飞")
    elif warns:
        print("\n结论：可以起飞，但注意上面的告警")
    else:
        print("\n结论：全部通过，可以起飞")
    conn.close()
    return 2 if fails else (1 if warns else 0)


if __name__ == "__main__":
    sys.exit(main())
