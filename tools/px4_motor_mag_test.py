#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
拆桨电机磁干扰量化测试（ACTUATOR_TEST 版）。

背景：这版固件不认 MAV_CMD_DO_MOTOR_TEST(209)，会回 UNSUPPORTED(3)。
但 commander 里 handleCommandActuatorTest 是支持的（Commander.cpp:1596）：

    - 必须未解锁、且安全开关已解除
    - COM_MOT_TEST_EN 必须为 1
    - param1 = 输出值 0..1（归一化推力）
    - param2 = 超时秒数，**上限 3 秒**（超过一律截断成 3 秒）
    - param5 = MAVLink 执行器功能号，1..N 对应电机 1..N
    - param2 传 0 表示释放控制

因为单条命令最多只能维持 3 秒，所以要在测试期间每 2 秒重发一次。

判读标准：
    mag_ratio（EKF 的磁场创新比，门限 1.0）
      全部 < 1.0      -> 罗盘可用
      30% 就 >= 1.0   -> 悬停推力下罗盘必然失效
      只有 60% >= 1.0 -> 处在边缘
"""
import argparse
import math
import sys
import time

from pymavlink import mavutil

MAV_CMD_ACTUATOR_TEST = 310
MAV_CMD_SET_MESSAGE_INTERVAL = 511
MSG_SCALED_IMU = 26


def read_param(conn, ts, tc, name, timeout=5.0):
    conn.mav.param_request_read_send(ts, tc, name.encode(), -1)
    t0 = time.time()
    while time.time() - t0 < timeout:
        msg = conn.recv_match(type="PARAM_VALUE", blocking=True, timeout=0.5)
        if msg is None:
            continue
        pname = msg.param_id
        if isinstance(pname, bytes):
            pname = pname.decode("utf-8", "ignore")
        if pname.rstrip("\x00") == name:
            return msg.param_value, msg.param_type
    return None, None


def set_param(conn, ts, tc, name, value, timeout=5.0):
    """写参数，param_type 必须与飞控一致（INT32 用 6），否则回读不到确认。"""
    cur, ptype = read_param(conn, ts, tc, name)
    if cur is not None and abs(float(cur) - float(value)) < 1e-6:
        return cur
    conn.mav.param_set_send(ts, tc, name.encode(), float(value), ptype or 9)
    t0 = time.time()
    while time.time() - t0 < timeout:
        msg = conn.recv_match(type="PARAM_VALUE", blocking=True, timeout=0.5)
        if msg is None:
            continue
        pname = msg.param_id
        if isinstance(pname, bytes):
            pname = pname.decode("utf-8", "ignore")
        if pname.rstrip("\x00") == name:
            return msg.param_value
    return None


class Sampler:
    def __init__(self, conn):
        self.conn = conn
        self.mag = []
        self.mag_ratio = []
        self.accel = []

    def sample_for(self, seconds):
        t0 = time.time()
        while time.time() - t0 < seconds:
            msg = self.conn.recv_match(blocking=True, timeout=0.1)
            if msg is None:
                continue
            t = msg.get_type()
            if t == "SCALED_IMU":
                x, y, z = msg.xmag, msg.ymag, msg.zmag
                if x or y or z:
                    self.mag.append(math.sqrt(x * x + y * y + z * z) / 1000.0)
            elif t == "ESTIMATOR_STATUS":
                self.mag_ratio.append(msg.mag_ratio)
            elif t == "HIGHRES_IMU":
                ax, ay, az = msg.xacc, msg.yacc, msg.zacc
                if ax == ax and az == az:
                    self.accel.append(math.sqrt(ax * ax + ay * ay + az * az))

    def stats(self):
        if not self.mag:
            return None
        ratios = [r for r in self.mag_ratio if r == r]
        return (min(self.mag), sum(self.mag) / len(self.mag), max(self.mag),
                max(ratios) if ratios else float("nan"), len(self.mag))

    def accel_std(self):
        """加速度模长的标准差：电机一转这个值会明显变大，可以用来确认电机真的转了。"""
        if len(self.accel) < 5:
            return float("nan")
        m = sum(self.accel) / len(self.accel)
        var = sum((a - m) ** 2 for a in self.accel) / len(self.accel)
        return math.sqrt(var)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("port", nargs="?", default="COM9")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--levels", default="30,60")
    ap.add_argument("--seconds", type=float, default=8.0)
    ap.add_argument("--motors", default="1,2,3,4")
    ap.add_argument("--together", action="store_true",
                    help="四个电机同时转（更像真实悬停的电流）")
    args = ap.parse_args()

    conn = mavutil.mavlink_connection(args.port, baud=args.baud)
    hb = conn.wait_heartbeat(timeout=20)
    if hb is None:
        print("FAIL: 收不到心跳")
        return 1
    ts, tc = hb.get_srcSystem(), hb.get_srcComponent()
    base_mode = hb.base_mode
    if base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED:
        print("ABORT: 已解锁，拒绝测试")
        return 2
    print("connected, 未解锁", flush=True)

    # 让 SCALED_IMU 以 20 Hz 上报（Onboard 模式默认不含这条流）
    conn.mav.command_long_send(ts, tc, MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                               MSG_SCALED_IMU, 50000, 0, 0, 0, 0, 0)
    time.sleep(2)

    # ACTUATOR_TEST 要求 COM_MOT_TEST_EN == 1，否则 commander 直接 DENIED(2)
    en = set_param(conn, ts, tc, "COM_MOT_TEST_EN", 1.0)
    print("COM_MOT_TEST_EN -> %s" % en, flush=True)

    # 先用一条"释放控制"的命令验证是否被接受（DENIED=2 说明开关/安全条件不满足）
    conn.mav.command_long_send(ts, tc, MAV_CMD_ACTUATOR_TEST, 0, 0, 0, 0, 0, 1, 0, 0)
    t0 = time.time()
    result = None
    while time.time() - t0 < 5:
        ack = conn.recv_match(type="COMMAND_ACK", blocking=True, timeout=0.5)
        if ack and ack.command == MAV_CMD_ACTUATOR_TEST:
            result = ack.result
            break
    print("ACTUATOR_TEST 预检 ACK result=%s" % result, flush=True)
    if result != 0:
        print("ABORT: 执行器测试被拒（0=接受 2=拒绝 3=不支持），请检查 COM_MOT_TEST_EN / 安全开关")
        return 4

    sampler = Sampler(conn)
    sampler.sample_for(5)
    base = sampler.stats()
    base_std = sampler.accel_std()
    print("\n== 基线（电机不转，5 s）==", flush=True)
    print("|B| min/mean/max = %.3f / %.3f / %.3f G, mag_ratio max = %.2f, n=%d, 振动std=%.3f"
          % (base + (base_std,)), flush=True)

    motors = [int(x) for x in args.motors.split(",")]
    results = []

    def run_group(group, level):
        """保持一组电机以给定百分比转 args.seconds 秒；--together 时四个同时转。"""
        sampler.mag.clear()
        sampler.mag_ratio.clear()
        sampler.accel.clear()
        t_end = time.time() + args.seconds
        while time.time() < t_end:
            for motor in group:
                # 单条最长 3 秒，每 2 秒续一次
                conn.mav.command_long_send(ts, tc, MAV_CMD_ACTUATOR_TEST, 0,
                                           level / 100.0, 2.5, 0, 0, float(motor), 0, 0)
            sampler.sample_for(min(2.0, max(0.0, t_end - time.time())))
        for motor in group:      # 释放控制
            conn.mav.command_long_send(ts, tc, MAV_CMD_ACTUATOR_TEST, 0,
                                       0, 0, 0, 0, float(motor), 0, 0)
        time.sleep(1.2)
        return sampler.stats(), sampler.accel_std()

    for level in [float(x) for x in args.levels.split(",")]:
        for motor in motors:
            tag = "ALL" if args.together else ("M%d" % motor)
            group = motors if args.together else [motor]
            print("\n>> %s @ %d%% 转 %ds ..." % (tag, level, args.seconds), flush=True)
            st, std = run_group(group, level)
            if st is None:
                print("   采样为空", flush=True)
                continue
            results.append((tag, level, st, std))
            print("   |B| min/mean/max = %.3f / %.3f / %.3f G, mag_ratio max = %.2f, 振动std=%.3f"
                  % (st[0], st[1], st[2], st[3], std), flush=True)

    print("\n================ 汇总 ================", flush=True)
    print("工况          |B|均值(G)  |B|极差(G)  mag_max   振动std", flush=True)
    print("基线          %7.3f    %7.3f    %.2f     %.3f"
          % (base[1], base[2] - base[0], base[3], base_std), flush=True)
    for tag, level, st, std in results:
        print("%-4s @ %3d%%   %7.3f    %7.3f    %.2f     %.3f"
              % (tag, level, st[1], st[2] - st[0], st[3], std), flush=True)

    worst = max([r[2][3] for r in results if r[2][3] == r[2][3]] or [0.0])
    print("\n最差 mag_ratio = %.2f" % worst, flush=True)
    if worst < 1.0:
        print("判读：测试推力下没让罗盘失效 -> 罗盘有救", flush=True)
    else:
        print("判读：测试推力下 mag_ratio 已超门限 -> 悬停时必然失效", flush=True)
    # 恢复默认，避免把机器留在"允许电机测试"状态
    print("COM_MOT_TEST_EN -> %s" % set_param(conn, ts, tc, "COM_MOT_TEST_EN", 0.0), flush=True)
    conn.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
