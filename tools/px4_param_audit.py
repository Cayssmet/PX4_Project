#!/usr/bin/env python3
"""PX4 全参数审计（针对本机：MicoAir H743 / 4001 Quad X / 室内光流定位 / 无 GPS）。

用法：
    python px4_param_audit.py COM9 [--dump out.txt]

做三件事：
  1. 从飞控拉取全部参数并存盘
  2. 按"炸机风险"规则表逐项核对，分 致命 / 警告 / 提示 三级
  3. 打印关键参数一览

退出码：0 无致命，2 有致命，3 连不上。
"""
import struct
import sys
import time

from pymavlink import mavutil

# (参数名, 规则, 值, 级别, 说明)
# 规则: eq / ne / le / ge / in / notin
RULES = [
    # ---------- 解锁条件 ----------
    ("COM_ARM_WO_GPS", "eq", 1, "致命", "无 GPS 必须允许解锁，否则永远解不开"),
    ("COM_ARM_CHK_ESCS", "eq", 0, "致命", "没有 ESC 遥测时开启会导致无法解锁"),
    ("COM_ARM_MAG_STR", "in", (0, 2), "提示",
     "0=严格 1=关闭检查 2=仅警告；当前为 2，磁场干扰只报警不阻止解锁"),
    ("CBRK_IO_SAFETY", "eq", 22027, "提示",
     "22027 = 安全开关已旁路，解锁不需要按安全按钮（比赛常用配置）"),
    ("COM_MOT_TEST_EN", "eq", 0, "致命", "装桨后必须为 0"),
    ("COM_ARM_AUTH_REQ", "eq", 0, "提示", "1 需要外部授权才能解锁"),

    # ---------- 失控保护 ----------
    ("NAV_RCL_ACT", "in", (1, 2, 3), "致命",
     "遥控失联动作：1=Hold 2=Return 3=Land 5=Terminate 6=Disarm；5/6 会直接砸下来"),
    ("COM_RC_LOSS_T", "le", 5.0, "警告", "遥控失联判定时间，太长则在失控期间无人可救"),
    ("RC_MAP_KILL_SW", "ge", 1, "警告",
     "必须映射一个 Kill 开关；为 -1 时空中出事只能等落地"),
    ("COM_DISARM_LAND", "le", 0, "致命",
     "落地后自动上锁秒数。-1/0=禁用；设为正数时若空中误判落地会直接停桨"),
    ("COM_DISARM_PRFLT", "le", 30, "提示", "解锁后不起飞自动上锁时间"),
    ("COM_LOW_BAT_ACT", "in", (0, 1), "警告",
     "低电动作：0=警告 1=... 2=Land 3=Return；本机电流/容量不可信，别让它自动动作"),
    ("COM_FAIL_ACT_T", "ge", 3, "提示", "数据链失联判定时间"),

    # ---------- 机型 / 几何 ----------
    ("SYS_AUTOSTART", "eq", 4001, "致命", "机型必须是 4001 Quad X"),
    ("CA_AIRFRAME", "eq", 0, "致命", "混控框架必须是 0=Multirotor"),
    ("SENS_BOARD_ROT", "eq", 0, "致命", "飞控安装方向，改错必然炸机"),
    ("SENS_BOARD_X_OFF", "le", 0.8, "提示", "水平校准残差（度）"),
    ("SENS_BOARD_Y_OFF", "le", 0.8, "提示", "水平校准残差（度）"),

    # ---------- EKF / 传感器 ----------
    ("EKF2_HGT_REF", "eq", 2, "致命", "高度参考 2=测距；改了会影响高度"),
    ("EKF2_RNG_CTRL", "in", (1, 2), "致命", "测距必须启用，否则室内没有高度"),
    ("EKF2_OF_CTRL", "eq", 1, "致命", "光流必须启用，否则室内没有水平位置"),
    ("EKF2_MAG_TYPE", "in", (0, 1, 2, 3, 4), "提示",
     "0=自动 1=磁航向 5=None；5 会导致航向只靠陀螺积分"),
    ("EKF2_MAG_CHECK", "eq", 1, "提示", "磁力计一致性检查"),
    ("EKF2_EV_CTRL", "eq", 1, "提示", "0=不用外部视觉；1=水平位置；9=水平位置+航向"),

    # ---------- 限幅（室内 4.8×4.0 m，层高 2.5 m） ----------
    ("MPC_XY_VEL_MAX", "le", 2.5, "致命",
     "水平最大速度；室内 4.8×4 m 场地上 6 m/s 来不及刹车"),
    ("MPC_Z_VEL_MAX_UP", "le", 1.0, "警告", "最大上升速度"),
    ("MPC_Z_VEL_MAX_DN", "le", 1.0, "警告", "最大下降速度"),
    ("MPC_TKO_SPEED", "le", 1.0, "警告", "起飞爬升速度；1.5 m/s 在 2.5 m 层高里 1.7 秒到顶"),
    ("MPC_LAND_SPEED", "le", 0.8, "提示", "降落速度"),
    ("MPC_TILTMAX_AIR", "le", 35, "警告",
     "空中最大倾角；45° 对应水平加速度约 9.8 m/s²，室内过大"),
    ("MPC_TILTMAX_LND", "le", 15, "提示", "地面最大倾角"),
    ("MPC_ACC_HOR", "le", 5, "提示", "水平加速度上限"),

    # ---------- 姿态 / 角速率 ----------
    ("MC_ROLLRATE_MAX", "le", 220, "提示", "最大滚转角速率"),
    ("MC_PITCHRATE_MAX", "le", 220, "提示", "最大俯仰角速率"),
    ("MC_YAWRATE_MAX", "le", 200, "提示", "最大偏航角速率"),
    ("MC_ROLL_P", "ge", 3.0, "警告", "滚转 P 低于 3.0 会明显发软"),
    ("MC_PITCH_P", "ge", 3.0, "警告", "俯仰 P 低于 3.0 会明显发软"),
]

KEY_PARAMS = [
    "MPC_THR_HOVER", "MPC_USE_HTE", "MPC_ALT_MODE", "MPC_TKO_RAMP_T",
    "MPC_XY_VEL_P_ACC", "MPC_XY_VEL_I_ACC", "MPC_XY_VEL_D_ACC", "MPC_XY_P",
    "MPC_Z_VEL_P_ACC", "MPC_Z_VEL_I_ACC", "MPC_Z_P",
    "MC_ROLL_P", "MC_PITCH_P", "MC_YAW_P",
    "MC_ROLLRATE_P", "MC_ROLLRATE_I", "MC_ROLLRATE_D",
    "MC_PITCHRATE_P", "MC_PITCHRATE_I", "MC_PITCHRATE_D",
    "MC_YAWRATE_P", "MC_YAWRATE_I", "MC_YAWRATE_D",
    "EKF2_OF_QMIN", "EKF2_OF_DELAY", "EKF2_RNG_A_VMAX", "EKF2_RNG_A_HMAX",
    "BAT1_N_CELLS", "BAT1_SOURCE", "BAT1_CAPACITY", "BAT_LOW_THR",
    "COM_FLTMODE1", "COM_FLTMODE6", "RC_MAP_FLTMODE", "RC_MAP_KILL_SW",
    "NAV_RCL_ACT", "COM_RC_LOSS_T", "COM_DISARM_LAND",
]


def main():
    port = sys.argv[1] if len(sys.argv) > 1 else "COM9"
    dump_path = None
    if "--dump" in sys.argv:
        dump_path = sys.argv[sys.argv.index("--dump") + 1]

    try:
        conn = mavutil.mavlink_connection(port, baud=115200)
        hb = conn.wait_heartbeat(timeout=15)
    except Exception as e:
        print("连不上 %s: %s %s" % (port, type(e).__name__, e))
        return 3
    if hb is None:
        print("连不上 %s：收不到心跳" % port)
        return 3

    ts, tc = hb.get_srcSystem(), hb.get_srcComponent()
    print("已连接 %s，开始拉取全部参数（约 30-60 秒）...\n" % port)
    conn.mav.param_request_list_send(ts, tc)

    params = {}
    t0 = time.time()
    while time.time() - t0 < 90:
        msg = conn.recv_match(type="PARAM_VALUE", blocking=True, timeout=0.5)
        if msg is None:
            if params and time.time() - t0 > 20:
                break
            continue
        name = msg.param_id
        name = name.decode("utf-8", "ignore") if isinstance(name, bytes) else name
        name = name.rstrip("\x00")
        if msg.param_type == 6:      # INT32 以 float32 位模式传输
            val = struct.unpack("<i", struct.pack("<f", msg.param_value))[0]
        else:
            val = msg.param_value
        params[name] = val
        if len(params) % 200 == 0:
            print("  ... 已收 %d 个参数" % len(params), flush=True)

    print("共收到 %d 个参数\n" % len(params))
    if dump_path:
        with open(dump_path, "w", encoding="utf-8") as f:
            for k in sorted(params):
                f.write("%s\t%r\n" % (k, params[k]))
        print("已存盘：%s\n" % dump_path)

    # ---------- 规则核对 ----------
    fails, warns, infos = [], [], []
    for name, rule, want, level, reason in RULES:
        if name not in params:
            continue
        got = params[name]
        ok = True
        if rule == "eq":
            ok = abs(float(got) - float(want)) < 1e-6
        elif rule == "ne":
            ok = abs(float(got) - float(want)) >= 1e-6
        elif rule == "le":
            ok = float(got) <= float(want)
        elif rule == "ge":
            ok = float(got) >= float(want)
        elif rule == "in":
            ok = got in want
        elif rule == "notin":
            ok = got not in want
        if ok:
            continue
        detail = "%s = %s（期望 %s %s）— %s" % (
            name, got, "∈" if rule == "in" else "", want, reason)
        if level == "致命":
            fails.append(detail)
        elif level == "警告":
            warns.append(detail)
        else:
            infos.append(detail)

    print("================ 审计结果 ================")
    if fails:
        print("\n【致命】%d 项 —— 这些不解决不要起飞：" % len(fails))
        for d in fails:
            print("  ! " + d)
    else:
        print("\n【致命】0 项")
    if warns:
        print("\n【警告】%d 项：" % len(warns))
        for d in warns:
            print("  - " + d)
    else:
        print("\n【警告】0 项")
    if infos:
        print("\n【提示】%d 项：" % len(infos))
        for d in infos:
            print("  . " + d)

    # ---------- 关键参数一览 ----------
    print("\n================ 关键参数 ================")
    for name in KEY_PARAMS:
        if name in params:
            print("  %-20s = %s" % (name, params[name]))

    conn.close()
    return 2 if fails else 0


if __name__ == "__main__":
    sys.exit(main())
