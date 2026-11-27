# -*- coding: utf-8 -*-
"""
health_probe.py —— 飞控"体检"探针：只看健康度，不写任何参数。

输出：
  1) 心跳 / 解锁 / 模式 / 姿态 / 电池
  2) EKF_STATUS_REPORT（compass_variance、flags）—— heading 不稳的直接证据
  3) STATUSTEXT（Preflight Fail 等）
  4) 磁力计原始场强（SCALED_IMU xmag/ymag/zmag）与 IMU 振动相关量
  5) 关键参数（正确处理 INT32-as-float 与 NaN 情况）

用法：
  python -u health_probe.py COM9 [秒数]
注意：先退出 QGroundControl，否则串口被独占。
"""
import sys
import time
import struct
import math

from pymavlink import mavutil

PORT = sys.argv[1] if len(sys.argv) > 1 else "COM9"
SECS = float(sys.argv[2]) if len(sys.argv) > 2 else 6.0

PARAM_TYPES = {
    1: ('uint8', '<B'), 2: ('int8', '<b'), 3: ('uint16', '<H'), 4: ('int16', '<h'),
    5: ('uint32', '<I'), 6: ('int32', '<i'), 7: ('uint64', '<Q'), 8: ('int64', '<q'),
    9: ('float', '<f'), 10: ('double', '<d'),
}


def decode_param(pv, ptype):
    """PX4 把非 float 参数按 float 位模式放在 param_value 里发送。"""
    try:
        if ptype == 9:
            return float(pv)
        if ptype == 10:
            return float(pv)
        raw = struct.unpack('<i', struct.pack('<f', float(pv)))[0] & 0xFFFFFFFF
        name, fmt = PARAM_TYPES.get(ptype, ('float', '<f'))
        if fmt in ('<f', '<d'):
            return float(pv)
        return struct.unpack(fmt, struct.pack('<I', raw))[0]
    except Exception:
        return pv


def pname(raw):
    if isinstance(raw, bytes):
        return raw.split(b'\x00', 1)[0].decode('ascii', 'replace')
    return str(raw).split('\x00', 1)[0]


def main():
    print(f"===== 连接 {PORT} @ 115200 =====")
    m = mavutil.mavserial(PORT, baud=115200, autoreconnect=False)
    m.wait_heartbeat(timeout=10)
    print("  已连接\n")

    def hb():
        m.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_GCS,
                             mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)

    def req(msg_id, us):
        m.mav.command_long_send(m.target_system, m.target_component,
                                mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                                msg_id, us, 0, 0, 0, 0, 0)

    def ids(*names):
        return [getattr(mavutil.mavlink, 'MAVLINK_MSG_ID_' + n) for n in names]

    # 1 kHz-ish 原始数据只为看场强与振动，5 Hz 足够
    for mid in ids('SCALED_IMU', 'HIGHRES_IMU', 'EKF_STATUS_REPORT',
                   'STATUSTEXT', 'ATTITUDE', 'SYS_STATUS', 'EXTENDED_SYS_STATE',
                   'ESTIMATOR_STATUS'):
        req(mid, 200000)

    hbeats, ext, atts, syss = [], [], [], []
    ekf, est = [], []
    texts = {}
    imu, mags = [], []

    t_end = time.time() + SECS
    while time.time() < t_end:
        hb()
        msg = m.recv_match(blocking=True, timeout=0.4)
        if msg is None:
            continue
        t = msg.get_type()
        if t == 'HEARTBEAT':
            hbeats.append(msg)
        elif t == 'EXTENDED_SYS_STATE':
            ext.append(msg)
        elif t == 'ATTITUDE':
            atts.append(msg)
        elif t == 'SYS_STATUS':
            syss.append(msg)
        elif t == 'EKF_STATUS_REPORT':
            ekf.append(msg)
        elif t == 'ESTIMATOR_STATUS':
            est.append(msg)
        elif t == 'STATUSTEXT':
            txt = msg.text if isinstance(msg.text, str) else msg.text.decode('utf-8', 'replace')
            txt = txt.strip()
            if txt:
                texts[txt] = texts.get(txt, 0) + 1
        elif t == 'SCALED_IMU':
            mags.append((msg.xmag, msg.ymag, msg.zmag))
            imu.append((msg.xacc, msg.yacc, msg.zacc))

    print("=" * 78)
    print("1) 心跳 / 解锁 / 模式 / 姿态 / 电池")
    print("=" * 78)
    if hbeats:
        h = hbeats[-1]
        armed = bool(h.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
        print(f"  解锁状态 : {'ARMED' if armed else 'DISARMED'}")
        print(f"  custom_mode = {h.custom_mode}   base_mode = 0x{h.base_mode:02X}")
    if ext:
        e = ext[-1]
        names = {0: 'UNDEFINED', 1: 'ON_GROUND', 2: 'IN_AIR', 3: 'TAKEOFF', 4: 'LANDING'}
        print(f"  landed_state = {e.landed_state} ({names.get(e.landed_state, '?')})")
    if atts:
        a = atts[-1]
        print(f"  姿态 : roll={a.roll*57.2958:+.2f}  pitch={a.pitch*57.2958:+.2f}  yaw={a.yaw*57.2958:+.1f} (deg)")
    if syss:
        s = syss[-1]
        print(f"  电压 : {s.voltage_battery/1000.0:.2f} V   电流 : {getattr(s, 'current_battery', -1)/100.0:.2f} A  剩余 : {s.battery_remaining}%")

    print()
    print("=" * 78)
    print("2) EKF_STATUS_REPORT")
    print("=" * 78)
    if ekf:
        FLAG = {0: 'ATTITUDE', 1: 'HORIZ_VEL', 2: 'VERT_VEL', 3: 'HORIZ_POS_ABS',
                4: 'VERT_POS_ABS', 5: 'TERRAIN_ALT', 6: 'CONST_POS_MODE', 7: 'PRED_HORIZ_POS_ABS',
                8: 'PRED_VERT_POS_ABS', 9: 'PRED_HORIZ_VEL', 10: 'PRED_VERT_VEL', 11: 'GPS',
                12: 'OPT_FLOW', 13: 'MAG', 14: 'ABSOLUTE_HORIZ_POS', 15: 'ABSOLUTE_VERT_POS'}
        for e in ekf[-3:]:
            fl = [n for b, n in FLAG.items() if e.flags & (1 << b)]
            print(f"  flags=0x{e.flags:04X} [{' '.join(fl)}]")
            print(f"    velocity_variance    = {e.velocity_variance:.6f}")
            print(f"    pos_horiz_variance   = {e.pos_horiz_variance:.6f}")
            print(f"    pos_vert_variance    = {e.pos_vert_variance:.6f}")
            print(f"    compass_variance     = {e.compass_variance:.6f}   <-- 航向方差")
            print(f"    terrain_alt_variance = {e.terrain_alt_variance:.6f}")
    else:
        print("  （没收到 EKF_STATUS_REPORT）")

    if est:
        e = est[-1]
        for f in ('hdg_test_ratio', 'vel_test_ratio', 'pos_test_ratio', 'hgt_test_ratio',
                  'mag_test_ratio', 'tas_test_ratio', 'hagl_test_ratio',
                  'mag_field_distortion_warnings', 'mag_field_distortion_warning',
                  'filter_fault_flags'):
            if hasattr(e, f):
                print(f"  {f:<34} = {getattr(e, f)}")

    print()
    print("=" * 78)
    print("3) STATUSTEXT")
    print("=" * 78)
    if texts:
        for txt, c in sorted(texts.items(), key=lambda kv: -kv[1]):
            print(f"  x{c:<3} [{txt}]")
    else:
        print("  （没有主动消息）")

    print()
    print("=" * 78)
    print("4) 磁力计原始场强 / 加速度")
    print("=" * 78)
    if mags:
        xs = [a for a, b, c in mags]
        ys = [b for a, b, c in mags]
        zs = [c for a, b, c in mags]
        norms = [math.sqrt(a*a + b*b + c*c) for a, b, c in mags]
        print(f"  样本 {len(mags)} 个")
        print(f"  mag x {min(xs):+7.1f}..{max(xs):+7.1f}   y {min(ys):+7.1f}..{max(ys):+7.1f}   z {min(zs):+7.1f}..{max(zs):+7.1f} (mGauss)")
        print(f"  场强 |B| {min(norms):.1f}..{max(norms):.1f} mGauss   均值 {sum(norms)/len(norms):.1f}")
        print("  （地磁水平分量约 300-500 mGauss；若 |B| 偏离 ±30% 或抖动大，说明有硬磁/软磁干扰）")
    if imu:
        axs = [abs(a) for a, b, c in imu]
        print(f"  accel |x| max {max(axs):.2f} m/s^2（静置应 <1）")

    print()
    print("=" * 78)
    print("5) 关键参数")
    print("=" * 78)
    m.param_fetch_all()
    deadline = time.time() + 25.0
    last_new = time.time()
    while time.time() < deadline:
        msg = m.recv_match(type='PARAM_VALUE', blocking=True, timeout=1.0)
        if msg is None:
            if time.time() - last_new > 3.0:
                break
            continue
        m.params[pname(msg.param_id)] = (msg.param_value, msg.param_type)
        last_new = time.time()

    WANT = ['CAL_MAG0_ROT', 'CAL_MAG0_ID', 'CAL_MAG0_PRIO', 'CAL_ACC0_ROT', 'CAL_GYRO0_ROT',
            'SENS_BOARD_ROT', 'SENS_BOARD_X_OFF', 'SENS_BOARD_Y_OFF', 'SENS_BOARD_Z_OFF',
            'EKF2_MAG_TYPE', 'EKF2_MAG_DECL', 'EKF2_MAG_ACCLIM',
            'COM_ARM_MAG_ANG', 'COM_ARM_MAG_STR', 'COM_ARM_WO_GPS',
            'IMU_GYRO_CUTOFF', 'IMU_GYRO_NF0_FRQ', 'IMU_GYRO_NF0_BW',
            'IMU_GYRO_NF1_FRQ', 'IMU_GYRO_NF1_BW', 'IMU_GYRO_DNF_EN', 'IMU_GYRO_FFT_EN',
            'IMU_GYRO_FFT_SNR', 'IMU_ACCEL_CUTOFF',
            'MPC_THR_HOVER', 'MPC_USE_HTE', 'MPC_XY_VEL_P_ACC',
            'MC_ROLL_P', 'MC_PITCH_P', 'MC_ROLLRATE_MAX', 'MC_PITCHRATE_MAX',
            'MC_YAWRATE_MAX', 'MC_YAW_P', 'MC_ROLLRATE_P', 'MC_ROLLRATE_I', 'MC_ROLLRATE_D',
            'MC_PITCHRATE_P', 'MC_PITCHRATE_I', 'MC_PITCHRATE_D',
            'MC_YAWRATE_P', 'MC_YAWRATE_I', 'MC_YAWRATE_D',
            'MPC_Z_VEL_MAX_UP', 'MPC_Z_VEL_MAX_DN', 'MPC_TKO_SPEED', 'MPC_LAND_SPEED',
            'MAV_PROTO_VER', 'MAV_1_CONFIG', 'SER_TEL2_BAUD', 'MAV_2_CONFIG']
    for k in WANT:
        if k in m.params:
            v, t = m.params[k]
            print(f"  {k:<28} = {decode_param(v, t)}")
        else:
            print(f"  {k:<28} = <不存在>")

    m.close()


if __name__ == '__main__':
    main()
