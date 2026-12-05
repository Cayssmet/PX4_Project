# -*- coding: utf-8 -*-
"""MAVLink 编解码自检。

两个「金标准」帧是在真机上用 pymavlink 生成、并已成功被 PX4 接受的字节，
直接用它们比对，比凭结构体规则推断可靠得多。

单独运行（不需要 ROS、不需要 pytest）：
    python3 test/test_mavlink_codec.py
"""

import math
import os
import struct
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

from px4_offboard import mavlink_codec as mc  # noqa: E402

try:  # 本机验收环境有 pymavlink；树莓派上允许跳过逐字节对照，其余测试照跑
    from pymavlink.dialects.v10 import common as _px_common
except Exception:  # noqa: BLE001
    _px_common = None


def _px_command_long(seq, command, p1=0.0, p2=0.0, p3=0.0, p4=0.0):
    """用 pymavlink 2.4.50 生成 COMMAND_LONG 参考帧（v1，sys=255 comp=190）。"""
    mav = _px_common.MAVLink(None, srcSystem=255, srcComponent=190)
    mav.seq = seq
    msg = _px_common.MAVLink_command_long_message(
        target_system=1, target_component=1, command=command, confirmation=0,
        param1=p1, param2=p2, param3=p3, param4=p4,
        param5=0.0, param6=0.0, param7=0.0)
    return msg.pack(mav)

# pymavlink 2.4.50 生成的参考帧（sysid=255 compid=190）
GOLDEN_HEARTBEAT = bytes.fromhex("fe0900ffbe000000000006080004034921")
# COMMAND_LONG(76) v1，seq=1，command=511，p1=32，p2=50000
GOLDEN_CMD_SET_INTERVAL = bytes.fromhex(
    "fe2101ffbe4c"                 # v1 头：len=33, seq=1, sys=255, comp=190, msg=76
    "0000004200504347"             # p1=32.0, p2=50000.0
    + "00000000" * 5               # p3..p7
    + "ff01010100"                 # command=511, target 1/1, confirmation=0
    + "9aa4")                      # CRC
GOLDEN_PARAM_READ = bytes.fromhex(
    "fe1402ffbe14ffff010155585243455f4444535f434647000000"
    "f318")
# ODOMETRY(331) v2，seq=0：
#   time_usec=1700000000123456, x/y/z=1.25/-2.5/0.75,
#   q=(0.5,-0.25,0.125,0)，速度/角速度/协方差全 NaN，
#   frame_id=child_frame_id=20(LOCAL_FRD), reset=0, estimator=2(VISION), quality=100
# 末尾 48 个 0000c07f = 6 个速度/角速度 + 42 个协方差 NaN。
GOLDEN_ODOMETRY = bytes.fromhex(
    "fde9000000ffbe4b0100"
    "40222018240a0600"
    "0000a03f000020c00000403f"
    "0000003f000080be0000003e00000000"
    + "0000c07f" * 48
    + "1414000264d309")


def test_golden_heartbeat():
    enc = mc.MavlinkEncoder(sysid=255, compid=190)
    assert enc.heartbeat() == GOLDEN_HEARTBEAT


def test_golden_command_long():
    enc = mc.MavlinkEncoder(sysid=255, compid=190)
    enc.heartbeat()  # 消耗 seq=0，让下一条的 seq=1
    frame = enc.command_long(mc.MAV_CMD_SET_MESSAGE_INTERVAL, 32.0, 50000.0)
    assert frame == GOLDEN_CMD_SET_INTERVAL


def test_set_message_interval_command_number():
    """244 是消息 ID，不是命令号；命令号必须是 511。"""
    assert mc.MAV_CMD_SET_MESSAGE_INTERVAL == 511
    enc = mc.MavlinkEncoder(sysid=255, compid=190)
    enc.heartbeat()
    assert enc.set_message_interval(32, 50000) == GOLDEN_CMD_SET_INTERVAL


def test_do_set_mode_matches_pymavlink():
    """`DO_SET_MODE(176)` 必须与 pymavlink 逐字节一致。"""
    if _px_common is None:
        print("  SKIP  test_do_set_mode_matches_pymavlink（无 pymavlink）")
        return
    enc = mc.MavlinkEncoder(sysid=255, compid=190)
    frame = enc.do_set_mode(6, 0)
    assert frame == _px_command_long(0, 176, 1.0, 6.0, 0.0)
    assert frame[0] == mc.MAVLINK_STX_V1
    assert frame[5] == mc.MSG_COMMAND_LONG

    frame_land = enc.do_set_mode(4, 6)
    assert frame_land == _px_command_long(1, 176, 1.0, 4.0, 6.0)
    assert frame_land != frame

    mid, payload, ok = mc.MavlinkParser().feed(frame_land)[0]
    assert mid == mc.MSG_COMMAND_LONG and ok is True
    p1, p2, p3, p4 = struct.unpack("<4f", payload[:16])
    command, target_system, target_component, confirmation = \
        struct.unpack("<HBBB", payload[28:33])
    assert (p1, p2, p3, p4) == (1.0, 4.0, 6.0, 0.0)
    assert command == mc.MAV_CMD_DO_SET_MODE == 176
    assert (target_system, target_component, confirmation) == (1, 1, 0)


def test_arm_disarm_matches_pymavlink():
    """`COMPONENT_ARM_DISARM(400)` 解锁/上锁均需逐字节一致。"""
    if _px_common is None:
        print("  SKIP  test_arm_disarm_matches_pymavlink（无 pymavlink）")
        return
    enc = mc.MavlinkEncoder(sysid=255, compid=190)
    arm = enc.arm_disarm(True)
    disarm = enc.arm_disarm(False)
    assert arm == _px_command_long(0, 400, 1.0, 0.0)
    assert disarm == _px_command_long(1, 400, 0.0, 0.0)

    _, arm_payload, _ = mc.MavlinkParser().feed(arm)[0]
    p1, p2 = struct.unpack("<2f", arm_payload[:8])
    command = struct.unpack("<H", arm_payload[28:30])[0]
    assert (p1, p2) == (1.0, 0.0), "p2 必须恒为 0，绝不能有 21196 空中强上锁"
    assert command == mc.MAV_CMD_COMPONENT_ARM_DISARM == 400


def test_arm_disarm_rejects_force_magic_value():
    """★ 安全钉子：`arm_disarm` 只接受 bool，传 21196 必须直接拒绝。"""
    enc = mc.MavlinkEncoder()
    for bad in (21196, 1, 0, "true", None):
        try:
            enc.arm_disarm(bad)
        except TypeError:
            continue
        raise AssertionError(f"arm_disarm({bad!r}) 应抛 TypeError")


def test_set_message_interval_fields():
    enc = mc.MavlinkEncoder()
    mid, payload, ok = mc.MavlinkParser().feed(
        enc.set_message_interval(105, -1))[0]
    assert mid == mc.MSG_COMMAND_LONG and ok is True
    assert len(payload) == 33
    p1, p2 = struct.unpack("<2f", payload[:8])
    command = struct.unpack("<H", payload[28:30])[0]
    assert command == 511
    assert p1 == 105.0 and p2 == -1.0


def test_golden_odometry_v2():
    enc = mc.MavlinkEncoder(sysid=255, compid=190)
    frame = enc.odometry(
        1700000000123456, 1.25, -2.5, 0.75,
        q=(0.5, -0.25, 0.125, 0.0))
    assert frame == GOLDEN_ODOMETRY
    assert frame[0] == mc.MAVLINK_STX_V2
    assert frame[1] == 233          # 载荷 233 字节，末字节 100 无需裁剪
    assert frame[7:10] == struct.pack("<I", mc.MSG_ODOMETRY)[:3]
    assert mc.CRC_EXTRA[mc.MSG_ODOMETRY] == 91


def test_odometry_parser_roundtrip():
    enc = mc.MavlinkEncoder()
    frame = enc.odometry(
        1700000000123456, 1.25, -2.5, 0.75,
        q=(0.5, -0.25, 0.125, 0.0))
    out = mc.MavlinkParser().feed(frame)
    assert len(out) == 1
    mid, payload, ok = out[0]
    assert mid == mc.MSG_ODOMETRY and ok is True
    assert len(payload) == 233
    vals = struct.unpack("<Q55fBBBBb", payload)
    assert vals[0] == 1700000000123456
    assert (vals[1], vals[2], vals[3]) == (1.25, -2.5, 0.75)
    assert vals[4:8] == (0.5, -0.25, 0.125, 0.0)
    # 6 个速度/角速度 + 42 个协方差都是 NaN
    assert all(math.isnan(v) for v in vals[8:56])
    assert vals[56] == mc.MAV_FRAME_LOCAL_FRD
    assert vals[57] == mc.MAV_FRAME_LOCAL_FRD
    assert vals[58] == 0
    assert vals[59] == mc.MAV_ESTIMATOR_TYPE_VISION == 2
    assert vals[60] == 100


def test_pack_v2_trims_trailing_zeros_but_keeps_one_byte():
    enc = mc.MavlinkEncoder()
    frame = enc.pack_v2(mc.MSG_HEARTBEAT, b"\x01\x00\x00")
    assert frame[0] == mc.MAVLINK_STX_V2
    assert frame[1] == 1
    assert frame[10:11] == b"\x01"
    mid, payload, ok = mc.MavlinkParser().feed(frame)[0]
    assert mid == mc.MSG_HEARTBEAT and payload == b"\x01" and ok is True

    all_zero = enc.pack_v2(mc.MSG_HEARTBEAT, b"\x00\x00\x00")
    assert all_zero[1] == 1, "v2 至少要保留 1 字节，不能裁成 0"


def test_golden_param_request_read():
    enc = mc.MavlinkEncoder(sysid=255, compid=190)
    enc.heartbeat()
    enc.heartbeat()
    frame = enc.param_request_read("UXRCE_DDS_CFG")
    assert frame == GOLDEN_PARAM_READ


def test_crc_extra_complete():
    """要用到的消息必须都在 CRC_EXTRA 表里，否则发出去飞控静默丢弃。"""
    need = [mc.MSG_HEARTBEAT, mc.MSG_SET_MODE, mc.MSG_PARAM_REQUEST_READ,
            mc.MSG_PARAM_SET, mc.MSG_ATTITUDE, mc.MSG_LOCAL_POSITION_NED,
            mc.MSG_COMMAND_LONG, mc.MSG_COMMAND_ACK,
            mc.MSG_SET_POSITION_TARGET_LOCAL_NED,
            mc.MSG_VISION_POSITION_ESTIMATE, mc.MSG_ESTIMATOR_STATUS,
            mc.MSG_EXTENDED_SYS_STATE, mc.MSG_STATUSTEXT, mc.MSG_ODOMETRY]
    missing = [m for m in need if m not in mc.CRC_EXTRA]
    assert not missing, f"缺 CRC_EXTRA: {missing}"


def test_parser_roundtrip_v1():
    enc = mc.MavlinkEncoder()
    p = mc.MavlinkParser()
    frame = enc.command_long(mc.MAV_CMD_COMPONENT_ARM_DISARM, 1.0)
    out = p.feed(frame)
    assert len(out) == 1
    msgid, payload, crc_ok = out[0]
    assert msgid == mc.MSG_COMMAND_LONG and crc_ok is True
    assert len(payload) == 33


def test_parser_detects_bad_crc():
    enc = mc.MavlinkEncoder()
    p = mc.MavlinkParser()
    frame = bytearray(enc.heartbeat())
    frame[-1] ^= 0xFF
    out = p.feed(bytes(frame) + enc.heartbeat())
    assert p.bad_crc >= 1
    # 坏帧照样会被解析出结构（crc_ok=False），好帧必须 crc_ok=True
    assert any(ok is True for _, _, ok in out)


def test_parser_v2_header_is_10_bytes():
    """★ 反复踩过的坑：v2 帧头 10 字节，写成 12 会让载荷整体错位 2 字节。"""
    payload = struct.pack("<Iffffff", 1, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0)
    msgid = mc.MSG_LOCAL_POSITION_NED
    extra = mc.CRC_EXTRA[msgid]
    hdr = struct.pack("<BBBBBBBBBB", 0xFD, len(payload), 0, 0, 1, 1, 1,
                      msgid & 0xFF, (msgid >> 8) & 0xFF, (msgid >> 16) & 0xFF)
    crc = mc.crc_calc(hdr[1:] + payload, extra)
    frame = hdr + payload + struct.pack("<H", crc)

    p = mc.MavlinkParser()
    out = p.feed(frame)
    assert len(out) == 1
    mid, pl, ok = out[0]
    assert mid == msgid and ok is True
    d = mc.decode_local_position_ned(pl)
    assert (d["x"], d["y"], d["z"]) == (2.0, 3.0, 4.0)
    assert d["height"] == -4.0        # NED z 向下为正，高度取负


def test_parser_handles_split_stream():
    enc = mc.MavlinkEncoder()
    p = mc.MavlinkParser()
    frames = [enc.heartbeat(), enc.request_message(32), enc.heartbeat()]
    blob = b"".join(frames)
    got = []
    for i in range(0, len(blob), 3):
        got.extend(p.feed(blob[i:i + 3]))
    assert len(got) == 3


def test_parser_resync_after_garbage():
    enc = mc.MavlinkEncoder()
    p = mc.MavlinkParser()
    out = p.feed(b"\x11\x22\x33\x44" + enc.heartbeat())
    assert len(out) == 1 and out[0][2] is True


def test_decode_heartbeat_modes():
    # custom_mode = 4<<16 | 3<<24 = AUTO_LOITER
    cm = (3 << 24) | (4 << 16)
    payload = struct.pack("<IBBBBB", cm, 2, 12, 0x80 | 0x01, 4, 3)
    d = mc.decode_heartbeat(payload)
    assert d["main_mode"] == 4
    assert d["mode_name"] == "AUTO_LOITER"
    assert d["armed"] is True

    cm_offboard = (0 << 24) | (6 << 16)
    d = mc.decode_heartbeat(struct.pack("<IBBBBB", cm_offboard, 2, 12, 0, 4, 3))
    assert d["mode_name"] == "OFFBOARD"
    assert d["armed"] is False


def test_decode_param_value_int32():
    """★ PX4 把整数参数的位模式当 float 传，必须按 param_type 还原。"""
    raw = struct.unpack("<f", struct.pack("<i", 4001))[0]
    payload = struct.pack("<fHH16sB", raw, 997, 12,
                          b"SYS_AUTOSTART".ljust(16, b"\x00"), 6)
    d = mc.decode_param_value(payload)
    assert d["name"] == "SYS_AUTOSTART"
    assert d["value"] == 4001, d
    assert d["param_type_name"] == "i32"


def test_decode_param_value_float_passthrough():
    payload = struct.pack("<fHH16sB", 0.58, 997, 3,
                          b"MPC_THR_HOVER".ljust(16, b"\x00"), 9)
    d = mc.decode_param_value(payload)
    assert abs(d["value"] - 0.58) < 1e-6


def test_decode_extended_sys_state():
    d = mc.decode_extended_sys_state(bytes([0, 1]))
    assert d["landed"] is True and d["airborne"] is False
    d = mc.decode_extended_sys_state(bytes([0, 2]))
    assert d["landed"] is False and d["airborne"] is True


def test_decode_command_ack():
    payload = struct.pack("<HB", 400, 0) + bytes([0xFF]) + struct.pack("<i", 0)
    d = mc.decode_command_ack(payload)
    assert d["command"] == 400 and d["result_name"] == "ACCEPTED"


def test_vision_position_estimate_layout():
    enc = mc.MavlinkEncoder()
    frame = enc.vision_position_estimate(123456789, 1.0, 2.0, -3.0, 0.0, 0.0, 1.57)
    p = mc.MavlinkParser()
    mid, payload, ok = p.feed(frame)[0]
    assert mid == mc.MSG_VISION_POSITION_ESTIMATE and ok is True
    assert len(payload) == 32          # v1 不含协方差
    usec = struct.unpack("<Q", payload[:8])[0]
    assert usec == 123456789


def test_position_target_typemask_values():
    """把掩码的**数值**钉死 —— 这组常量曾整体写错，且编译期/运行期都看不出来。

    权威值来自 MAVLink 公共定义（已用 pymavlink v20.common 对照）：
      X=1 Y=2 Z=4 VX=8 VY=16 VZ=32 AX=64 AY=128 AZ=256
      FORCE_SET=512 YAW=1024 YAW_RATE=2048
    """
    assert (mc.X_IGNORE, mc.Y_IGNORE, mc.Z_IGNORE) == (1, 2, 4)
    assert (mc.VX_IGNORE, mc.VY_IGNORE, mc.VZ_IGNORE) == (8, 16, 32)
    assert (mc.AX_IGNORE, mc.AY_IGNORE, mc.AZ_IGNORE) == (64, 128, 256)
    assert (mc.FORCE_SET, mc.YAW_IGNORE, mc.YAW_RATE_IGNORE) == (512, 1024, 2048)

    # 三轴打包
    assert mc.POS_IGNORE == 0x007
    assert mc.VEL_IGNORE == 0x038
    assert mc.ACC_IGNORE == 0x1C0

    # 「只控速度 + 偏航角速度」：位置忽略、加速度忽略、偏航角忽略，速度三轴都生效
    assert mc.VELOCITY_YAW_RATE_MASK == 0x05C7
    m = mc.VELOCITY_YAW_RATE_MASK
    assert m & mc.VX_IGNORE == 0 and m & mc.VY_IGNORE == 0 and m & mc.VZ_IGNORE == 0, \
        "速度三轴必须全部生效，否则发出去的 vx/vy/vz 会被飞控丢掉"
    assert m & mc.YAW_RATE_IGNORE == 0, "这一路要控 yaw_rate，不能忽略它"
    assert m & mc.X_IGNORE and m & mc.Y_IGNORE and m & mc.Z_IGNORE, "位置三轴必须忽略"
    assert m & mc.AX_IGNORE and m & mc.AY_IGNORE and m & mc.AZ_IGNORE, "加速度三轴必须忽略"
    assert m & mc.FORCE_SET == 0, "FORCE_SET 不能置位（那是把加速度当推力用）"

    # 混合模式：XY 用速度、Z 用位置
    assert mc.VELOCITY_XY_POSITION_Z_MASK == 0x05E3
    h = mc.VELOCITY_XY_POSITION_Z_MASK
    assert h & mc.X_IGNORE and h & mc.Y_IGNORE and not (h & mc.Z_IGNORE)
    assert not (h & mc.VX_IGNORE) and not (h & mc.VY_IGNORE) and h & mc.VZ_IGNORE

    # 只控速度 + 固定 yaw 角：yaw 生效、yaw_rate 忽略
    assert mc.VELOCITY_YAW_MASK == 0x09C7
    assert not (mc.VELOCITY_YAW_MASK & mc.YAW_IGNORE)
    assert mc.VELOCITY_YAW_MASK & mc.YAW_RATE_IGNORE


def test_velocity_xy_position_z_yaw_mask():
    """「XY 速度 + Z 位置 + 固定 yaw 角」掩码必须让 YAW 生效。

    ★ T-002 任务单写的 0x0DE3 = 0x09E3 | YAW_IGNORE，会把固定 yaw 丢掉；
      这里按 MAVLink 位定义钉死正确值，并显式禁止 YAW_IGNORE。
    """
    m = mc.VELOCITY_XY_POSITION_Z_YAW_MASK
    assert m == 0x09E3
    assert m != 0x0DE3, "0x0DE3 多了 YAW_IGNORE，固定航向会被飞控忽略"
    assert m & mc.X_IGNORE and m & mc.Y_IGNORE and not (m & mc.Z_IGNORE)
    assert not (m & mc.VX_IGNORE) and not (m & mc.VY_IGNORE) and m & mc.VZ_IGNORE
    assert m & mc.ACC_IGNORE == mc.ACC_IGNORE
    assert not (m & mc.YAW_IGNORE), "固定 yaw 角必须生效"
    assert m & mc.YAW_RATE_IGNORE
    assert m & mc.FORCE_SET == 0


def test_position_xyz_yaw_mask():
    """原生位置模式掩码：XYZ+YAW 生效，速度/加速度/YAW_RATE/FORCE_SET 严格正确。"""
    m = mc.POSITION_XYZ_YAW_MASK
    assert m == 0x09F8
    assert (m & mc.POS_IGNORE) == 0, "XYZ 位置必须全部生效"
    assert (m & mc.VEL_IGNORE) == mc.VEL_IGNORE, "速度三轴必须忽略"
    assert (m & mc.ACC_IGNORE) == mc.ACC_IGNORE, "加速度三轴必须忽略"
    assert (m & mc.FORCE_SET) == 0, "FORCE_SET 不能置位"
    assert (m & mc.YAW_IGNORE) == 0, "固定 yaw 角必须生效"
    assert m & mc.YAW_RATE_IGNORE

    m2 = mc.POSITION_XYZ_YAW_RATE_MASK
    assert m2 == 0x05F8
    assert (m2 & mc.POS_IGNORE) == 0
    assert (m2 & mc.VEL_IGNORE) == mc.VEL_IGNORE
    assert (m2 & mc.ACC_IGNORE) == mc.ACC_IGNORE
    assert (m2 & mc.FORCE_SET) == 0
    assert m2 & mc.YAW_IGNORE
    assert (m2 & mc.YAW_RATE_IGNORE) == 0

    enc = mc.MavlinkEncoder()
    frame = enc.set_position_target_local_ned(
        2000, x=0.5, y=-0.3, z=-1.2, yaw=1.5707963,
        type_mask=mc.POSITION_XYZ_YAW_MASK)
    mid, payload, ok = mc.MavlinkParser().feed(frame)[0]
    assert mid == mc.MSG_SET_POSITION_TARGET_LOCAL_NED and ok is True
    vals = struct.unpack("<IfffffffffffHBBB", payload)
    assert vals[0] == 2000
    assert abs(vals[1] - 0.5) < 1e-6 and abs(vals[2] - (-0.3)) < 1e-6
    assert abs(vals[3] - (-1.2)) < 1e-6 and abs(vals[10] - 1.5707963) < 1e-5
    assert vals[12] == 0x09F8


def test_timesync_golden_and_roundtrip():
    """TIMESYNC(111) 与 pymavlink 逐字节一致，且兼容 v2 尾部零裁剪解码。"""
    enc = mc.MavlinkEncoder(sysid=255, compid=190)
    frame = enc.timesync(1700000000123456000, 987654321000)
    golden = bytes.fromhex("fe1000ffbe6f00ca853dfe9c971768f3c8f4e50000000d78")
    assert frame == golden
    mid, payload, ok = mc.MavlinkParser().feed(frame)[0]
    assert mid == mc.MSG_TIMESYNC and ok is True
    d = mc.decode_timesync(payload)
    assert d["tc1"] == 1700000000123456000 and d["ts1"] == 987654321000
    # 模拟 v2 尾零裁剪（tc1=0, ts1=1000 -> 仅前 10 字节非零）
    trimmed = struct.pack("<qq", 0, 1000).rstrip(b"\x00")
    d2 = mc.decode_timesync(trimmed)
    assert d2["tc1"] == 0 and d2["ts1"] == 1000


def test_velocity_mask_is_not_the_old_buggy_value():
    """回归钉子：曾经算出来的 29 (0b11101) 是错的，任何再手写位或的写法都要被这条挡住。"""
    old_buggy = (1 << 0) | (1 << 2) | (1 << 3) | (1 << 4)     # 29
    assert old_buggy == 29
    assert mc.VELOCITY_YAW_RATE_MASK != old_buggy
    # 用正确常量反推：位或的结果必须等于 0x05C7
    assert (mc.POS_IGNORE | mc.ACC_IGNORE | mc.YAW_IGNORE) == 0x05C7


def test_set_position_target_layout():
    enc = mc.MavlinkEncoder()
    frame = enc.set_position_target_local_ned(
        1000, vx=0.1, vy=-0.2, vz=-0.5, yaw_rate=0.3,
        type_mask=mc.VELOCITY_YAW_RATE_MASK)
    p = mc.MavlinkParser()
    mid, payload, ok = p.feed(frame)[0]
    assert mid == mc.MSG_SET_POSITION_TARGET_LOCAL_NED and ok is True
    assert len(payload) == 53
    d = struct.unpack("<I11fHBBB", payload)
    assert d[0] == 1000
    assert abs(d[4] - 0.1) < 1e-6 and abs(d[5] + 0.2) < 1e-6 and abs(d[6] + 0.5) < 1e-6
    assert d[12] == 0x05C7
    assert d[15] == mc.MAV_FRAME_LOCAL_NED


def test_request_message_is_a_command():
    """512 不是独立消息，而是 COMMAND_LONG 里的命令号。"""
    enc = mc.MavlinkEncoder()
    p = mc.MavlinkParser()
    mid, payload, ok = p.feed(enc.request_message(32))[0]
    assert mid == mc.MSG_COMMAND_LONG
    command = struct.unpack("<H", payload[28:30])[0]
    assert command == mc.MAV_CMD_REQUEST_MESSAGE
    assert struct.unpack("<f", payload[0:4])[0] == 32.0


def test_unknown_msgid_raises():
    enc = mc.MavlinkEncoder()
    try:
        enc.pack(9999, b"\x00")
    except KeyError:
        return
    raise AssertionError("未知 msgid 应该抛 KeyError，而不是发一个 CRC 错的帧出去")


# ---------------------------------------------------------------------------

if __name__ == "__main__":
    fns = [(k, v) for k, v in sorted(globals().items())
           if k.startswith("test_") and callable(v)]
    fails = 0
    for name, fn in fns:
        try:
            fn()
            print(f"  PASS  {name}")
        except Exception as exc:  # noqa: BLE001
            print(f"  FAIL  {name}: {exc}")
            fails += 1
    print(f"\n{len(fns) - fails}/{len(fns)} 通过")
    sys.exit(1 if fails else 0)
