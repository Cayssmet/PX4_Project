#!/usr/bin/env python3
"""批量写参数并保存到 flash。

用法：python px4_param_set.py COM9 MPC_XY_VEL_MAX=2.0 COM_DISARM_LAND=-1 ...

★ 两个必须知道的坑（都踩过）：
  ① **PX4 按 float 的位模式传输 INT32 参数**。读要 `unpack('<i', pack('<f', v))`，
     写要反向 `unpack('<f', pack('<i', int(v)))`，直接把数字 `float()` 发过去
     会让飞控存下一个完全不同的整数（例：想写 4001 却写进 1.4e-45 那个位模式）。
     本脚本现在按 param_type 自动转换；**日常改参首选用 px4_param.py**。
  ② `mavutil.mavlink_connection("COM9")` 在 Windows 上会把 COM9 当**日志文件**去 open()
     并抛 PermissionError ⇒ 串口必须走 `mavutil.mavserial()`。
"""
import struct
import sys
import time

from pymavlink import mavutil

#: 这些 param_type 是整数族，收发都要做位模式换算
_INT_TYPES = {1: "<B", 2: "<b", 3: "<H", 4: "<h", 5: "<I", 6: "<i", 7: "<Q", 8: "<q"}


def _decode_int(raw_float, param_type):
    """把飞控发来的 float 位模式还原成整数。"""
    fmt = _INT_TYPES.get(param_type)
    if fmt is None:
        return raw_float
    return struct.unpack(fmt, struct.pack("<f", raw_float)[:struct.calcsize(fmt)])[0]


def _encode_int(value, param_type):
    """把要写入的整数打包成飞控期望的 float 位模式。"""
    fmt = _INT_TYPES.get(param_type)
    if fmt is None:
        return float(value)
    raw = struct.pack(fmt, int(value)).ljust(4, b"\x00")
    return struct.unpack("<f", raw)[0]


def _connect(port, baud=115200):
    """Windows 的 COMx 必须走 mavserial，否则被当日志文件。"""
    if port.upper().startswith("COM") or port.startswith("/dev/"):
        return mavutil.mavserial(port, baud=baud, autoreconnect=False)
    return mavutil.mavlink_connection(port, baud=baud)


def read_param(conn, ts, tc, name, timeout=4.0):
    for _ in range(3):
        conn.mav.param_request_read_send(ts, tc, name.encode(), -1)
        t0 = time.time()
        while time.time() - t0 < timeout:
            msg = conn.recv_match(type="PARAM_VALUE", blocking=True, timeout=0.4)
            if msg is None:
                continue
            pname = msg.param_id
            pname = pname.decode("utf-8", "ignore") if isinstance(pname, bytes) else pname
            if pname.rstrip("\x00") == name:
                return _decode_int(msg.param_value, msg.param_type), msg.param_type
    return None, None


def set_param(conn, ts, tc, name, value):
    cur, ptype = read_param(conn, ts, tc, name)
    if cur is None:
        return None, None
    if ptype in _INT_TYPES:
        wire = _encode_int(value, ptype)
    else:
        wire = float(value)
    conn.mav.param_set_send(ts, tc, name.encode(), wire, ptype or 9)
    t0 = time.time()
    while time.time() - t0 < 6:
        msg = conn.recv_match(type="PARAM_VALUE", blocking=True, timeout=0.5)
        if msg is None:
            continue
        pname = msg.param_id
        pname = pname.decode("utf-8", "ignore") if isinstance(pname, bytes) else pname
        if pname.rstrip("\x00") == name:
            return _decode_int(msg.param_value, msg.param_type), ptype
    return None, ptype


def main():
    port = sys.argv[1]
    pairs = sys.argv[2:]
    conn = _connect(port)
    hb = conn.wait_heartbeat(timeout=15)
    ts, tc = hb.get_srcSystem(), hb.get_srcComponent()
    ok = True
    for p in pairs:
        name, _, val = p.partition("=")
        before, ptype = read_param(conn, ts, tc, name)
        after, _ = set_param(conn, ts, tc, name, float(val))
        mark = "OK" if (after is not None and abs(float(after) - float(val)) < 1e-6) else "FAIL"
        if mark != "OK":
            ok = False
        print("%-22s %-12s -> %-12s [%s]" % (name, before, after, mark), flush=True)
    # 保存到 flash
    conn.mav.command_long_send(ts, tc, 245, 0, 1, 0, 0, 0, 0, 0, 0)  # MAV_CMD_PREFLIGHT_STORAGE
    t0 = time.time()
    while time.time() - t0 < 5:
        ack = conn.recv_match(type="COMMAND_ACK", blocking=True, timeout=0.5)
        if ack and ack.command == 245:
            print("保存到 flash: ACK result=%d" % ack.result, flush=True)
            break
    conn.close()
    return 0 if ok else 2


if __name__ == "__main__":
    sys.exit(main())
