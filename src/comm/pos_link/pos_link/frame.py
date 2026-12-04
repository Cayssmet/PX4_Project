"""pos_link v4 帧编解码 —— 12 字节定长、双向、小端。

本模块只用标准库，不依赖 ROS，方便在树莓派上单独跑测试。

帧格式（12 字节，小端）：

    [0..1]  0xAA 0x55    帧头
    [2]     TYPE         帧类型
    [3]     seq          序号 0~255 循环
    [4..5]  p1 (int16)   负载 1
    [6..7]  p2 (int16)   负载 2
    [8..9]  crc16        CRC-16/CCITT-FALSE 低字节在前，覆盖 [0..7]
    [10..11] 0x0D 0x0A   帧尾

四个类型（**严禁**在此链路定义急停/立即降落类型帧，紧急接管只走遥控器）：

    TYPE_UAV_POS      0x01  派 → 车  p1=x_cm, p2=y_cm
    TYPE_FIRE_POS     0x02  派 → 车  p1=fire_x_cm, p2=fire_y_cm
    TYPE_UAV_STATE    0x03  派 → 车  p1=state_code, p2=(flags<<8)|mission_id
    TYPE_MISSION_START 0x10  车 → 派  p1=mission_id(1..5), p2=magic(0x5A5A)

方向不再固定：链路两端都可能发送。树莓派侧的连接守护线程用
`RawFrameReader(allowed_types={TYPE_MISSION_START})` 只接受上行任务启动帧，
其余类型一律丢弃。
"""

from __future__ import annotations

import struct
from typing import Iterable, List, NamedTuple, Optional, Tuple

HEAD = b"\xAA\x55"
TAIL = b"\x0D\x0A"
FRAME_LEN = 12

TYPE_UAV_POS = 0x01
TYPE_POS = TYPE_UAV_POS  # 向下兼容旧名字
TYPE_FIRE_POS = 0x02
TYPE_UAV_STATE = 0x03
TYPE_MISSION_START = 0x10

MISSION_START_MAGIC = 0x5A5A
MISSION_ID_MIN = 1
MISSION_ID_MAX = 5

KNOWN_TYPES = frozenset(
    {TYPE_UAV_POS, TYPE_FIRE_POS, TYPE_UAV_STATE, TYPE_MISSION_START}
)

INT16_MIN = -32768
INT16_MAX = 32767

#: parse_frame() 的返回类型：(seq, x, y)
PosFrame = Tuple[int, int, int]


class RawFrame(NamedTuple):
    """解析后的通用帧；p1/p2 的语义由 msg_type 决定。"""

    msg_type: int
    seq: int
    p1: int
    p2: int


def crc16_ccitt(data: bytes) -> int:
    """CRC-16/CCITT-FALSE：poly 0x1021，init 0xFFFF，不反射，输出不异或。"""
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


def _check_int16(name: str, value: int) -> None:
    if not INT16_MIN <= value <= INT16_MAX:
        raise ValueError(f"{name}={value} 超出 int16 范围 [{INT16_MIN}, {INT16_MAX}]")


def build_raw_frame(msg_type: int, seq: int, p1: int, p2: int) -> bytes:
    """把任意已知类型打包成 12 字节帧。

    `msg_type` 必须是 `KNOWN_TYPES` 中的一个；未知/急停/降落类型直接拒绝，
    避免在协议层留下危险的“万能帧”入口。p1/p2 超出 int16 抛 ValueError。
    """
    if msg_type not in KNOWN_TYPES:
        raise ValueError(f"未知帧类型 0x{msg_type:02X}（只允许 {sorted(KNOWN_TYPES)}）")
    _check_int16("p1", p1)
    _check_int16("p2", p2)

    body = HEAD + struct.pack("<BBhh", msg_type, seq & 0xFF, p1, p2)  # 8 字节
    crc = crc16_ccitt(body)
    return body + struct.pack("<H", crc) + TAIL


def parse_raw_frame(
    frame: bytes, allowed_types: Optional[Iterable[int]] = KNOWN_TYPES
) -> Optional[RawFrame]:
    """解析一帧通用格式；帧头/帧尾/类型/CRC 任何一项不对都返回 None。

    `allowed_types=None` 等价于 `KNOWN_TYPES`。调用方应传最小集合（例如只收
    上行任务启动帧时传 `{TYPE_MISSION_START}`），把不关心的方向挡在解析层。
    """
    if len(frame) != FRAME_LEN:
        return None
    if frame[:2] != HEAD or frame[10:] != TAIL:
        return None
    permitted = KNOWN_TYPES if allowed_types is None else allowed_types
    if frame[2] not in permitted:
        return None
    if crc16_ccitt(frame[:8]) != struct.unpack_from("<H", frame, 8)[0]:
        return None

    msg_type, seq, p1, p2 = struct.unpack("<BBhh", frame[2:8])
    return RawFrame(msg_type, seq, p1, p2)


def build_uav_pos_frame(x_cm: int, y_cm: int, seq: int) -> bytes:
    """0x01 UAV_POS：无人机当前场地坐标（cm）。"""
    return build_raw_frame(TYPE_UAV_POS, seq, x_cm, y_cm)


def build_fire_pos_frame(x_cm: int, y_cm: int, seq: int) -> bytes:
    """0x02 FIRE_POS：火源场地坐标（cm），投放后连发 5 次。"""
    return build_raw_frame(TYPE_FIRE_POS, seq, x_cm, y_cm)


def build_uav_state_frame(
    state_code: int, active_mission_id: int, flags: int, seq: int
) -> bytes:
    """0x03 UAV_STATE：状态码 + 低字节任务号 + 高字节标志位。

    两个 uint8 拼成的 u16 可能 >= 0x8000（例如 flags=0x80），必须显式转成
    有符号 int16 再交给 `struct.pack("<h")`，否则会 struct.error 溢出。
    """
    u16 = ((flags & 0xFF) << 8) | (active_mission_id & 0xFF)
    p2 = u16 - 0x10000 if u16 >= 0x8000 else u16
    return build_raw_frame(TYPE_UAV_STATE, seq, state_code, p2)


def decode_uav_state(p1: int, p2: int) -> Tuple[int, int, int]:
    """把 UAV_STATE 的 p1/p2 还原成 (state_code, active_mission_id, flags)。"""
    u16 = p2 & 0xFFFF
    active_mission_id = u16 & 0xFF
    flags = (u16 >> 8) & 0xFF
    return p1, active_mission_id, flags


def build_mission_start_frame(
    mission_id: int, seq: int, magic: int = MISSION_START_MAGIC
) -> bytes:
    """0x10 MISSION_START：小车按下启动键后发给树莓派。

    越界任务号在构造阶段就拒绝，避免把 0/6 之类的值发到链路另一端。
    """
    if not MISSION_ID_MIN <= mission_id <= MISSION_ID_MAX:
        raise ValueError(
            f"mission_id={mission_id} 超出范围 [{MISSION_ID_MIN}, {MISSION_ID_MAX}]"
        )
    return build_raw_frame(TYPE_MISSION_START, seq, mission_id, magic)


def decode_mission_start(p1: int, p2: int) -> Optional[int]:
    """校验魔数与任务号；合法返回 mission_id，否则返回 None。"""
    if p2 != MISSION_START_MAGIC:
        return None
    if not MISSION_ID_MIN <= p1 <= MISSION_ID_MAX:
        return None
    return p1


# ---------------- 向下兼容 v1/v2/v3 的 0x01 坐标接口 ----------------


def build_frame(x: int, y: int, seq: int) -> bytes:
    """旧接口：打包 0x01 UAV_POS。与历史 `REF_A`/`REF_B` 逐字节一致。

    >>> build_frame(100, 200, 0).hex(" ").upper()
    'AA 55 01 00 64 00 C8 00 E5 FC 0D 0A'
    """
    return build_uav_pos_frame(x, y, seq)


def parse_frame(frame: bytes) -> Optional[PosFrame]:
    """旧接口：只接受 0x01 UAV_POS，返回 (seq, x, y)。"""
    parsed = parse_raw_frame(frame, allowed_types=(TYPE_UAV_POS,))
    if parsed is None:
        return None
    return parsed.seq, parsed.p1, parsed.p2


# ---------------- 流式解析器 ----------------


class RawFrameReader:
    """增量解析任意已知类型帧：喂任意长度字节流，吐出完整好帧。

    **误同步修复**：TCP 字节流里可能出现一个假的 `AA 55` 紧挨着真帧头。
    旧实现把候选 12 字节整段丢掉，会连真帧的前 10 字节一起吞掉，导致后面
    所有帧继续错位。现在校验失败时只丢弃 2 字节（假帧头），再重新找帧头。
    """

    def __init__(self, allowed_types: Optional[Iterable[int]] = KNOWN_TYPES) -> None:
        self._allowed = frozenset(KNOWN_TYPES if allowed_types is None else allowed_types)
        self._buf = bytearray()

    def reset(self) -> None:
        self._buf.clear()

    def feed(self, data: bytes) -> List[RawFrame]:
        """喂一段字节，返回这次凑齐的好帧（可能不止一个）。"""
        frames: List[RawFrame] = []
        self._buf.extend(data)

        while True:
            start = self._buf.find(HEAD)
            if start < 0:
                # 没有帧头：只留最后一个字节，防止 0xAA 被切在两次 feed 之间
                if len(self._buf) > 1:
                    del self._buf[:-1]
                break
            if start:
                del self._buf[:start]
            if len(self._buf) < FRAME_LEN:
                break

            frame = bytes(self._buf[:FRAME_LEN])
            parsed = parse_raw_frame(frame, allowed_types=self._allowed)
            if parsed is None:
                # ★ 只丢假帧头 2 字节；整段丢弃会吞掉紧邻的真帧。
                del self._buf[:2]
                continue

            del self._buf[:FRAME_LEN]
            frames.append(parsed)

        return frames


class FrameReader:
    """旧接口封装：只返回 0x01 UAV_POS 的 (seq, x, y) 列表。"""

    def __init__(self) -> None:
        self._reader = RawFrameReader(allowed_types=(TYPE_UAV_POS,))

    def reset(self) -> None:
        self._reader.reset()

    def feed(self, data: bytes) -> List[PosFrame]:
        return [(f.seq, f.p1, f.p2) for f in self._reader.feed(data)]
