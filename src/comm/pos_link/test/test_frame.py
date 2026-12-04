"""pos_link v4 帧编解码的离线测试。

不需要 ROS、不需要硬件：`cd src/comm/pos_link && python3 -m pytest test -q`。
没装 pytest 也能跑：`python3 test/test_frame.py`。

代码里保留两个 v1 参考帧 `REF_A`/`REF_B`，与旧协议文档、历史固件一致；
新增的 v4 类型用往返编解码 + 已知字节位置钉死。
"""

from __future__ import annotations

import pytest

from pos_link.frame import (
    FRAME_LEN,
    KNOWN_TYPES,
    MISSION_ID_MAX,
    MISSION_ID_MIN,
    MISSION_START_MAGIC,
    TYPE_FIRE_POS,
    TYPE_MISSION_START,
    TYPE_POS,
    TYPE_UAV_POS,
    TYPE_UAV_STATE,
    FrameReader,
    RawFrame,
    RawFrameReader,
    build_fire_pos_frame,
    build_frame,
    build_mission_start_frame,
    build_raw_frame,
    build_uav_pos_frame,
    build_uav_state_frame,
    crc16_ccitt,
    decode_mission_start,
    decode_uav_state,
    parse_frame,
    parse_raw_frame,
)

# 参考帧：向下兼容的 0x01 UAV_POS，改协议必须同时改这里与固件
REF_A = bytes.fromhex("AA 55 01 00 64 00 C8 00 E5 FC 0D 0A")  # x=100 y=200 seq=0
REF_B = bytes.fromhex("AA 55 01 01 07 00 03 00 14 5E 0D 0A")  # x=7 y=3 seq=1


# ---------------- 基础 CRC / 旧接口兼容 ----------------


def test_crc_standard_vector():
    """CRC-16/CCITT-FALSE 的标准校验向量。"""
    assert crc16_ccitt(b"123456789") == 0x29B1


def test_reference_frames():
    assert build_frame(100, 200, 0) == REF_A
    assert build_frame(7, 3, 1) == REF_B
    assert build_uav_pos_frame(100, 200, 0) == REF_A


@pytest.mark.parametrize(
    "x,y,seq",
    [
        (0, 0, 0),
        (-1, -1, 255),
        (100, 200, 3),
        (32767, -32768, 127),
        (498, 372, 200),
    ],
)
def test_roundtrip(x, y, seq):
    assert parse_frame(build_frame(x, y, seq)) == (seq, x, y)


def test_seq_wraps_at_256():
    assert build_frame(1, 1, 256)[3] == 0
    assert build_frame(1, 1, 257)[3] == 1


def test_out_of_range_rejected():
    with pytest.raises(ValueError):
        build_frame(40000, 0, 0)
    with pytest.raises(ValueError):
        build_frame(0, -40000, 0)


@pytest.mark.parametrize(
    "mutate",
    [
        lambda f: b"\x00" + f[1:],  # 坏帧头
        lambda f: f[:10] + b"\x00\x00",  # 坏帧尾
        lambda f: f[:2] + b"\x02" + f[3:],  # 0x02 是 FIRE_POS，旧 parse_frame 不认
        lambda f: f[:5] + bytes([f[5] ^ 0xFF]) + f[6:],  # 坐标被改，CRC 不匹配
        lambda f: f[:-1],  # 长度不对
    ],
)
def test_bad_frames_rejected(mutate):
    assert parse_frame(mutate(REF_A)) is None


# ---------------- v4 类型常量 / 通用编解码 ----------------


def test_v4_type_constants():
    assert TYPE_POS == TYPE_UAV_POS == 0x01
    assert TYPE_FIRE_POS == 0x02
    assert TYPE_UAV_STATE == 0x03
    assert TYPE_MISSION_START == 0x10
    assert MISSION_START_MAGIC == 0x5A5A
    assert (MISSION_ID_MIN, MISSION_ID_MAX) == (1, 5)
    assert KNOWN_TYPES == frozenset({0x01, 0x02, 0x03, 0x10})


def test_unknown_frame_types_cannot_be_built():
    """协议层不留万能入口：急停/降落之类的未知类型构造即拒绝。"""
    for msg_type in (0x00, 0x04, 0x11, 0x7F, 0xFF):
        with pytest.raises(ValueError):
            build_raw_frame(msg_type, 0, 0, 0)


@pytest.mark.parametrize(
    "msg_type,p1,p2",
    [
        (TYPE_UAV_POS, 120, 80),
        (TYPE_FIRE_POS, -5, 400),
        (TYPE_UAV_STATE, 10, -32768),
        (TYPE_MISSION_START, 5, MISSION_START_MAGIC),
    ],
)
def test_raw_frame_roundtrip(msg_type, p1, p2):
    frame = build_raw_frame(msg_type, 42, p1, p2)
    assert len(frame) == FRAME_LEN
    assert frame[:2] == b"\xAA\x55"
    assert frame[2] == msg_type
    assert frame[3] == 42
    assert frame[10:] == b"\x0D\x0A"
    assert parse_raw_frame(frame) == RawFrame(msg_type, 42, p1, p2)


def test_allowed_types_filters_parse():
    frame = build_uav_pos_frame(100, 200, 0)
    assert parse_raw_frame(frame, allowed_types={TYPE_UAV_POS}) is not None
    assert parse_raw_frame(frame, allowed_types={TYPE_MISSION_START}) is None
    assert parse_raw_frame(frame, allowed_types=None) is not None


# ---------------- 0x02 FIRE_POS ----------------


def test_fire_pos_frame_roundtrip():
    frame = build_fire_pos_frame(120, 80, 9)
    assert frame[2] == TYPE_FIRE_POS
    assert frame[3] == 9
    assert parse_raw_frame(frame) == RawFrame(TYPE_FIRE_POS, 9, 120, 80)
    # 旧接口只认 0x01
    assert parse_frame(frame) is None


# ---------------- 0x03 UAV_STATE ----------------


@pytest.mark.parametrize(
    "state,mission_id,flags",
    [
        (0, 0, 0x00),
        (3, 2, 0x04),
        (10, 5, 0x80),
        (10, 5, 0xFF),
        (8, 0x7F, 0x01),
    ],
)
def test_uav_state_frame_roundtrip(state, mission_id, flags):
    frame = build_uav_state_frame(state, mission_id, flags, 7)
    parsed = parse_raw_frame(frame)
    assert parsed is not None
    assert parsed.msg_type == TYPE_UAV_STATE
    assert parsed.p1 == state
    assert decode_uav_state(parsed.p1, parsed.p2) == (
        state,
        mission_id & 0xFF,
        flags & 0xFF,
    )


def test_uav_state_flags_high_bit_does_not_overflow():
    """flags >= 0x80 时 p2 >= 0x8000，必须按 int16 负数打包而非 struct.error。"""
    frame = build_uav_state_frame(9, 1, 0x80, 0)
    parsed = parse_raw_frame(frame)
    assert parsed is not None
    assert parsed.p2 < 0
    assert decode_uav_state(parsed.p1, parsed.p2) == (9, 1, 0x80)


# ---------------- 0x10 MISSION_START ----------------


@pytest.mark.parametrize("mission_id", [1, 2, 3, 4, 5])
def test_mission_start_roundtrip(mission_id):
    frame = build_mission_start_frame(mission_id, 11)
    parsed = parse_raw_frame(frame)
    assert parsed is not None
    assert parsed.msg_type == TYPE_MISSION_START
    assert parsed.p2 == MISSION_START_MAGIC
    assert decode_mission_start(parsed.p1, parsed.p2) == mission_id


@pytest.mark.parametrize("mission_id", [0, 6, 255])
def test_mission_start_out_of_range_rejected(mission_id):
    with pytest.raises(ValueError):
        build_mission_start_frame(mission_id, 0)


def test_mission_start_bad_magic_rejected():
    frame = build_mission_start_frame(3, 1, magic=0x1234)
    parsed = parse_raw_frame(frame)
    assert parsed is not None
    assert decode_mission_start(parsed.p1, parsed.p2) is None


def test_mission_start_out_of_range_decode_rejected():
    assert decode_mission_start(0, MISSION_START_MAGIC) is None
    assert decode_mission_start(6, MISSION_START_MAGIC) is None
    assert decode_mission_start(1, MISSION_START_MAGIC) == 1


# ---------------- 流式解析器 ----------------


def test_reader_handles_split_frames():
    """一帧被拆成两段喂进来。"""
    reader = FrameReader()
    assert reader.feed(REF_A[:5]) == []
    assert reader.feed(REF_A[5:]) == [(0, 100, 200)]


def test_reader_handles_byte_by_byte():
    reader = FrameReader()
    out = []
    for byte in REF_A + REF_B:
        out += reader.feed(bytes([byte]))
    assert out == [(0, 100, 200), (1, 7, 3)]


def test_reader_back_to_back():
    reader = FrameReader()
    assert reader.feed(REF_A + REF_B) == [(0, 100, 200), (1, 7, 3)]


def test_reader_skips_garbage_before_head():
    reader = FrameReader()
    assert reader.feed(b"\x11\x22\x33" + REF_A) == [(0, 100, 200)]


def test_reader_drops_bad_crc_and_recovers():
    reader = FrameReader()
    bad = REF_A[:9] + b"\x00\x00" + REF_A[11:]
    assert reader.feed(bad + REF_A) == [(0, 100, 200)]


def test_reader_keeps_trailing_head_byte():
    """0xAA 被切在两次 feed 之间，不能丢。"""
    reader = FrameReader()
    assert reader.feed(b"\x00\xAA") == []
    assert reader.feed(b"\x55" + REF_A[2:]) == [(0, 100, 200)]


def test_frame_reader_ignores_v4_non_pos_types():
    """旧 FrameReader 只吐 0x01；夹在中间的 0x02 不能把后面的好帧带歪。"""
    reader = FrameReader()
    data = build_fire_pos_frame(10, 20, 0) + REF_A
    assert reader.feed(data) == [(0, 100, 200)]


def test_raw_reader_fake_head_does_not_swallow_real_frame():
    """假 AA 55 紧邻真帧头时，校验失败只能丢 2 字节，不能吞掉真帧。"""
    reader = RawFrameReader()
    good = build_uav_pos_frame(100, 200, 0)
    assert reader.feed(b"\xAA\x55" + good) == [RawFrame(TYPE_UAV_POS, 0, 100, 200)]


def test_raw_reader_allowed_types():
    reader = RawFrameReader(allowed_types={TYPE_MISSION_START})
    assert reader.feed(build_uav_pos_frame(100, 200, 0)) == []
    assert reader.feed(build_mission_start_frame(2, 7)) == [
        RawFrame(TYPE_MISSION_START, 7, 2, MISSION_START_MAGIC)
    ]


def test_raw_reader_recovers_after_corrupt_frame():
    bad = bytearray(build_uav_pos_frame(1, 1, 0))
    bad[-1] = 0x00  # 坏帧尾
    reader = RawFrameReader()
    assert reader.feed(bytes(bad) + REF_A) == [
        RawFrame(TYPE_UAV_POS, 0, 100, 200)
    ]


def test_frame_len_is_12():
    assert FRAME_LEN == 12
    assert len(REF_A) == FRAME_LEN
    assert len(build_fire_pos_frame(0, 0, 0)) == FRAME_LEN
    assert len(build_uav_state_frame(0, 0, 0, 0)) == FRAME_LEN
    assert len(build_mission_start_frame(1, 0)) == FRAME_LEN


if __name__ == "__main__":
    raise SystemExit(pytest.main([__file__, "-q"]))
