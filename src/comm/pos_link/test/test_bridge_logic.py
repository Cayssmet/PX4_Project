"""pos_link v4 纯逻辑与本地 TCP 回环测试（不需要 ROS / 硬件）。

覆盖：
  * `convert_and_validate_xy`：米/厘米换算、NaN/Inf、30 cm 容差夹紧与超界拒绝；
  * `CarCommandFilter`：1..5 放行、连发去重、窗口过期、非法类型/魔数拦截；
  * `FireBurstTracker`：5 帧 × 200 ms 调度；
  * 本地回环 socket + `RawFrameReader` 的真实双向收发。
"""

from __future__ import annotations

import math
import socket
import threading
import time

import pytest

from pos_link.frame import (
    MISSION_START_MAGIC,
    TYPE_FIRE_POS,
    TYPE_MISSION_START,
    TYPE_UAV_POS,
    TYPE_UAV_STATE,
    RawFrame,
    RawFrameReader,
    build_fire_pos_frame,
    build_mission_start_frame,
    build_uav_pos_frame,
    build_uav_state_frame,
    decode_uav_state,
)
from pos_link.protocol_logic import (
    CarCommandFilter,
    FieldBoundsConfig,
    FireBurstTracker,
    apply_field_origin,
    convert_and_validate_xy,
)

BOUNDS = FieldBoundsConfig()


# ---------------- convert_and_validate_xy ----------------


def test_bounds_defaults_match_competition_field():
    assert (BOUNDS.x_min_cm, BOUNDS.x_max_cm) == (0.0, 480.0)
    assert (BOUNDS.y_min_cm, BOUNDS.y_max_cm) == (0.0, 400.0)
    assert BOUNDS.clamp_margin_cm == 30.0
    assert BOUNDS.enforce is True


@pytest.mark.parametrize(
    "x,y,unit,expected",
    [
        (1.2, 0.8, "m", (120, 80)),
        (120.0, 80.0, "cm", (120, 80)),
        (4.8, 4.0, "m", (480, 400)),
        (0.0, 0.0, "cm", (0, 0)),
    ],
)
def test_convert_units(x, y, unit, expected):
    result, reason, clamped = convert_and_validate_xy(x, y, unit, BOUNDS)
    assert result == expected
    assert reason is None
    assert clamped is False


@pytest.mark.parametrize("bad", [float("nan"), float("inf"), float("-inf")])
def test_convert_rejects_non_finite(bad):
    result, reason, clamped = convert_and_validate_xy(bad, 0.0, "m", BOUNDS)
    assert result is None
    assert reason
    assert clamped is False

    result, reason, clamped = convert_and_validate_xy(0.0, bad, "m", BOUNDS)
    assert result is None
    assert reason
    assert clamped is False


def test_convert_rejects_unknown_unit():
    result, reason, clamped = convert_and_validate_xy(1.0, 1.0, "mm", BOUNDS)
    assert result is None
    assert "单位" in reason
    assert clamped is False


@pytest.mark.parametrize(
    "x,y,expected",
    [
        (4.95, 0.40, (480, 40)),  # x 超上限 15 cm，容差内 → 夹到 480
        (4.95, 4.29, (480, 400)),  # y 超上限 29 cm → 夹到 400
        (-0.20, 0.20, (0, 20)),  # x 低于下限 20 cm → 夹到 0
        (0.10, -0.30, (10, 0)),  # y 恰好 -30 cm，仍在容差边界内
    ],
)
def test_convert_clamps_inside_margin(x, y, expected):
    result, reason, clamped = convert_and_validate_xy(x, y, "m", BOUNDS)
    assert result == expected
    assert reason is None
    assert clamped is True


@pytest.mark.parametrize(
    "x,y",
    [
        (5.11, 0.0),  # x 超上限 31 cm
        (-0.31, 0.0),  # x 低于下限 31 cm
        (0.0, 4.31),  # y 超上限 31 cm
        (0.0, -0.31),  # y 低于下限 31 cm
    ],
)
def test_convert_rejects_outside_margin(x, y):
    result, reason, clamped = convert_and_validate_xy(x, y, "m", BOUNDS)
    assert result is None
    assert reason
    assert clamped is False


def test_convert_enforce_false_skips_bounds():
    bounds = FieldBoundsConfig(enforce=False)
    result, reason, clamped = convert_and_validate_xy(999.0, -999.0, "cm", bounds)
    assert result == (999, -999)
    assert reason is None
    assert clamped is False


def test_convert_clips_to_int16_when_bounds_disabled():
    bounds = FieldBoundsConfig(enforce=False)
    result, reason, clamped = convert_and_validate_xy(40000.0, -40000.0, "cm", bounds)
    assert result == (32767, -32768)
    assert reason is None
    assert clamped is True


# ---------------- CarCommandFilter ----------------


def _mission_raw(mission_id: int, seq: int = 0, magic: int = MISSION_START_MAGIC):
    return RawFrame(TYPE_MISSION_START, seq, mission_id, magic)


@pytest.mark.parametrize("mission_id", [1, 2, 3, 4, 5])
def test_filter_accepts_valid_missions(mission_id):
    filt = CarCommandFilter()
    assert filt.accept(_mission_raw(mission_id, seq=mission_id), now_s=0.0) == mission_id


@pytest.mark.parametrize("mission_id", [0, 6, 255])
def test_filter_rejects_out_of_range_mission(mission_id):
    filt = CarCommandFilter()
    assert filt.accept(_mission_raw(mission_id), now_s=0.0) is None


def test_filter_rejects_bad_magic():
    filt = CarCommandFilter()
    assert filt.accept(_mission_raw(3, magic=0x1234), now_s=0.0) is None


def test_filter_rejects_non_mission_type():
    filt = CarCommandFilter()
    frame = RawFrame(TYPE_UAV_POS, 0, 3, MISSION_START_MAGIC)
    assert filt.accept(frame, now_s=0.0) is None


def test_filter_dedups_identical_repeats_in_window():
    filt = CarCommandFilter(dedup_window_s=3.0)
    frame = _mission_raw(3, seq=7)
    assert filt.accept(frame, now_s=0.0) == 3
    assert filt.accept(frame, now_s=0.5) is None
    assert filt.accept(frame, now_s=2.9) is None


def test_filter_allows_again_after_window_expires():
    filt = CarCommandFilter(dedup_window_s=3.0)
    frame = _mission_raw(3, seq=7)
    assert filt.accept(frame, now_s=0.0) == 3
    assert filt.accept(frame, now_s=3.0) == 3


def test_filter_key_includes_seq_and_mission():
    filt = CarCommandFilter(dedup_window_s=3.0)
    assert filt.accept(_mission_raw(3, seq=7), now_s=0.0) == 3
    assert filt.accept(_mission_raw(3, seq=8), now_s=0.1) == 3
    assert filt.accept(_mission_raw(4, seq=7), now_s=0.2) == 4


def test_filter_zero_window_allows_every_frame():
    filt = CarCommandFilter(dedup_window_s=0.0)
    frame = _mission_raw(2, seq=1)
    assert filt.accept(frame, now_s=0.0) == 2
    assert filt.accept(frame, now_s=0.0) == 2


# ---------------- FireBurstTracker ----------------


def test_fire_burst_five_frames_every_200ms():
    tracker = FireBurstTracker(burst_count=5, interval_s=0.2)
    tracker.trigger(12, 34, now_s=0.0)
    assert tracker.remaining == 5

    assert tracker.poll_due(now_s=0.0) == (12, 34)
    assert tracker.remaining == 4
    assert tracker.poll_due(now_s=0.1) is None

    out = [(12, 34)]
    for t in (0.2, 0.4, 0.6, 0.8):
        assert tracker.poll_due(now_s=t) == (12, 34)
        out.append((12, 34))
    assert len(out) == 5
    assert tracker.remaining == 0
    assert tracker.poll_due(now_s=1.0) is None


def test_fire_burst_trigger_resets_with_new_coords():
    tracker = FireBurstTracker(burst_count=2, interval_s=0.5)
    tracker.trigger(1, 2, now_s=0.0)
    assert tracker.poll_due(now_s=0.0) == (1, 2)

    tracker.trigger(9, 8, now_s=0.1)
    assert tracker.remaining == 2
    assert tracker.poll_due(now_s=0.1) == (9, 8)
    assert tracker.poll_due(now_s=0.2) is None
    assert tracker.poll_due(now_s=0.6) == (9, 8)


def test_fire_burst_without_trigger_returns_none():
    tracker = FireBurstTracker()
    assert tracker.poll_due(now_s=0.0) is None
    assert tracker.remaining == 0


# ---------------- 本地回环 TCP 双向收发 ----------------


def test_tcp_loopback_bidirectional():
    server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    server.bind(("127.0.0.1", 0))
    server.listen(1)
    port = server.getsockname()[1]

    received_up = []
    errors = []

    def server_worker() -> None:
        try:
            conn, _ = server.accept()
            with conn:
                conn.settimeout(0.2)
                reader = RawFrameReader(allowed_types={TYPE_MISSION_START})
                filt = CarCommandFilter()
                deadline = time.monotonic() + 2.0
                # 一直读到短超时，把 3 次连发全部消费掉；否则带着未读数据
                # close() 可能发 RST，把刚发出的下行帧一起冲掉。
                while time.monotonic() < deadline:
                    try:
                        data = conn.recv(256)
                    except socket.timeout:
                        break
                    if not data:
                        break
                    for raw in reader.feed(data):
                        mission_id = filt.accept(raw)
                        if mission_id is not None:
                            received_up.append((mission_id, raw.seq))

                # 下行三种帧，一次连接里连续发
                conn.sendall(build_uav_pos_frame(123, 45, 7))
                conn.sendall(build_fire_pos_frame(10, 20, 8))
                conn.sendall(build_uav_state_frame(3, 2, 0x91, 9))
                time.sleep(0.05)
        except BaseException as exc:  # noqa: BLE001 - 测试里要把线程异常带回主线程
            errors.append(exc)
        finally:
            server.close()

    thread = threading.Thread(target=server_worker, daemon=True)
    thread.start()

    frames = []
    try:
        client = socket.create_connection(("127.0.0.1", port), timeout=2.0)
        with client:
            client.settimeout(2.0)
            # 连发 3 次相同 seq：模拟小车按键连发，服务端应只收到 1 条命令
            client.sendall(build_mission_start_frame(4, 77) * 3)

            reader = RawFrameReader()
            deadline = time.monotonic() + 2.0
            while len(frames) < 3 and time.monotonic() < deadline:
                data = client.recv(256)
                if not data:
                    break
                frames.extend(reader.feed(data))
    finally:
        thread.join(5.0)

    assert not errors
    assert not thread.is_alive()
    assert received_up == [(4, 77)]

    assert len(frames) == 3
    assert frames[0] == RawFrame(TYPE_UAV_POS, 7, 123, 45)
    assert frames[1] == RawFrame(TYPE_FIRE_POS, 8, 10, 20)
    assert frames[2].msg_type == TYPE_UAV_STATE
    assert decode_uav_state(frames[2].p1, frames[2].p2) == (3, 2, 0x91)


def test_apply_field_origin_default_offset():
    """默认零偏航：odom 原点 (0, 0) 对应起降块 H 中心 (0.35, 0.35) m。"""
    fx, fy = apply_field_origin(0.0, 0.0)
    assert math.isclose(fx, 0.35, abs_tol=1e-9)
    assert math.isclose(fy, 0.35, abs_tol=1e-9)

    fx2, fy2 = apply_field_origin(1.0, 0.5, 0.35, 0.35, 0.0)
    xy, reason, clamped = convert_and_validate_xy(
        fx2, fy2, "m", FieldBoundsConfig()
    )
    assert reason is None
    assert not clamped
    assert xy == (135, 85)


def test_apply_field_origin_rotation_90deg():
    """带 +90° 刚体旋转：(1, 0) 旋转到 (0, 1) 再叠加偏置。"""
    fx, fy = apply_field_origin(1.0, 0.0, 0.35, 0.35, math.pi / 2.0)
    assert math.isclose(fx, 0.35, abs_tol=1e-9)
    assert math.isclose(fy, 1.35, abs_tol=1e-9)
