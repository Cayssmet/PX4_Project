"""Protocol v4 codec tests (no ROS, no hardware).

Covers the CRC reference vectors, every message round-trip, stream
resynchronisation, camera->FLU rotation, the drop safety controller's five
rejection reasons, and byte-for-byte interoperability with the CanMV
``k230/k230_proto.py`` module.
"""

from __future__ import annotations

import importlib.util
import struct
from pathlib import Path
from typing import Callable, Dict

import pytest

from k230_bridge import protocol


def _find_repo_file(relative: str) -> Path:
    here = Path(__file__).resolve()
    for parent in here.parents:
        candidate = parent / relative
        if candidate.is_file():
            return candidate
    raise AssertionError(f"repo file not found: {relative}")


def _load_k230_proto():
    path = _find_repo_file(Path("k230") / "k230_proto.py")
    spec = importlib.util.spec_from_file_location("k230_proto_under_test", path)
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


K230 = _load_k230_proto()

VECTOR_CASES: Dict[str, Callable[[object], bytes]] = {
    "heartbeat": lambda p: p.encode_heartbeat(),
    "cmd_mode_4": lambda p: p.encode_cmd_mode(4),
    "flight_state": lambda p: p.encode_cmd_flight_state(4, 100, 3, -25, 40, -90),
    "cmd_drop_7": lambda p: p.encode_cmd_drop(7),
    "reset_7": lambda p: p.encode_cmd_reset_payload(7),
    "vision_state": lambda p: p.encode_vision_state(
        4, True, True, False, -37, 12, 100, 0x0021, 0x1234
    ),
    "event_drop_done": lambda p: p.encode_event(2, 7, 0),
    "status": lambda p: p.encode_status(25, 1, 2, 123456),
}


# ---------------------------------------------------------------------------
# CRC / frame layer
# ---------------------------------------------------------------------------


def test_crc_known_check_value():
    assert protocol.crc16_ccitt_false(b"123456789") == 0x29B1


def test_crc_matches_existing_proto_selftest_vector():
    # tools/proto_selftest.py: VER=1 TYPE=0x81 LEN=12 + 12 zero bytes.
    body = struct.pack("<BBH", 1, 0x81, 12) + b"\x00" * 12
    crc = protocol.crc16_ccitt_false(body)
    assert crc == 0x2E0E
    frame = protocol.build_frame(0x81, b"\x00" * 12)
    assert frame == bytes.fromhex("AA5501810C00" + "00" * 12 + "0E2E")


def test_heartbeat_layout_and_crc():
    frame = protocol.encode_heartbeat()
    assert frame[:6] == bytes.fromhex("AA5501000000")
    assert len(frame) == 8
    assert protocol.decode_frame(frame) == (0x00, b"")


def test_build_frame_rejects_oversize_payload():
    with pytest.raises(protocol.ProtocolError):
        protocol.build_frame(0x81, b"\x00" * 65)


def test_decode_frame_rejects_bad_crc():
    frame = bytearray(protocol.encode_cmd_mode(3))
    frame[-1] ^= 0xFF
    with pytest.raises(protocol.ProtocolError):
        protocol.decode_frame(bytes(frame))


# ---------------------------------------------------------------------------
# Message round-trips
# ---------------------------------------------------------------------------


def test_cmd_mode_roundtrip():
    frame = protocol.encode_cmd_mode(protocol.MODE_DROP)
    msg_type, payload = protocol.decode_frame(frame)
    assert msg_type == protocol.TYPE_CMD_MODE
    decoded = protocol.decode_cmd_mode(payload)
    assert decoded["mode"] == protocol.MODE_DROP
    assert decoded["mode_name"] == "DROP"


def test_flight_state_roundtrip():
    frame = protocol.encode_cmd_flight_state(4, 100, 0x03, -25, 40, -90)
    _, payload = protocol.decode_frame(frame)
    decoded = protocol.decode_cmd_flight_state(payload)
    assert decoded["mode"] == 4
    assert decoded["height_cm"] == 100
    assert decoded["height_ok"] is True
    assert decoded["height_from_range"] is True
    assert (decoded["field_x_cm"], decoded["field_y_cm"]) == (-25, 40)
    assert decoded["yaw_deg"] == -90
    assert len(payload) == protocol.LEN_CMD_FLIGHT_STATE == 10


def test_invalid_height_bits():
    frame = protocol.encode_cmd_flight_state(2, 0, 0, 0, 0, 0)
    _, payload = protocol.decode_frame(frame)
    decoded = protocol.decode_cmd_flight_state(payload)
    assert decoded["height_valid"] == 0
    assert decoded["height_ok"] is False
    assert decoded["height_from_range"] is False


def test_cmd_drop_magic_and_roundtrip():
    frame = protocol.encode_cmd_drop(7)
    _, payload = protocol.decode_frame(frame)
    decoded = protocol.decode_cmd_drop(payload)
    assert decoded["action_id"] == 7
    assert decoded["magic1"] == 0xA5
    assert decoded["magic2"] == 0x5A
    assert decoded["magic_ok"] is True
    assert len(payload) == protocol.LEN_CMD_DROP == 3


def test_cmd_reset_payload_magic_and_roundtrip():
    frame = protocol.encode_cmd_reset_payload(9)
    _, payload = protocol.decode_frame(frame)
    decoded = protocol.decode_cmd_reset_payload(payload)
    assert decoded["action_id"] == 9
    assert (decoded["magic1"], decoded["magic2"]) == (0x5A, 0xA5)
    assert decoded["magic_ok"] is True


def test_vision_state_roundtrip_and_flags():
    frame = protocol.encode_vision_state(
        protocol.MODE_DROP,
        True,
        True,
        False,
        -37,
        12,
        100,
        protocol.FLAG_ALIGNED
        | protocol.FLAG_LED_ON
        | protocol.FLAG_DROP_ARMED
        | protocol.FLAG_HEIGHT_FIXED,
        0x1234,
    )
    msg_type, payload = protocol.decode_frame(frame)
    assert msg_type == protocol.TYPE_VISION_STATE
    assert len(payload) == protocol.LEN_VISION_STATE == 14
    decoded = protocol.decode_vision_state(payload)
    assert decoded["mode"] == protocol.MODE_DROP
    assert decoded["found"] is True
    assert decoded["confirmed"] is True
    assert decoded["dropped"] is False
    assert (decoded["off_x_cm"], decoded["off_y_cm"]) == (-37, 12)
    assert decoded["height_cm"] == 100
    assert decoded["seq"] == 0x1234
    assert decoded["aligned"] is True
    assert decoded["led_on"] is True
    assert decoded["drop_armed"] is True
    assert decoded["height_fixed"] is True
    assert decoded["pad_target"] is False


def test_event_roundtrip_reject_reason():
    frame = protocol.encode_event(
        protocol.EVENT_DROP_REJECTED, 7, protocol.REJECT_DUPLICATE_ACTION_ID
    )
    _, payload = protocol.decode_frame(frame)
    decoded = protocol.decode_event(payload)
    assert decoded["event"] == protocol.EVENT_DROP_REJECTED
    assert decoded["event_name"] == "DROP_REJECTED"
    assert decoded["detail"] == protocol.REJECT_DUPLICATE_ACTION_ID
    assert decoded["reason_name"] == "DUPLICATE_ACTION_ID"


def test_status_roundtrip():
    frame = protocol.encode_status(25, 1, 2, 123456)
    _, payload = protocol.decode_frame(frame)
    decoded = protocol.decode_status(payload)
    assert decoded == {
        "fps": 25,
        "drop_count": 1,
        "bad_crc": 2,
        "uptime_ms": 123456,
    }


@pytest.mark.parametrize(
    "payload,decoder",
    [
        (b"", protocol.decode_cmd_mode),
        (b"\x00", protocol.decode_cmd_flight_state),
        (b"\x00", protocol.decode_cmd_drop),
        (b"\x00", protocol.decode_cmd_reset_payload),
        (b"\x00", protocol.decode_vision_state),
        (b"\x00", protocol.decode_event),
        (b"\x00", protocol.decode_status),
    ],
)
def test_decoders_reject_wrong_length(payload, decoder):
    with pytest.raises(protocol.ProtocolError):
        decoder(payload)


# ---------------------------------------------------------------------------
# Stream parser
# ---------------------------------------------------------------------------


def _vision() -> bytes:
    return protocol.encode_vision_state(
        protocol.MODE_PATROL, True, True, False, 10, -5, 180, 0x0001, 1
    )


def test_parser_byte_by_byte_fragmentation():
    frame = _vision()
    parser = protocol.StreamParser()
    out = []
    for byte in frame:
        out.extend(parser.feed(bytes([byte])))
    assert len(out) == 1
    assert out[0][0] == protocol.TYPE_VISION_STATE
    assert parser.pending_bytes == 0


def test_parser_sticky_packets():
    blob = (
        protocol.encode_cmd_mode(2)
        + _vision()
        + protocol.encode_heartbeat()
        + protocol.encode_cmd_mode(3)
    )
    parser = protocol.StreamParser()
    frames = parser.feed(blob)
    assert [item[0] for item in frames] == [
        protocol.TYPE_CMD_MODE,
        protocol.TYPE_VISION_STATE,
        protocol.TYPE_HEARTBEAT,
        protocol.TYPE_CMD_MODE,
    ]


def test_parser_garbage_prefix_resync():
    parser = protocol.StreamParser()
    frames = parser.feed(b"\x11\x22\x33" + protocol.encode_cmd_mode(3))
    assert len(frames) == 1
    assert frames[0][0] == protocol.TYPE_CMD_MODE
    assert parser.dropped_bytes == 3


def test_parser_bad_crc_drops_one_byte_and_recovers():
    bad = bytearray(protocol.encode_cmd_mode(2))
    bad[-1] ^= 0xFF
    parser = protocol.StreamParser()
    frames = parser.feed(bytes(bad) + protocol.encode_cmd_mode(3))
    assert len(frames) == 1
    assert frames[0][1] == struct.pack("<B", 3)
    assert parser.bad_crc == 1
    assert parser.dropped_bytes >= 1


def test_parser_bad_version_drops_one_byte_and_recovers():
    bad = protocol.SOF + bytes([0x02, 0x01, 0x01, 0x00, 0x03, 0x00, 0x00])
    parser = protocol.StreamParser()
    frames = parser.feed(bad + protocol.encode_cmd_mode(3))
    assert len(frames) == 1
    assert parser.bad_header >= 1


def test_parser_oversize_len_drops_one_byte_and_recovers():
    header = protocol.SOF + bytes([0x01, 0x01, 0x41, 0x00])  # LEN = 65
    parser = protocol.StreamParser()
    frames = parser.feed(header + b"\x00" * 70 + protocol.encode_cmd_mode(3))
    assert len(frames) == 1
    assert parser.bad_header >= 1


def test_parser_false_sof_does_not_swallow_real_frame():
    # A false SOF immediately followed by a complete real frame: dropping 1
    # byte (not 2, not the whole candidate) must find the real frame.
    real = protocol.encode_cmd_mode(4)
    parser = protocol.StreamParser()
    frames = parser.feed(protocol.SOF + real)
    assert len(frames) == 1
    assert frames[0][1] == struct.pack("<B", 4)


# ---------------------------------------------------------------------------
# Camera -> FLU
# ---------------------------------------------------------------------------


@pytest.mark.parametrize(
    "rot,expected",
    [
        (0, (-20, -30)),
        (90, (-30, 20)),
        (180, (20, 30)),
        (270, (30, -20)),
    ],
)
def test_cam_to_flu_cardinal_rotations(rot, expected):
    assert protocol.cam_to_flu(30, 20, rot) == expected


def test_cam_to_flu_default_is_zero_rotation():
    assert protocol.cam_to_flu(30, 20) == protocol.cam_to_flu(30, 20, 0)


def test_cam_to_flu_45_degrees():
    # 45 deg clockwise: sin=cos=sqrt(2)/2 => off_x=-(30+20)*.707=-35,
    # off_y=(-30+20)*.707=-7 (rounded half away from zero).
    assert protocol.cam_to_flu(30, 20, 45) == (-35, -7)


def test_cam_to_flu_clamps_int16():
    assert protocol.cam_to_flu(0, 100000) == (protocol.INT16_MIN, 0)


# ---------------------------------------------------------------------------
# Drop safety controller
# ---------------------------------------------------------------------------


def test_drop_accepts_valid_frame_once():
    safety = K230.DropSafetyController()
    accepted, reason = safety.handle_drop(1, K230.DROP_MAGIC1, K230.DROP_MAGIC2, 4)
    assert accepted is True
    assert reason == 0
    assert safety.dropped is True
    assert safety.drop_count == 1


def test_drop_rejects_bad_magic():
    safety = K230.DropSafetyController()
    accepted, reason = safety.handle_drop(1, 0x00, K230.DROP_MAGIC2, 4)
    assert (accepted, reason) == (False, K230.REJECT_BAD_MAGIC)


def test_drop_rejects_wrong_mode():
    safety = K230.DropSafetyController()
    accepted, reason = safety.handle_drop(1, K230.DROP_MAGIC1, K230.DROP_MAGIC2, 3)
    assert (accepted, reason) == (False, K230.REJECT_WRONG_MODE)


def test_drop_rejects_duplicate_action_id():
    safety = K230.DropSafetyController()
    assert safety.handle_drop(1, K230.DROP_MAGIC1, K230.DROP_MAGIC2, 4)[0] is True
    accepted, reason = safety.handle_drop(
        1, K230.DROP_MAGIC1, K230.DROP_MAGIC2, 4
    )
    assert (accepted, reason) == (False, K230.REJECT_DUPLICATE_ACTION_ID)


def test_drop_rejects_new_action_after_drop():
    safety = K230.DropSafetyController()
    assert safety.handle_drop(1, K230.DROP_MAGIC1, K230.DROP_MAGIC2, 4)[0] is True
    accepted, reason = safety.handle_drop(
        2, K230.DROP_MAGIC1, K230.DROP_MAGIC2, 4
    )
    assert (accepted, reason) == (False, K230.REJECT_ALREADY_DROPPED)


def test_drop_rejects_hardware_fault():
    safety = K230.DropSafetyController()
    safety.hw_fault = True
    accepted, reason = safety.handle_drop(1, K230.DROP_MAGIC1, K230.DROP_MAGIC2, 4)
    assert (accepted, reason) == (False, K230.REJECT_HW_FAULT)


def test_all_five_reject_reasons_are_distinct():
    reasons = {
        K230.REJECT_BAD_MAGIC,
        K230.REJECT_WRONG_MODE,
        K230.REJECT_ALREADY_DROPPED,
        K230.REJECT_DUPLICATE_ACTION_ID,
        K230.REJECT_HW_FAULT,
    }
    assert reasons == {1, 2, 3, 4, 5}


def test_reset_only_in_idle_with_correct_magic():
    safety = K230.DropSafetyController()
    safety.handle_drop(1, K230.DROP_MAGIC1, K230.DROP_MAGIC2, 4)
    safety.add_blacklist(10, 20)
    safety.led_on = True

    assert safety.handle_reset(1, K230.RESET_MAGIC1, K230.RESET_MAGIC2, 2) == (
        False,
        K230.REJECT_WRONG_MODE,
    )
    assert safety.handle_reset(1, K230.DROP_MAGIC1, K230.DROP_MAGIC2, 0) == (
        False,
        K230.REJECT_BAD_MAGIC,
    )
    assert safety.handle_reset(1, K230.RESET_MAGIC1, K230.RESET_MAGIC2, 0) == (
        True,
        0,
    )
    assert safety.dropped is False
    assert safety.led_on is False
    assert safety.blacklist == []
    assert safety.drop_count == 0


def test_blacklist_on_leaving_drop_and_flag_word():
    safety = K230.DropSafetyController()
    safety.update_flight_state(4, 120, 80, 100, True)
    assert safety.flags() & K230.FLAG_DROP_ARMED
    safety.handle_drop(5, K230.DROP_MAGIC1, K230.DROP_MAGIC2, 4)
    safety.update_flight_state(5, 120, 80, 100, True)
    assert safety.dropped is True
    assert safety.is_blacklisted(120, 80) is True
    assert safety.flags() & K230.FLAG_LED_ON == 0


# ---------------------------------------------------------------------------
# Cross-implementation interoperability
# ---------------------------------------------------------------------------


@pytest.mark.parametrize(
    "name,builder",
    [
        ("heartbeat", lambda p: p.encode_heartbeat()),
        ("cmd_mode", lambda p: p.encode_cmd_mode(4)),
        (
            "flight_state",
            lambda p: p.encode_cmd_flight_state(4, 100, 3, -25, 40, -90),
        ),
        ("cmd_drop", lambda p: p.encode_cmd_drop(7)),
        ("reset", lambda p: p.encode_cmd_reset_payload(7)),
        (
            "vision",
            lambda p: p.encode_vision_state(
                4, True, True, False, -37, 12, 100, 0x0021, 0x1234
            ),
        ),
        ("event", lambda p: p.encode_event(2, 7, 0)),
        ("status", lambda p: p.encode_status(25, 1, 2, 123456)),
    ],
)
def test_k230_proto_and_bridge_codec_are_byte_identical(name, builder):
    pi_frame = builder(protocol)
    k230_frame = builder(K230)
    assert pi_frame == k230_frame, f"{name} frames differ"


def test_cross_parser_accepts_other_implementation_frames():
    blob = b"".join(builder(protocol) for builder in VECTOR_CASES.values())
    pi_parser = protocol.StreamParser()
    k230_parser = K230.StreamParser()
    pi_frames = pi_parser.feed(blob)
    k230_frames = k230_parser.feed(blob)
    assert [(t, bytes(p)) for t, p in pi_frames] == [
        (t, bytes(p)) for t, p in k230_frames
    ]
    assert len(pi_frames) == len(VECTOR_CASES)


# ---------------------------------------------------------------------------
# Frozen vectors vs. the protocol document
# ---------------------------------------------------------------------------


def test_frozen_vectors_match_builders():
    assert set(protocol.TEST_VECTORS) == set(VECTOR_CASES)
    for name, builder in VECTOR_CASES.items():
        assert builder(protocol).hex(" ").upper() == protocol.TEST_VECTORS[name].upper()


def test_protocol_document_contains_every_frozen_vector():
    doc = _find_repo_file(
        Path("docs") / "protocols" / "K230_RPI_PROTOCOL_v4.md"
    ).read_text(encoding="utf-8")
    for name, vector in protocol.TEST_VECTORS.items():
        assert vector.upper() in doc.upper(), f"{name} vector missing from doc"
