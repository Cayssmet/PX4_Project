"""K230 <-> Raspberry Pi protocol v4 codec for the Raspberry Pi bridge.

This is the **independent** Raspberry Pi implementation of
``docs/protocols/K230_RPI_PROTOCOL_v4.md``.  It must stay byte-for-byte
compatible with ``k230/k230_proto.py`` (the CanMV side); the unit tests load
both modules and compare their output.

Wire frame (all little-endian)::

    AA 55 | VER=1 | TYPE | LEN(u16) | PAYLOAD | CRC16(u16)
    CRC-16/CCITT-FALSE over VER..PAYLOAD (SOF excluded)

No ROS imports here: this module is pure standard library and is safe to run
on a laptop.
"""

from __future__ import annotations

import math
import struct
from typing import Dict, List, Tuple

SOF = b"\xAA\x55"
VER = 1
MAX_PAYLOAD = 64

# Raspberry Pi -> K230
TYPE_HEARTBEAT = 0x00
TYPE_CMD_MODE = 0x01
TYPE_CMD_FLIGHT_STATE = 0x03
TYPE_CMD_DROP = 0x05
TYPE_CMD_RESET_PAYLOAD = 0x06

# K230 -> Raspberry Pi (HEARTBEAT shares 0x00; the direction disambiguates it)
TYPE_VISION_STATE = 0x81
TYPE_EVENT = 0x82
TYPE_STATUS = 0x83

MODE_IDLE = 0
MODE_TAKEOFF = 1
MODE_PATROL = 2
MODE_APPROACH = 3
MODE_DROP = 4
MODE_RETURN = 5
MODE_LAND = 6

MODE_NAMES = {
    MODE_IDLE: "IDLE",
    MODE_TAKEOFF: "TAKEOFF",
    MODE_PATROL: "PATROL",
    MODE_APPROACH: "APPROACH",
    MODE_DROP: "DROP",
    MODE_RETURN: "RETURN",
    MODE_LAND: "LAND",
}
VALID_MODES = frozenset(MODE_NAMES)

HEIGHT_VALID = 0x01
HEIGHT_FROM_RANGE = 0x02

FLAG_ALIGNED = 0x0001
FLAG_LOST = 0x0002
FLAG_HEIGHT_FIXED = 0x0004
FLAG_LED_ON = 0x0008
FLAG_PAD_TARGET = 0x0010
FLAG_DROP_ARMED = 0x0020
FLAG_OVER_RATE = 0x0040

FLAG_NAMES = {
    FLAG_ALIGNED: "ALIGNED",
    FLAG_LOST: "LOST",
    FLAG_HEIGHT_FIXED: "HEIGHT_FIXED",
    FLAG_LED_ON: "LED_ON",
    FLAG_PAD_TARGET: "PAD_TARGET",
    FLAG_DROP_ARMED: "DROP_ARMED",
    FLAG_OVER_RATE: "OVER_RATE",
}

EVENT_FIRE_CONFIRMED = 1
EVENT_DROP_DONE = 2
EVENT_DROP_REJECTED = 3
EVENT_PAD_ALIGNED = 4
EVENT_ERROR = 5

EVENT_NAMES = {
    EVENT_FIRE_CONFIRMED: "FIRE_CONFIRMED",
    EVENT_DROP_DONE: "DROP_DONE",
    EVENT_DROP_REJECTED: "DROP_REJECTED",
    EVENT_PAD_ALIGNED: "PAD_ALIGNED",
    EVENT_ERROR: "ERROR",
}

REJECT_BAD_MAGIC = 1
REJECT_WRONG_MODE = 2
REJECT_ALREADY_DROPPED = 3
REJECT_DUPLICATE_ACTION_ID = 4
REJECT_HW_FAULT = 5

REJECT_REASON_NAMES = {
    REJECT_BAD_MAGIC: "BAD_MAGIC",
    REJECT_WRONG_MODE: "WRONG_MODE",
    REJECT_ALREADY_DROPPED: "ALREADY_DROPPED",
    REJECT_DUPLICATE_ACTION_ID: "DUPLICATE_ACTION_ID",
    REJECT_HW_FAULT: "HW_FAULT",
}

DROP_MAGIC1 = 0xA5
DROP_MAGIC2 = 0x5A
RESET_MAGIC1 = 0x5A
RESET_MAGIC2 = 0xA5

FMT_CMD_MODE = "<B"
FMT_CMD_FLIGHT_STATE = "<BhBhhh"
FMT_CMD_DROP = "<BBB"
FMT_CMD_RESET_PAYLOAD = "<BBB"
FMT_VISION_STATE = "<BBBBhhhHH"
FMT_EVENT = "<BBH"
FMT_STATUS = "<BBHI"

LEN_CMD_MODE = 1
LEN_CMD_FLIGHT_STATE = 10
LEN_CMD_DROP = 3
LEN_CMD_RESET_PAYLOAD = 3
LEN_VISION_STATE = 14
LEN_EVENT = 4
LEN_STATUS = 8

INT16_MIN = -32768
INT16_MAX = 32767


class ProtocolError(ValueError):
    """Malformed payload or unknown message type."""


# ---------------------------------------------------------------------------
# CRC / frame build / stream parser
# ---------------------------------------------------------------------------


def crc16_ccitt_false(data: bytes) -> int:
    """poly=0x1021, init=0xFFFF, refin=false, refout=false, xorout=0x0000."""
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


def clamp_i16(value: int) -> int:
    value = int(value)
    if value > INT16_MAX:
        return INT16_MAX
    if value < INT16_MIN:
        return INT16_MIN
    return value


def build_frame(msg_type: int, payload: bytes = b"", ver: int = VER) -> bytes:
    if payload is None:
        payload = b""
    if len(payload) > MAX_PAYLOAD:
        raise ProtocolError(
            f"payload too long: {len(payload)} > {MAX_PAYLOAD}"
        )
    body = struct.pack("<BBH", ver & 0xFF, msg_type & 0xFF, len(payload)) + payload
    crc = crc16_ccitt_false(body)
    return SOF + body + struct.pack("<H", crc)


def decode_frame(data: bytes) -> Tuple[int, bytes]:
    """Decode exactly one frame (used by tests and diagnostics)."""
    if len(data) < 8:
        raise ProtocolError("frame shorter than header+CRC")
    if data[:2] != SOF:
        raise ProtocolError("bad SOF")
    ver, msg_type, length = struct.unpack_from("<BBH", data, 2)
    if ver != VER:
        raise ProtocolError(f"bad VER {ver}")
    if length > MAX_PAYLOAD:
        raise ProtocolError(f"bad LEN {length}")
    total = 6 + length + 2
    if len(data) != total:
        raise ProtocolError(f"frame length {len(data)} != {total}")
    payload = bytes(data[6:6 + length])
    got_crc = struct.unpack_from("<H", data, 6 + length)[0]
    want_crc = crc16_ccitt_false(bytes(data[2:6 + length]))
    if got_crc != want_crc:
        raise ProtocolError(
            f"bad CRC 0x{got_crc:04X} != 0x{want_crc:04X}"
        )
    return msg_type, payload


class StreamParser:
    """Incremental parser with the mandatory one-byte resynchronisation rule.

    On ``VER != 1``, ``LEN > 64`` or a CRC mismatch exactly **one** byte is
    dropped before searching for the next SOF.  That prevents a false SOF from
    swallowing a real frame that starts one byte later.
    """

    def __init__(self) -> None:
        self._buf = bytearray()
        self.dropped_bytes = 0
        self.bad_crc = 0
        self.bad_header = 0

    def reset(self) -> None:
        self._buf.clear()
        self.dropped_bytes = 0
        self.bad_crc = 0
        self.bad_header = 0

    @property
    def pending_bytes(self) -> int:
        return len(self._buf)

    def feed(self, data: bytes) -> List[Tuple[int, bytes]]:
        self._buf.extend(data)
        out: List[Tuple[int, bytes]] = []
        while True:
            idx = self._buf.find(SOF)
            if idx < 0:
                if len(self._buf) > 1:
                    self.dropped_bytes += len(self._buf) - 1
                    del self._buf[:-1]
                break
            if idx > 0:
                self.dropped_bytes += idx
                del self._buf[:idx]

            if len(self._buf) < 6:
                break
            ver, msg_type, length = struct.unpack_from("<BBH", self._buf, 2)
            if ver != VER or length > MAX_PAYLOAD:
                self.bad_header += 1
                self.dropped_bytes += 1
                del self._buf[:1]
                continue

            total = 6 + length + 2
            if len(self._buf) < total:
                break

            payload = bytes(self._buf[6:6 + length])
            got_crc = struct.unpack_from("<H", self._buf, 6 + length)[0]
            want_crc = crc16_ccitt_false(bytes(self._buf[2:6 + length]))
            if got_crc != want_crc:
                self.bad_crc += 1
                self.dropped_bytes += 1
                del self._buf[:1]
                continue

            out.append((msg_type, payload))
            del self._buf[:total]
        return out


# ---------------------------------------------------------------------------
# Camera image -> body FLU
# ---------------------------------------------------------------------------


def _round_cm(value: float) -> int:
    if value >= 0:
        return int(value + 0.5)
    return int(value - 0.5)


_CARDINAL_SIN_COS = {
    0: (0, 1),
    90: (1, 0),
    180: (0, -1),
    270: (-1, 0),
}


def cam_to_flu(
    err_x_right_cm: float, err_y_down_cm: float, cam_rot_deg: int = 0
) -> Tuple[int, int]:
    """Image (right+, down+) -> body FLU (forward+, left+) in cm.

    At 0 deg the image top points to the nose, so::

        0   : off_x = -down, off_y = -right
        90  : off_x = -right, off_y = +down
        180 : off_x = +down, off_y = +right
        270 : off_x = +right, off_y = -down
    """
    deg = int(cam_rot_deg) % 360
    if deg in _CARDINAL_SIN_COS:
        sin_t, cos_t = _CARDINAL_SIN_COS[deg]
    else:
        rad = math.radians(deg)
        sin_t = math.sin(rad)
        cos_t = math.cos(rad)
    ex = float(err_x_right_cm)
    ey = float(err_y_down_cm)
    off_x = -ex * sin_t - ey * cos_t
    off_y = -ex * cos_t + ey * sin_t
    return clamp_i16(_round_cm(off_x)), clamp_i16(_round_cm(off_y))


# ---------------------------------------------------------------------------
# Downlink: Raspberry Pi -> K230
# ---------------------------------------------------------------------------


def encode_heartbeat() -> bytes:
    return build_frame(TYPE_HEARTBEAT, b"")


def encode_cmd_mode(mode: int) -> bytes:
    return build_frame(TYPE_CMD_MODE, struct.pack(FMT_CMD_MODE, mode & 0xFF))


def encode_cmd_flight_state(
    mode: int,
    height_cm: int,
    height_valid: int,
    field_x_cm: int,
    field_y_cm: int,
    yaw_deg: int,
) -> bytes:
    payload = struct.pack(
        FMT_CMD_FLIGHT_STATE,
        mode & 0xFF,
        clamp_i16(height_cm),
        height_valid & 0xFF,
        clamp_i16(field_x_cm),
        clamp_i16(field_y_cm),
        clamp_i16(yaw_deg),
    )
    return build_frame(TYPE_CMD_FLIGHT_STATE, payload)


def encode_cmd_drop(action_id: int) -> bytes:
    return build_frame(
        TYPE_CMD_DROP,
        struct.pack(FMT_CMD_DROP, action_id & 0xFF, DROP_MAGIC1, DROP_MAGIC2),
    )


def encode_cmd_reset_payload(action_id: int) -> bytes:
    return build_frame(
        TYPE_CMD_RESET_PAYLOAD,
        struct.pack(
            FMT_CMD_RESET_PAYLOAD, action_id & 0xFF, RESET_MAGIC1, RESET_MAGIC2
        ),
    )


def _expect(payload: bytes, expected: int, name: str) -> None:
    if len(payload) != expected:
        raise ProtocolError(
            f"{name} payload length {len(payload)} != {expected}"
        )


def decode_heartbeat(payload: bytes) -> Dict[str, object]:
    _expect(payload, 0, "HEARTBEAT")
    return {}


def decode_cmd_mode(payload: bytes) -> Dict[str, object]:
    _expect(payload, LEN_CMD_MODE, "CMD_MODE")
    (mode,) = struct.unpack(FMT_CMD_MODE, payload)
    return {"mode": mode, "mode_name": MODE_NAMES.get(mode, f"?{mode}")}


def decode_cmd_flight_state(payload: bytes) -> Dict[str, object]:
    _expect(payload, LEN_CMD_FLIGHT_STATE, "CMD_FLIGHT_STATE")
    (
        mode,
        height_cm,
        height_valid,
        field_x_cm,
        field_y_cm,
        yaw_deg,
    ) = struct.unpack(FMT_CMD_FLIGHT_STATE, payload)
    return {
        "mode": mode,
        "mode_name": MODE_NAMES.get(mode, f"?{mode}"),
        "height_cm": height_cm,
        "height_valid": height_valid,
        "height_ok": bool(height_valid & HEIGHT_VALID),
        "height_from_range": bool(height_valid & HEIGHT_FROM_RANGE),
        "field_x_cm": field_x_cm,
        "field_y_cm": field_y_cm,
        "yaw_deg": yaw_deg,
    }


def decode_cmd_drop(payload: bytes) -> Dict[str, object]:
    _expect(payload, LEN_CMD_DROP, "CMD_DROP")
    action_id, magic1, magic2 = struct.unpack(FMT_CMD_DROP, payload)
    return {
        "action_id": action_id,
        "magic1": magic1,
        "magic2": magic2,
        "magic_ok": magic1 == DROP_MAGIC1 and magic2 == DROP_MAGIC2,
    }


def decode_cmd_reset_payload(payload: bytes) -> Dict[str, object]:
    _expect(payload, LEN_CMD_RESET_PAYLOAD, "CMD_RESET_PAYLOAD")
    action_id, magic1, magic2 = struct.unpack(FMT_CMD_RESET_PAYLOAD, payload)
    return {
        "action_id": action_id,
        "magic1": magic1,
        "magic2": magic2,
        "magic_ok": magic1 == RESET_MAGIC1 and magic2 == RESET_MAGIC2,
    }


# ---------------------------------------------------------------------------
# Uplink: K230 -> Raspberry Pi
# ---------------------------------------------------------------------------


def encode_vision_state(
    mode: int,
    found: bool,
    confirmed: bool,
    dropped: bool,
    off_x_cm: int,
    off_y_cm: int,
    height_cm: int,
    flags: int,
    seq: int,
) -> bytes:
    payload = struct.pack(
        FMT_VISION_STATE,
        mode & 0xFF,
        1 if found else 0,
        1 if confirmed else 0,
        1 if dropped else 0,
        clamp_i16(off_x_cm),
        clamp_i16(off_y_cm),
        clamp_i16(height_cm),
        flags & 0xFFFF,
        seq & 0xFFFF,
    )
    return build_frame(TYPE_VISION_STATE, payload)


def encode_event(event: int, action_id: int = 0, detail: int = 0) -> bytes:
    return build_frame(
        TYPE_EVENT,
        struct.pack(FMT_EVENT, event & 0xFF, action_id & 0xFF, detail & 0xFFFF),
    )


def encode_status(
    fps: int, drop_count: int, bad_crc: int, uptime_ms: int
) -> bytes:
    return build_frame(
        TYPE_STATUS,
        struct.pack(
            FMT_STATUS,
            fps & 0xFF,
            drop_count & 0xFF,
            bad_crc & 0xFFFF,
            uptime_ms & 0xFFFFFFFF,
        ),
    )


def decode_vision_state(payload: bytes) -> Dict[str, object]:
    _expect(payload, LEN_VISION_STATE, "VISION_STATE")
    (
        mode,
        found,
        confirmed,
        dropped,
        off_x_cm,
        off_y_cm,
        height_cm,
        flags,
        seq,
    ) = struct.unpack(FMT_VISION_STATE, payload)
    return {
        "mode": mode,
        "mode_name": MODE_NAMES.get(mode, f"?{mode}"),
        "found": bool(found),
        "confirmed": bool(confirmed),
        "dropped": bool(dropped),
        "off_x_cm": off_x_cm,
        "off_y_cm": off_y_cm,
        "height_cm": height_cm,
        "flags": flags,
        "seq": seq,
        "aligned": bool(flags & FLAG_ALIGNED),
        "lost": bool(flags & FLAG_LOST),
        "height_fixed": bool(flags & FLAG_HEIGHT_FIXED),
        "led_on": bool(flags & FLAG_LED_ON),
        "pad_target": bool(flags & FLAG_PAD_TARGET),
        "drop_armed": bool(flags & FLAG_DROP_ARMED),
        "over_rate": bool(flags & FLAG_OVER_RATE),
    }


def decode_event(payload: bytes) -> Dict[str, object]:
    _expect(payload, LEN_EVENT, "EVENT")
    event, action_id, detail = struct.unpack(FMT_EVENT, payload)
    return {
        "event": event,
        "event_name": EVENT_NAMES.get(event, f"?{event}"),
        "action_id": action_id,
        "detail": detail,
        "reason_name": REJECT_REASON_NAMES.get(detail, ""),
    }


def decode_status(payload: bytes) -> Dict[str, object]:
    _expect(payload, LEN_STATUS, "STATUS")
    fps, drop_count, bad_crc, uptime_ms = struct.unpack(FMT_STATUS, payload)
    return {
        "fps": fps,
        "drop_count": drop_count,
        "bad_crc": bad_crc,
        "uptime_ms": uptime_ms,
    }


_DOWNLINK_DECODERS = {
    TYPE_HEARTBEAT: decode_heartbeat,
    TYPE_CMD_MODE: decode_cmd_mode,
    TYPE_CMD_FLIGHT_STATE: decode_cmd_flight_state,
    TYPE_CMD_DROP: decode_cmd_drop,
    TYPE_CMD_RESET_PAYLOAD: decode_cmd_reset_payload,
}

_UPLINK_DECODERS = {
    TYPE_HEARTBEAT: decode_heartbeat,
    TYPE_VISION_STATE: decode_vision_state,
    TYPE_EVENT: decode_event,
    TYPE_STATUS: decode_status,
}


def decode_downlink(msg_type: int, payload: bytes) -> Dict[str, object]:
    decoder = _DOWNLINK_DECODERS.get(msg_type)
    if decoder is None:
        raise ProtocolError(f"unknown downlink type 0x{msg_type:02X}")
    return decoder(payload)


def decode_uplink(msg_type: int, payload: bytes) -> Dict[str, object]:
    decoder = _UPLINK_DECODERS.get(msg_type)
    if decoder is None:
        raise ProtocolError(f"unknown uplink type 0x{msg_type:02X}")
    return decoder(payload)


# ---------------------------------------------------------------------------
# Frozen byte vectors (generated by this module; asserted against the docs)
# ---------------------------------------------------------------------------

# Filled by the implementation and verified against the protocol document.
TEST_VECTORS: Dict[str, str] = {
    "heartbeat": "AA 55 01 00 00 00 74 F2",
    "cmd_mode_4": "AA 55 01 01 01 00 04 5D BA",
    "flight_state": (
        "AA 55 01 03 0A 00 04 64 00 03 E7 FF 28 00 A6 FF E2 13"
    ),
    "cmd_drop_7": "AA 55 01 05 03 00 07 A5 5A D8 78",
    "reset_7": "AA 55 01 06 03 00 07 5A A5 37 AB",
    "vision_state": (
        "AA 55 01 81 0E 00 04 01 01 00 DB FF 0C 00 64 00 21 00 34 12 2A B8"
    ),
    "event_drop_done": "AA 55 01 82 04 00 02 07 00 00 AE D3",
    "status": "AA 55 01 83 08 00 19 01 02 00 40 E2 01 00 F7 F8",
}
