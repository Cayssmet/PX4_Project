# -*- coding: utf-8 -*-
"""K230 <-> Raspberry Pi protocol v4 (pure MicroPython / CPython standard library).

This file is the K230-side reference implementation of
``docs/protocols/K230_RPI_PROTOCOL_v4.md``.  It deliberately uses only
``struct``, ``math`` and built-in containers so it can be copied unchanged to
a CanMV / MicroPython board:

    frame = [0xAA, 0x55] | VER=1 | TYPE | LEN(u16 LE) | PAYLOAD | CRC16(u16 LE)
    CRC-16/CCITT-FALSE (poly=0x1021, init=0xFFFF, no reflection, no xorout),
    covering VER..PAYLOAD (SOF excluded).

Do NOT add ``from __future__ import annotations``, dataclasses, typing or any
CPython-only syntax here.  ``k230_bridge/protocol.py`` is the independently
written Raspberry Pi implementation; the test suite asserts that the two
produce byte-identical frames.

Units on the wire are centimetres.  Body frame is FLU (x forward, y left).
The camera image is right/down, so use :func:`cam_to_flu` before sending.
"""

import math
import struct

# ---------------------------------------------------------------------------
# Frame layer
# ---------------------------------------------------------------------------

SOF = b"\xAA\x55"
VER = 1
MAX_PAYLOAD = 64

# Raspberry Pi -> K230
TYPE_HEARTBEAT = 0x00
TYPE_CMD_MODE = 0x01
TYPE_CMD_FLIGHT_STATE = 0x03
TYPE_CMD_DROP = 0x05
TYPE_CMD_RESET_PAYLOAD = 0x06

# K230 -> Raspberry Pi (HEARTBEAT shares 0x00; direction disambiguates it)
TYPE_VISION_STATE = 0x81
TYPE_EVENT = 0x82
TYPE_STATUS = 0x83

# Task modes, identical to VisionCommand.mode and k230/main.py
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

# CMD_FLIGHT_STATE.height_valid bits
HEIGHT_VALID = 0x01
HEIGHT_FROM_RANGE = 0x02

# VISION_STATE.flags, bit-for-bit identical to VisionState.msg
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

# EVENT.event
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

# EVENT.detail for DROP_REJECTED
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

# Magic words
DROP_MAGIC1 = 0xA5
DROP_MAGIC2 = 0x5A
RESET_MAGIC1 = 0x5A
RESET_MAGIC2 = 0xA5

# Payload formats / lengths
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

_INT16_MIN = -32768
_INT16_MAX = 32767


# ---------------------------------------------------------------------------
# CRC / frame build / stream parser
# ---------------------------------------------------------------------------


def crc16_ccitt_false(data):
    """CRC-16/CCITT-FALSE: poly=0x1021, init=0xFFFF, refin=false, xorout=0."""
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


def clamp_i16(value):
    value = int(value)
    if value > _INT16_MAX:
        return _INT16_MAX
    if value < _INT16_MIN:
        return _INT16_MIN
    return value


def build_frame(msg_type, payload=b"", ver=VER):
    """Build one wire frame.  Raises ValueError when payload is too long."""
    if payload is None:
        payload = b""
    if len(payload) > MAX_PAYLOAD:
        raise ValueError("payload too long: %d > %d" % (len(payload), MAX_PAYLOAD))
    body = struct.pack("<BBH", ver & 0xFF, msg_type & 0xFF, len(payload)) + payload
    crc = crc16_ccitt_false(body)
    return SOF + body + struct.pack("<H", crc)


class StreamParser(object):
    """Byte-stream parser with the v4 one-byte resynchronisation rule.

    A bad VER, a LEN above 64 or a CRC mismatch drops exactly one byte and
    keeps searching for the next ``0xAA 0x55``.  Feeding fragmented or
    concatenated frames is safe.
    """

    def __init__(self):
        self._buf = bytearray()
        self.dropped_bytes = 0
        self.bad_crc = 0
        self.bad_header = 0

    def reset(self):
        self._buf = bytearray()
        self.dropped_bytes = 0
        self.bad_crc = 0
        self.bad_header = 0

    def feed(self, data):
        """Feed bytes, return a list of ``(msg_type, payload_bytes)``."""
        if data:
            self._buf.extend(data)
        out = []
        while True:
            idx = self._buf.find(SOF)
            if idx < 0:
                # No SOF at all: keep only the last byte, it may be half a SOF.
                if len(self._buf) > 1:
                    self.dropped_bytes += len(self._buf) - 1
                    self._buf = self._buf[-1:]
                break
            if idx > 0:
                self.dropped_bytes += idx
                self._buf = self._buf[idx:]

            if len(self._buf) < 6:
                break
            ver, msg_type, length = struct.unpack("<BBH", bytes(self._buf[2:6]))

            if ver != VER or length > MAX_PAYLOAD:
                # Untrustworthy header: drop exactly one byte, then resync.
                self.bad_header += 1
                self.dropped_bytes += 1
                self._buf = self._buf[1:]
                continue

            total = 6 + length + 2
            if len(self._buf) < total:
                break  # wait for more bytes

            payload = bytes(self._buf[6:6 + length])
            got_crc = struct.unpack("<H", bytes(self._buf[6 + length:total]))[0]
            want_crc = crc16_ccitt_false(bytes(self._buf[2:6 + length]))
            if got_crc != want_crc:
                self.bad_crc += 1
                self.dropped_bytes += 1
                self._buf = self._buf[1:]
                continue

            out.append((msg_type, payload))
            self._buf = self._buf[total:]
        return out

    def pending_bytes(self):
        return len(self._buf)


# ---------------------------------------------------------------------------
# Camera image -> body FLU
# ---------------------------------------------------------------------------


def _round_cm(value):
    # Round half away from zero, deterministically for both CPython and
    # MicroPython (both may use banker's rounding in round()).
    if value >= 0:
        return int(value + 0.5)
    return int(value - 0.5)


# (sin, cos) for the four cardinal camera rotations.  Exact integers avoid
# 1e-16 residue from math.radians(90).
_CARDINAL_SIN_COS = {
    0: (0, 1),
    90: (1, 0),
    180: (0, -1),
    270: (-1, 0),
}


def cam_to_flu(err_x_right_cm, err_y_down_cm, cam_rot_deg=0):
    """Convert image offset (right+, down+) to body FLU offset (cm).

    ``cam_rot_deg`` is the clockwise mounting rotation of the camera as seen
    from above, relative to "image top points to the nose" (0 deg):

        0   : off_x = -down, off_y = -right
        90  : off_x = -right, off_y = +down
        180 : off_x = +down, off_y = +right
        270 : off_x = +right, off_y = -down

    Returns ``(off_x_cm, off_y_cm)`` as int16-clamped integers.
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


def encode_heartbeat():
    return build_frame(TYPE_HEARTBEAT, b"")


def encode_cmd_mode(mode):
    return build_frame(TYPE_CMD_MODE, struct.pack(FMT_CMD_MODE, mode & 0xFF))


def encode_cmd_flight_state(mode, height_cm, height_valid,
                            field_x_cm, field_y_cm, yaw_deg):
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


def encode_cmd_drop(action_id):
    payload = struct.pack(FMT_CMD_DROP, action_id & 0xFF,
                          DROP_MAGIC1, DROP_MAGIC2)
    return build_frame(TYPE_CMD_DROP, payload)


def encode_cmd_reset_payload(action_id):
    payload = struct.pack(FMT_CMD_RESET_PAYLOAD, action_id & 0xFF,
                          RESET_MAGIC1, RESET_MAGIC2)
    return build_frame(TYPE_CMD_RESET_PAYLOAD, payload)


def _check_len(payload, expected, name):
    if len(payload) != expected:
        raise ValueError("%s payload length %d != %d" %
                         (name, len(payload), expected))


def decode_heartbeat(payload):
    _check_len(payload, 0, "HEARTBEAT")
    return {}


def decode_cmd_mode(payload):
    _check_len(payload, LEN_CMD_MODE, "CMD_MODE")
    (mode,) = struct.unpack(FMT_CMD_MODE, payload)
    return {"mode": mode, "mode_name": MODE_NAMES.get(mode, "?%d" % mode)}


def decode_cmd_flight_state(payload):
    _check_len(payload, LEN_CMD_FLIGHT_STATE, "CMD_FLIGHT_STATE")
    (mode, height_cm, height_valid, field_x_cm, field_y_cm,
     yaw_deg) = struct.unpack(FMT_CMD_FLIGHT_STATE, payload)
    return {
        "mode": mode,
        "mode_name": MODE_NAMES.get(mode, "?%d" % mode),
        "height_cm": height_cm,
        "height_valid": height_valid,
        "height_ok": bool(height_valid & HEIGHT_VALID),
        "height_from_range": bool(height_valid & HEIGHT_FROM_RANGE),
        "field_x_cm": field_x_cm,
        "field_y_cm": field_y_cm,
        "yaw_deg": yaw_deg,
    }


def decode_cmd_drop(payload):
    _check_len(payload, LEN_CMD_DROP, "CMD_DROP")
    action_id, magic1, magic2 = struct.unpack(FMT_CMD_DROP, payload)
    return {
        "action_id": action_id,
        "magic1": magic1,
        "magic2": magic2,
        "magic_ok": magic1 == DROP_MAGIC1 and magic2 == DROP_MAGIC2,
    }


def decode_cmd_reset_payload(payload):
    _check_len(payload, LEN_CMD_RESET_PAYLOAD, "CMD_RESET_PAYLOAD")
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


def encode_vision_state(mode, found, confirmed, dropped,
                        off_x_cm, off_y_cm, height_cm, flags, seq):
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


def encode_event(event, action_id=0, detail=0):
    payload = struct.pack(FMT_EVENT, event & 0xFF, action_id & 0xFF,
                          detail & 0xFFFF)
    return build_frame(TYPE_EVENT, payload)


def encode_status(fps, drop_count, bad_crc, uptime_ms):
    payload = struct.pack(FMT_STATUS, fps & 0xFF, drop_count & 0xFF,
                          bad_crc & 0xFFFF, uptime_ms & 0xFFFFFFFF)
    return build_frame(TYPE_STATUS, payload)


def decode_vision_state(payload):
    _check_len(payload, LEN_VISION_STATE, "VISION_STATE")
    (mode, found, confirmed, dropped, off_x_cm, off_y_cm, height_cm,
     flags, seq) = struct.unpack(FMT_VISION_STATE, payload)
    return {
        "mode": mode,
        "mode_name": MODE_NAMES.get(mode, "?%d" % mode),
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


def decode_event(payload):
    _check_len(payload, LEN_EVENT, "EVENT")
    event, action_id, detail = struct.unpack(FMT_EVENT, payload)
    return {
        "event": event,
        "event_name": EVENT_NAMES.get(event, "?%d" % event),
        "action_id": action_id,
        "detail": detail,
        "reason_name": REJECT_REASON_NAMES.get(detail, ""),
    }


def decode_status(payload):
    _check_len(payload, LEN_STATUS, "STATUS")
    fps, drop_count, bad_crc, uptime_ms = struct.unpack(FMT_STATUS, payload)
    return {
        "fps": fps,
        "drop_count": drop_count,
        "bad_crc": bad_crc,
        "uptime_ms": uptime_ms,
    }


# ---------------------------------------------------------------------------
# Generic dispatch
# ---------------------------------------------------------------------------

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


def decode_downlink(msg_type, payload):
    decoder = _DOWNLINK_DECODERS.get(msg_type)
    if decoder is None:
        raise ValueError("unknown downlink type 0x%02X" % msg_type)
    return decoder(payload)


def decode_uplink(msg_type, payload):
    decoder = _UPLINK_DECODERS.get(msg_type)
    if decoder is None:
        raise ValueError("unknown uplink type 0x%02X" % msg_type)
    return decoder(payload)


# ---------------------------------------------------------------------------
# Drop / reset safety controller
# ---------------------------------------------------------------------------


class DropSafetyController(object):
    """Two-magic, mode, action-id and IDLE-reset safety for the solenoid.

    ``BENCH_SELF_DROP`` is False by default: the K230 must never release the
    magnet on its own.  Only a valid ``CMD_DROP`` from the Raspberry Pi may
    do that.

    ``handle_drop()`` returns ``(accepted, reason)``:

      * first valid frame for a new action id -> ``(True, 0)``, hardware is
        allowed to release and the caller must send 3 x DROP_DONE;
      * duplicate retransmission of the last action id -> ``(False,
        REJECT_DUPLICATE_ACTION_ID)``.  The caller may re-send DROP_DONE
        when ``controller.dropped`` is already true (idempotent re-ack);
      * any other invalid case -> ``(False, reason)`` and the caller sends
        DROP_REJECTED with that reason.

    The check order is magic -> hardware fault -> mode -> duplicate ->
    already dropped.  That order keeps retransmissions of one action id
    distinguishable from a genuinely new drop attempt after a drop.
    """

    def __init__(self, self_drop_enabled=False, blacklist_radius_cm=80):
        self.self_drop_enabled = bool(self_drop_enabled)
        self.dropped = False
        self.drop_count = 0
        self.last_action_id = None
        self.processed_action_ids = []
        self.blacklist = []
        self.blacklist_radius_cm = int(blacklist_radius_cm)
        self.hw_fault = False
        self.led_on = False
        self.mode = MODE_IDLE
        self.field_x_cm = 0
        self.field_y_cm = 0
        self.height_cm = 180
        self.height_valid = False

    # -- blacklist ---------------------------------------------------------

    def add_blacklist(self, x_cm, y_cm):
        self.blacklist.append((int(x_cm), int(y_cm)))

    def clear_blacklist(self):
        self.blacklist = []

    def is_blacklisted(self, x_cm, y_cm):
        limit = self.blacklist_radius_cm * self.blacklist_radius_cm
        for bx, by in self.blacklist:
            dx = x_cm - bx
            dy = y_cm - by
            if dx * dx + dy * dy <= limit:
                return True
        return False

    # -- flight state ------------------------------------------------------

    def update_flight_state(self, mode, field_x_cm=0, field_y_cm=0,
                            height_cm=180, height_valid=False):
        """Track mode/height; blacklist the drop point when leaving DROP."""
        old_mode = self.mode
        self.mode = int(mode)
        self.field_x_cm = int(field_x_cm)
        self.field_y_cm = int(field_y_cm)
        if height_valid and height_cm > 0:
            self.height_cm = int(height_cm)
        self.height_valid = bool(height_valid)
        if old_mode == MODE_DROP and self.mode != MODE_DROP and self.dropped:
            self.add_blacklist(self.field_x_cm, self.field_y_cm)
            # Keep `dropped` true: only CMD_RESET_PAYLOAD / handle_reset()
            # may re-arm the solenoid for a new mission.

    # -- commands ----------------------------------------------------------

    def handle_drop(self, action_id, magic1, magic2, mode):
        action_id = int(action_id) & 0xFF
        if magic1 != DROP_MAGIC1 or magic2 != DROP_MAGIC2:
            return False, REJECT_BAD_MAGIC
        if self.hw_fault:
            return False, REJECT_HW_FAULT
        if int(mode) != MODE_DROP:
            return False, REJECT_WRONG_MODE
        if action_id in self.processed_action_ids:
            return False, REJECT_DUPLICATE_ACTION_ID
        if self.dropped:
            return False, REJECT_ALREADY_DROPPED
        if self.self_drop_enabled:
            # Bench marker only: even in bench mode a valid CMD_DROP is
            # required.  Never release the magnet from this branch.
            pass

        self.dropped = True
        self.drop_count += 1
        self.last_action_id = action_id
        self.processed_action_ids.append(action_id)
        self.led_on = False
        return True, 0

    def handle_reset(self, action_id, magic1, magic2, mode):
        """Reset only in MODE_IDLE with the 0x5A 0xA5 reset magic."""
        if magic1 != RESET_MAGIC1 or magic2 != RESET_MAGIC2:
            return False, REJECT_BAD_MAGIC
        if int(mode) != MODE_IDLE:
            return False, REJECT_WRONG_MODE
        self.dropped = False
        self.drop_count = 0
        self.last_action_id = None
        self.processed_action_ids = []
        self.clear_blacklist()
        self.led_on = False
        self.hw_fault = False
        return True, 0

    def flags(self, aligned=False, lost=False, pad_target=False,
              over_rate=False):
        """Build the VISION_STATE.flags word for the current controller state."""
        value = 0
        if aligned:
            value |= FLAG_ALIGNED
        if lost:
            value |= FLAG_LOST
        if not self.height_valid:
            value |= FLAG_HEIGHT_FIXED
        if self.led_on:
            value |= FLAG_LED_ON
        if pad_target:
            value |= FLAG_PAD_TARGET
        if self.mode == MODE_DROP and not self.dropped:
            value |= FLAG_DROP_ARMED
        if over_rate:
            value |= FLAG_OVER_RATE
        return value
