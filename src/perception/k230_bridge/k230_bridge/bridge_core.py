"""Pure-Python K230 bridge business logic (no ``rclpy`` dependency).

The ROS node is a thin wrapper around :class:`BridgeCore`.  Everything that is
worth testing lives here:

* 2 Hz ``HEARTBEAT`` and 10 Hz ``CMD_FLIGHT_STATE``;
* two immediate ``CMD_MODE`` frames on every mode transition;
* drop authorization edge detection, per-``action_id`` de-duplication and the
  3-frame ``CMD_DROP`` burst;
* 1 s link timeout -> ``online=False`` vision state;
* ``VISION_STATE`` -> ``VisionState`` field mapping (cm -> m);
* event de-duplication (K230 repeats each event 3x, 50 ms apart) and counters.

The class only needs a ``send`` callable and (optionally) a transport with
``read``/``write``.  It knows nothing about ROS message classes.
"""

from __future__ import annotations

import math
import time
from collections import deque
from dataclasses import dataclass
from typing import Callable, Deque, Dict, List, Optional, Tuple

from k230_bridge import protocol
from k230_bridge.transport import Transport, TransportError


@dataclass
class BridgeConfig:
    """Timing and safety knobs.  Defaults match the frozen v4 document."""

    link_timeout_s: float = 1.0
    heartbeat_period_s: float = 0.5
    flight_state_period_s: float = 0.1
    offline_report_period_s: float = 1.0
    event_dedup_s: float = 1.0
    drop_burst_count: int = 3
    reset_burst_count: int = 3
    height_from_range: bool = False
    min_height_cm: int = 5
    max_height_cm: int = 5000


@dataclass
class CommandState:
    mode: int = protocol.MODE_IDLE
    height_cm: int = 0
    height_valid: int = 0
    field_x_cm: int = 0
    field_y_cm: int = 0
    yaw_deg: int = 0
    drop_authorized: bool = False
    action_id: int = 0


def _safe_round(value: float) -> int:
    if value >= 0:
        return int(value + 0.5)
    return int(value - 0.5)


def _normalise_yaw(value: float) -> int:
    try:
        value = float(value)
    except (TypeError, ValueError):
        return 0
    if not math.isfinite(value):
        return 0
    # [-180, 180); 180 and -180 are equivalent for a heading.
    wrapped = (value + 180.0) % 360.0 - 180.0
    return protocol.clamp_i16(_safe_round(wrapped))


class BridgeCore:
    """Deterministic state machine for one K230 link."""

    def __init__(
        self,
        send: Optional[Callable[[bytes], None]] = None,
        config: Optional[BridgeConfig] = None,
        transport: Optional[Transport] = None,
    ) -> None:
        self.config = config or BridgeConfig()
        self._send_cb = send
        self._transport = transport
        self.parser = protocol.StreamParser()
        self.command = CommandState()

        self._last_rx_time: Optional[float] = None
        self._last_heartbeat_tx: Optional[float] = None
        self._last_flight_tx: Optional[float] = None
        self._last_offline_report: Optional[float] = None
        self.online = False

        self._last_mode: Optional[int] = None
        self._drop_authorized_prev = False
        self._last_authorized_action_id: Optional[int] = None
        self._sent_action_ids: set[int] = set()

        self._last_event_key: Optional[Tuple[int, int, int]] = None
        self._last_event_time: Optional[float] = None
        self._event_times: Dict[Tuple[int, int, int], float] = {}

        self._state_cb: Optional[Callable[[Dict[str, object]], None]] = None

        self.last_state: Optional[Dict[str, object]] = None
        self.last_event: Optional[Dict[str, object]] = None
        self.last_status: Optional[Dict[str, object]] = None

        self.sent_frames: Deque[bytes] = deque(maxlen=256)
        self.stats: Dict[str, int] = {
            "frames_tx": 0,
            "frames_rx": 0,
            "bytes_rx": 0,
            "bad_crc": 0,
            "bad_header": 0,
            "decode_errors": 0,
            "unknown_frames": 0,
            "tx_errors": 0,
            "transport_errors": 0,
            "link_up": 0,
            "link_down": 0,
            "offline_reports": 0,
            "mode_bursts": 0,
            "drop_bursts": 0,
            "drop_duplicate_skipped": 0,
            "reset_bursts": 0,
            "events_rx": 0,
            "events_duplicate": 0,
            "drop_done": 0,
            "drop_rejected": 0,
            "fire_confirmed": 0,
            "pad_aligned": 0,
            "k230_errors": 0,
            "reject_bad_magic": 0,
            "reject_wrong_mode": 0,
            "reject_already_dropped": 0,
            "reject_duplicate_action_id": 0,
            "reject_hw_fault": 0,
        }
        self._reject_counter = {
            protocol.REJECT_BAD_MAGIC: "reject_bad_magic",
            protocol.REJECT_WRONG_MODE: "reject_wrong_mode",
            protocol.REJECT_ALREADY_DROPPED: "reject_already_dropped",
            protocol.REJECT_DUPLICATE_ACTION_ID: "reject_duplicate_action_id",
            protocol.REJECT_HW_FAULT: "reject_hw_fault",
        }

    # ------------------------------------------------------------------
    # Wiring
    # ------------------------------------------------------------------

    def set_send_callback(self, send: Optional[Callable[[bytes], None]]) -> None:
        self._send_cb = send

    def set_state_callback(
        self, callback: Optional[Callable[[Dict[str, object]], None]]
    ) -> None:
        self._state_cb = callback

    def attach_transport(self, transport: Optional[Transport]) -> None:
        self._transport = transport

    def close(self) -> None:
        transport, self._transport = self._transport, None
        if transport is not None:
            try:
                transport.close()
            except Exception:
                pass

    # ------------------------------------------------------------------
    # Low-level I/O
    # ------------------------------------------------------------------

    def _send(self, frame: bytes) -> bool:
        self.stats["frames_tx"] += 1
        self.sent_frames.append(frame)
        try:
            if self._send_cb is not None:
                self._send_cb(frame)
            elif self._transport is not None:
                self._transport.write(frame)
            return True
        except (TransportError, OSError, ValueError) as exc:
            self.stats["tx_errors"] += 1
            _ = exc
            return False

    def send_frame(self, frame: bytes) -> bool:
        """Public hook for diagnostics/tests."""
        return self._send(frame)

    def poll(self, timeout_s: float = 0.0) -> List[Tuple[int, bytes]]:
        """Read at most one chunk from the transport and process it."""
        if self._transport is None:
            return []
        try:
            data = self._transport.read(timeout_s)
        except TransportError:
            self.stats["transport_errors"] += 1
            return []
        if not data:
            return []
        return self.feed_bytes(data)

    def feed_bytes(
        self, data: bytes, now_s: Optional[float] = None
    ) -> List[Tuple[int, bytes]]:
        """Feed received bytes; returns the frames parsed from this chunk."""
        now = time.monotonic() if now_s is None else float(now_s)
        self.stats["bytes_rx"] += len(data)
        frames = self.parser.feed(data)
        self.stats["frames_rx"] += len(frames)
        self.stats["bad_crc"] = int(self.parser.bad_crc)
        self.stats["bad_header"] = int(self.parser.bad_header)
        for msg_type, payload in frames:
            self._handle_frame(msg_type, payload, now)
        return frames

    # ------------------------------------------------------------------
    # Downlink command handling
    # ------------------------------------------------------------------

    def update_command(
        self,
        mode: int,
        height_m: float,
        field_x_m: float = 0.0,
        field_y_m: float = 0.0,
        yaw_deg: float = 0.0,
        drop_authorized: bool = False,
        action_id: int = 0,
        now_s: Optional[float] = None,
    ) -> Dict[str, object]:
        """Apply one ``VisionCommand`` and emit the required immediate frames."""
        now = time.monotonic() if now_s is None else float(now_s)

        try:
            requested_mode = int(mode)
        except (TypeError, ValueError):
            requested_mode = protocol.MODE_IDLE
        if requested_mode not in protocol.VALID_MODES:
            requested_mode = protocol.MODE_IDLE

        height_cm = 0
        height_bits = 0
        try:
            height_value = float(height_m)
        except (TypeError, ValueError):
            height_value = float("nan")
        if math.isfinite(height_value):
            candidate = _safe_round(height_value * 100.0)
            if self.config.min_height_cm <= candidate <= self.config.max_height_cm:
                height_cm = candidate
                height_bits = protocol.HEIGHT_VALID
                if self.config.height_from_range:
                    height_bits |= protocol.HEIGHT_FROM_RANGE

        field_x_cm = protocol.clamp_i16(_safe_round(_finite_or_zero(field_x_m) * 100.0))
        field_y_cm = protocol.clamp_i16(_safe_round(_finite_or_zero(field_y_m) * 100.0))
        yaw = _normalise_yaw(yaw_deg)
        wanted_action = int(action_id) & 0xFF
        authorized = bool(drop_authorized)

        self.command = CommandState(
            mode=requested_mode,
            height_cm=height_cm,
            height_valid=height_bits,
            field_x_cm=field_x_cm,
            field_y_cm=field_y_cm,
            yaw_deg=yaw,
            drop_authorized=authorized,
            action_id=wanted_action,
        )

        mode_changed = self._last_mode != requested_mode
        if mode_changed:
            for _ in range(2):
                self._send(protocol.encode_cmd_mode(requested_mode))
            self.stats["mode_bursts"] += 1
            self._last_mode = requested_mode

        burst = 0
        if authorized:
            is_edge = not self._drop_authorized_prev
            is_new_action = wanted_action != self._last_authorized_action_id
            if is_edge or is_new_action:
                if wanted_action in self._sent_action_ids:
                    self.stats["drop_duplicate_skipped"] += 1
                else:
                    for _ in range(max(1, self.config.drop_burst_count)):
                        self._send(protocol.encode_cmd_drop(wanted_action))
                    self._sent_action_ids.add(wanted_action)
                    self._last_authorized_action_id = wanted_action
                    self.stats["drop_bursts"] += 1
                    burst = max(1, self.config.drop_burst_count)
        self._drop_authorized_prev = authorized

        return {
            "mode": requested_mode,
            "mode_changed": mode_changed,
            "height_cm": height_cm,
            "height_valid": bool(height_bits & protocol.HEIGHT_VALID),
            "drop_burst": burst,
            "drop_authorized": authorized,
            "action_id": wanted_action,
            "now_s": now,
        }

    def request_reset_payload(self, action_id: int = 0) -> int:
        """Send the IDLE-only payload reset burst (3 frames by default)."""
        count = max(1, self.config.reset_burst_count)
        for _ in range(count):
            self._send(protocol.encode_cmd_reset_payload(int(action_id) & 0xFF))
        self.stats["reset_bursts"] += 1
        self._sent_action_ids.clear()
        self._last_authorized_action_id = None
        return count

    # ------------------------------------------------------------------
    # Periodic work
    # ------------------------------------------------------------------

    def tick(self, now_s: Optional[float] = None) -> None:
        now = time.monotonic() if now_s is None else float(now_s)

        if (
            self._last_heartbeat_tx is None
            or now - self._last_heartbeat_tx
            >= self.config.heartbeat_period_s - 1e-9
        ):
            self._send(protocol.encode_heartbeat())
            self._last_heartbeat_tx = now

        if (
            self._last_flight_tx is None
            or now - self._last_flight_tx
            >= self.config.flight_state_period_s - 1e-9
        ):
            cmd = self.command
            self._send(
                protocol.encode_cmd_flight_state(
                    cmd.mode,
                    cmd.height_cm,
                    cmd.height_valid,
                    cmd.field_x_cm,
                    cmd.field_y_cm,
                    cmd.yaw_deg,
                )
            )
            self._last_flight_tx = now

        self._check_link(now)

    def _check_link(self, now: float) -> None:
        timed_out = (
            self._last_rx_time is None
            or (now - self._last_rx_time) > self.config.link_timeout_s
        )
        if not timed_out:
            return

        if self.online:
            self.online = False
            self.stats["link_down"] += 1
            self._emit_offline(now)
            return

        if (
            self._last_offline_report is None
            or now - self._last_offline_report
            >= self.config.offline_report_period_s
        ):
            self._emit_offline(now)

    def _emit_offline(self, now: float) -> None:
        self._last_offline_report = now
        self.stats["offline_reports"] += 1
        state: Dict[str, object] = {
            "online": False,
            "found": False,
            "confirmed": False,
            "aligned": False,
            "dropped": False,
            "off_x_m": 0.0,
            "off_y_m": 0.0,
            "height_m": 0.0,
            "flags": 0,
            "mode": self.command.mode,
            "seq": 0,
        }
        self.last_state = state
        if self._state_cb is not None:
            self._state_cb(dict(state))

    # ------------------------------------------------------------------
    # Uplink handling
    # ------------------------------------------------------------------

    def _handle_frame(
        self, msg_type: int, payload: bytes, now: float
    ) -> None:
        if msg_type == protocol.TYPE_HEARTBEAT:
            if payload:
                self.stats["decode_errors"] += 1
                return
            self._mark_online(now)
            return

        if msg_type == protocol.TYPE_VISION_STATE:
            try:
                decoded = protocol.decode_vision_state(payload)
            except protocol.ProtocolError:
                self.stats["decode_errors"] += 1
                return
            self._mark_online(now)
            state = {
                "online": True,
                "found": decoded["found"],
                "confirmed": decoded["confirmed"],
                "aligned": decoded["aligned"],
                "dropped": decoded["dropped"],
                "off_x_m": decoded["off_x_cm"] / 100.0,
                "off_y_m": decoded["off_y_cm"] / 100.0,
                "height_m": decoded["height_cm"] / 100.0,
                "flags": decoded["flags"],
                "mode": decoded["mode"],
                "seq": decoded["seq"],
            }
            self.last_state = state
            if self._state_cb is not None:
                self._state_cb(dict(state))
            return

        if msg_type == protocol.TYPE_EVENT:
            try:
                event = protocol.decode_event(payload)
            except protocol.ProtocolError:
                self.stats["decode_errors"] += 1
                return
            self._mark_online(now)
            self._handle_event(event, now)
            return

        if msg_type == protocol.TYPE_STATUS:
            try:
                status = protocol.decode_status(payload)
            except protocol.ProtocolError:
                self.stats["decode_errors"] += 1
                return
            self._mark_online(now)
            self.last_status = status
            return

        # A structurally valid frame with an unknown type still proves the link
        # is alive; count it and keep the payload for diagnostics.
        self.stats["unknown_frames"] += 1
        self._mark_online(now)

    def _mark_online(self, now: float) -> None:
        self._last_rx_time = now
        if not self.online:
            self.online = True
            self.stats["link_up"] += 1

    def _handle_event(self, event: Dict[str, object], now: float) -> None:
        key = (
            int(event["event"]),
            int(event["action_id"]),
            int(event["detail"]),
        )
        previous = self._event_times.get(key)
        if (
            previous is not None
            and now - previous < self.config.event_dedup_s
        ):
            self.stats["events_duplicate"] += 1
            return

        # Keep a small window; K230 repeats each event 3x within 100 ms.
        if len(self._event_times) > 64:
            self._event_times = {
                item_key: item_time
                for item_key, item_time in self._event_times.items()
                if now - item_time < self.config.event_dedup_s
            }
        self._event_times[key] = now
        self._last_event_key = key
        self._last_event_time = now
        self.stats["events_rx"] += 1
        self.last_event = dict(event)

        event_id = key[0]
        if event_id == protocol.EVENT_DROP_DONE:
            self.stats["drop_done"] += 1
        elif event_id == protocol.EVENT_DROP_REJECTED:
            self.stats["drop_rejected"] += 1
            counter = self._reject_counter.get(key[2])
            if counter is not None:
                self.stats[counter] += 1
        elif event_id == protocol.EVENT_FIRE_CONFIRMED:
            self.stats["fire_confirmed"] += 1
        elif event_id == protocol.EVENT_PAD_ALIGNED:
            self.stats["pad_aligned"] += 1
        elif event_id == protocol.EVENT_ERROR:
            self.stats["k230_errors"] += 1

    # ------------------------------------------------------------------
    # Diagnostics
    # ------------------------------------------------------------------

    def last_rx_age(self, now_s: Optional[float] = None) -> Optional[float]:
        if self._last_rx_time is None:
            return None
        now = time.monotonic() if now_s is None else float(now_s)
        return max(0.0, now - self._last_rx_time)

    def snapshot(self, now_s: Optional[float] = None) -> Dict[str, object]:
        return {
            "online": self.online,
            "last_rx_age_s": self.last_rx_age(now_s),
            "command": {
                "mode": self.command.mode,
                "height_cm": self.command.height_cm,
                "height_valid": self.command.height_valid,
                "field_x_cm": self.command.field_x_cm,
                "field_y_cm": self.command.field_y_cm,
                "yaw_deg": self.command.yaw_deg,
                "drop_authorized": self.command.drop_authorized,
                "action_id": self.command.action_id,
            },
            "stats": dict(self.stats),
            "last_state": self.last_state,
            "last_event": self.last_event,
            "last_status": self.last_status,
        }


def _finite_or_zero(value: object) -> float:
    try:
        result = float(value)
    except (TypeError, ValueError):
        return 0.0
    return result if math.isfinite(result) else 0.0
