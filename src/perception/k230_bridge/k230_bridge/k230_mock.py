"""Offline K230 simulator for the v4 protocol.

The mock is deliberately built on top of ``k230/k230_proto.py`` - the same
module that the real CanMV program will copy to the board.  It can speak over
TCP (client or server) or a serial port and simulates:

* 1 Hz heartbeat + 1 Hz STATUS;
* 20-30 Hz VISION_STATE with a fire target that closes in, or a landing pad in
  LAND mode;
* CMD_DROP safety checks (magic, mode, action id) via
  ``k230_proto.DropSafetyController``;
* 3x DROP_DONE / DROP_REJECTED event bursts (50 ms apart);
* IDLE-only CMD_RESET_PAYLOAD.

Typical laptop loopback (bridge listens, mock connects)::

    ros2 launch k230_bridge k230_bridge.launch.py transport:=tcp_server
    python3 -m k230_bridge.k230_mock --transport tcp_client --aligned
"""

from __future__ import annotations

import argparse
import importlib.util
import os
import sys
import time
from dataclasses import dataclass
from pathlib import Path
from types import ModuleType
from typing import Dict, List, Optional, Tuple

from k230_bridge.transport import (
    SerialTransport,
    TcpClientTransport,
    TcpServerTransport,
    Transport,
    TransportError,
)


def _proto_candidates(explicit: Optional[str] = None) -> List[Path]:
    candidates: List[Path] = []
    if explicit:
        candidates.append(Path(explicit).expanduser())
    env_path = os.environ.get("K230_PROTO_PATH")
    if env_path:
        candidates.append(Path(env_path).expanduser())
    here = Path(__file__).resolve()
    for parent in here.parents:
        candidates.append(parent / "k230" / "k230_proto.py")
        candidates.append(parent / "PX4_Project" / "k230" / "k230_proto.py")
    candidates.append(Path.cwd() / "k230" / "k230_proto.py")
    candidates.append(Path.cwd() / "PX4_Project" / "k230" / "k230_proto.py")
    unique: List[Path] = []
    seen = set()
    for candidate in candidates:
        key = str(candidate)
        if key not in seen:
            seen.add(key)
            unique.append(candidate)
    return unique


def load_k230_proto(explicit: Optional[str] = None) -> ModuleType:
    """Load ``k230/k230_proto.py`` from the repo or ``K230_PROTO_PATH``."""
    tried = _proto_candidates(explicit)
    for candidate in tried:
        if candidate.is_file():
            spec = importlib.util.spec_from_file_location(
                "_k230_proto_runtime", candidate
            )
            if spec is None or spec.loader is None:
                continue
            module = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(module)
            return module
    raise RuntimeError(
        "找不到 k230/k230_proto.py；请用 --proto-path 或 K230_PROTO_PATH 指定。"
        " 已尝试：\n  " + "\n  ".join(str(path) for path in tried)
    )


@dataclass
class MockConfig:
    fire_present: bool = True
    pad_present: bool = True
    force_aligned: bool = False
    self_drop: bool = False
    fps: int = 25
    heartbeat_hz: float = 1.0
    status_hz: float = 1.0
    link_timeout_s: float = 1.0
    approach_s: float = 3.0
    initial_offset_x_cm: int = 40
    initial_offset_y_cm: int = -30
    confirmed_after: int = 5
    aligned_threshold_cm: int = 3


class K230Mock:
    """Protocol-faithful K230 stand-in."""

    def __init__(
        self,
        transport: Optional[Transport] = None,
        proto: Optional[ModuleType] = None,
        config: Optional[MockConfig] = None,
        mode: int = 2,
    ) -> None:
        self.proto = proto or load_k230_proto()
        self.transport = transport
        self.config = config or MockConfig()
        self.parser = self.proto.StreamParser()
        self.safety = self.proto.DropSafetyController(
            self_drop_enabled=self.config.self_drop
        )
        self.mode = int(mode)
        self.safety.mode = self.mode
        self.height_cm = 180
        self.height_valid = False
        self.field_x_cm = 0
        self.field_y_cm = 0
        self.yaw_deg = 0

        self._start_time: Optional[float] = None
        self._now = time.monotonic()
        self._mode_since: Optional[float] = None
        self._last_cmd_time: Optional[float] = None
        self._last_vision_time: Optional[float] = None
        self._last_heartbeat_time: Optional[float] = None
        self._last_status_time: Optional[float] = None
        self._last_flight_state_time: Optional[float] = None

        self._seq = 0
        self._fire_hits = 0
        self._fire_confirmed_sent = False
        self._pad_aligned_sent = False
        self._events: List[Tuple[float, bytes]] = []

        self.drop_count = 0
        self.bad_crc = 0
        self.frames_rx = 0
        self.cmd_drop_frames = 0
        self.tx_errors = 0
        self.last_event: Optional[Dict[str, object]] = None

    # ------------------------------------------------------------------
    # I/O helpers
    # ------------------------------------------------------------------

    def _send(self, frame: bytes) -> bool:
        if self.transport is None:
            return False
        try:
            self.transport.write(frame)
            return True
        except (TransportError, OSError):
            self.tx_errors += 1
            return False

    def _queue_event(
        self,
        event: int,
        action_id: int = 0,
        detail: int = 0,
        now_s: Optional[float] = None,
        count: int = 3,
        interval_s: float = 0.05,
    ) -> None:
        now = self._now if now_s is None else float(now_s)
        frame = self.proto.encode_event(event, action_id, detail)
        for index in range(max(1, count)):
            self._events.append((now + index * interval_s, frame))
        self.last_event = {
            "event": event,
            "action_id": action_id,
            "detail": detail,
        }

    # ------------------------------------------------------------------
    # Receive path
    # ------------------------------------------------------------------

    def poll_once(
        self, timeout_s: float = 0.0, now_s: Optional[float] = None
    ) -> List[Tuple[int, bytes]]:
        now = time.monotonic() if now_s is None else float(now_s)
        self._now = now
        if self.transport is None:
            return []
        try:
            data = self.transport.read(timeout_s)
        except TransportError:
            return []
        if not data:
            return []
        frames = self.parser.feed(data)
        self.bad_crc = int(self.parser.bad_crc)
        for msg_type, payload in frames:
            self.frames_rx += 1
            self._handle_frame(msg_type, payload, now)
        return frames

    def _handle_frame(self, msg_type: int, payload: bytes, now: float) -> None:
        proto = self.proto
        if msg_type == proto.TYPE_HEARTBEAT:
            self._last_cmd_time = now
            return

        if msg_type == proto.TYPE_CMD_MODE:
            try:
                decoded = proto.decode_cmd_mode(payload)
            except ValueError:
                return
            self._last_cmd_time = now
            self._change_mode(int(decoded["mode"]), now)
            return

        if msg_type == proto.TYPE_CMD_FLIGHT_STATE:
            try:
                decoded = proto.decode_cmd_flight_state(payload)
            except ValueError:
                return
            self._last_cmd_time = now
            self._last_flight_state_time = now
            self._change_mode(int(decoded["mode"]), now)
            self.field_x_cm = int(decoded["field_x_cm"])
            self.field_y_cm = int(decoded["field_y_cm"])
            self.yaw_deg = int(decoded["yaw_deg"])
            if decoded["height_ok"] and decoded["height_cm"] > 0:
                self.height_cm = int(decoded["height_cm"])
                self.height_valid = True
            else:
                self.height_cm = 180
                self.height_valid = False
            self.safety.height_cm = self.height_cm
            self.safety.height_valid = self.height_valid
            return

        if msg_type == proto.TYPE_CMD_DROP:
            try:
                decoded = proto.decode_cmd_drop(payload)
            except ValueError:
                return
            self._last_cmd_time = now
            self.cmd_drop_frames += 1
            self._handle_drop(decoded, now)
            return

        if msg_type == proto.TYPE_CMD_RESET_PAYLOAD:
            try:
                decoded = proto.decode_cmd_reset_payload(payload)
            except ValueError:
                return
            self._last_cmd_time = now
            accepted, _reason = self.safety.handle_reset(
                decoded["action_id"],
                decoded["magic1"],
                decoded["magic2"],
                self.mode,
            )
            if accepted:
                self.drop_count = 0
                self.height_valid = False
                self.height_cm = 180
                self._fire_confirmed_sent = False
                self._pad_aligned_sent = False
                self._fire_hits = 0
                self._events = []
            return

    def _change_mode(self, mode: int, now: float) -> None:
        proto = self.proto
        if mode not in (0, 1, 2, 3, 4, 5, 6):
            return
        if mode == self.mode:
            return
        self.mode = mode
        self._mode_since = now
        self._fire_hits = 0
        if mode == self.proto.MODE_LAND:
            self._pad_aligned_sent = False
        self.safety.update_flight_state(
            mode, self.field_x_cm, self.field_y_cm, self.height_cm, self.height_valid
        )

    def _handle_drop(self, decoded: Dict[str, object], now: float) -> None:
        proto = self.proto
        action_id = int(decoded["action_id"])
        accepted, reason = self.safety.handle_drop(
            action_id, decoded["magic1"], decoded["magic2"], self.mode
        )
        if accepted:
            self.drop_count = self.safety.drop_count
            self._queue_event(proto.EVENT_DROP_DONE, action_id, 0, now)
            return

        if (
            reason == proto.REJECT_DUPLICATE_ACTION_ID
            and self.safety.dropped
            and action_id == self.safety.last_action_id
        ):
            # Bridge retransmits CMD_DROP 3x for reliability.  Re-ack the same
            # action id instead of toggling the solenoid a second time.
            self._queue_event(proto.EVENT_DROP_DONE, action_id, 0, now)
            return

        self._queue_event(proto.EVENT_DROP_REJECTED, action_id, reason, now)

    # ------------------------------------------------------------------
    # Transmit path
    # ------------------------------------------------------------------

    def tick(self, now_s: Optional[float] = None) -> None:
        now = time.monotonic() if now_s is None else float(now_s)
        self._now = now
        if self._start_time is None:
            self._start_time = now
        proto = self.proto

        if (
            self._last_cmd_time is None
            or now - self._last_cmd_time > self.config.link_timeout_s
        ):
            # No Raspberry Pi: the real K230 defaults to PATROL at 180 cm.
            if self.mode != proto.MODE_PATROL:
                self._change_mode(proto.MODE_PATROL, now)
            self.height_cm = 180
            self.height_valid = False
        elif (
            self._last_flight_state_time is not None
            and now - self._last_flight_state_time > 0.5
        ):
            self.height_cm = 180
            self.height_valid = False

        self._flush_events(now)

        if (
            self._last_vision_time is None
            or now - self._last_vision_time >= 1.0 / max(1.0, self.config.fps)
        ):
            self._send_vision(now)
            self._last_vision_time = now

        if (
            self._last_heartbeat_time is None
            or now - self._last_heartbeat_time >= 1.0 / self.config.heartbeat_hz
        ):
            self._send(proto.encode_heartbeat())
            self._last_heartbeat_time = now

        if (
            self._last_status_time is None
            or now - self._last_status_time >= 1.0 / self.config.status_hz
        ):
            uptime_ms = int((now - self._start_time) * 1000.0) & 0xFFFFFFFF
            self._send(
                proto.encode_status(
                    self.config.fps & 0xFF,
                    self.drop_count & 0xFF,
                    self.bad_crc & 0xFFFF,
                    uptime_ms,
                )
            )
            self._last_status_time = now

    def _flush_events(self, now: float) -> None:
        if not self._events:
            return
        due = [item for item in self._events if item[0] <= now]
        if not due:
            return
        self._events = [item for item in self._events if item[0] > now]
        for _when, frame in sorted(due, key=lambda item: item[0]):
            self._send(frame)

    def _send_vision(self, now: float) -> None:
        state = self._build_vision(now)
        proto = self.proto
        frame = proto.encode_vision_state(
            state["mode"],
            state["found"],
            state["confirmed"],
            state["dropped"],
            state["off_x_cm"],
            state["off_y_cm"],
            state["height_cm"],
            state["flags"],
            state["seq"],
        )
        self._send(frame)

        if (
            state["confirmed"]
            and state["mode"] in (proto.MODE_PATROL, proto.MODE_APPROACH, proto.MODE_DROP)
            and not self._fire_confirmed_sent
        ):
            self._fire_confirmed_sent = True
            self._queue_event(proto.EVENT_FIRE_CONFIRMED, 0, 0, now)
        if (
            state["pad_target"]
            and state["aligned"]
            and not self._pad_aligned_sent
        ):
            self._pad_aligned_sent = True
            self._queue_event(proto.EVENT_PAD_ALIGNED, 0, 0, now)

    def _build_vision(self, now: float) -> Dict[str, object]:
        proto = self.proto
        mode = self.mode
        height_cm = self.height_cm if self.height_valid else 180
        found = False
        confirmed = False
        aligned = False
        pad_target = False
        off_x = 0
        off_y = 0
        flags = 0

        import_mode = mode in (proto.MODE_PATROL, proto.MODE_APPROACH, proto.MODE_DROP)
        if import_mode:
            if self.config.fire_present and not self.safety.dropped:
                if self.config.force_aligned:
                    off_x, off_y = 0, 0
                elif mode in (proto.MODE_APPROACH, proto.MODE_DROP):
                    mode_since = (
                        self._mode_since if self._mode_since is not None else now
                    )
                    elapsed = max(0.0, now - mode_since)
                    factor = max(
                        0.0, 1.0 - elapsed / max(1e-6, self.config.approach_s)
                    )
                    off_x = int(round(self.config.initial_offset_x_cm * factor))
                    off_y = int(round(self.config.initial_offset_y_cm * factor))
                else:
                    off_x = self.config.initial_offset_x_cm
                    off_y = self.config.initial_offset_y_cm

                world_x = self.field_x_cm + off_x
                world_y = self.field_y_cm + off_y
                if not self.safety.is_blacklisted(world_x, world_y):
                    found = True

            if found:
                self._fire_hits += 1
                confirmed = (
                    self.config.force_aligned
                    or self._fire_hits >= self.config.confirmed_after
                )
                aligned = (
                    abs(off_x) <= self.config.aligned_threshold_cm
                    and abs(off_y) <= self.config.aligned_threshold_cm
                )
                flags |= proto.FLAG_LED_ON
                if aligned:
                    flags |= proto.FLAG_ALIGNED
                if mode == proto.MODE_DROP and not self.safety.dropped:
                    flags |= proto.FLAG_DROP_ARMED
            else:
                self._fire_hits = 0
                flags |= proto.FLAG_LOST

        elif mode == proto.MODE_LAND:
            pad_target = True
            if self.config.pad_present:
                found = True
                confirmed = True
                if self.config.force_aligned:
                    off_x, off_y = 0, 0
                else:
                    off_x, off_y = 2, -1
                aligned = (
                    abs(off_x) <= self.config.aligned_threshold_cm
                    and abs(off_y) <= self.config.aligned_threshold_cm
                )
                flags |= proto.FLAG_PAD_TARGET
                if aligned:
                    flags |= proto.FLAG_ALIGNED
            else:
                flags |= proto.FLAG_LOST | proto.FLAG_PAD_TARGET
        else:
            # IDLE / TAKEOFF / RETURN: no valid target.
            flags = 0

        if not self.height_valid:
            flags |= proto.FLAG_HEIGHT_FIXED

        seq = self._seq
        self._seq = (self._seq + 1) & 0xFFFF
        return {
            "mode": mode,
            "found": found,
            "confirmed": confirmed,
            "dropped": self.safety.dropped,
            "off_x_cm": off_x,
            "off_y_cm": off_y,
            "height_cm": height_cm,
            "flags": flags,
            "seq": seq,
            "aligned": aligned,
            "pad_target": pad_target,
        }

    def close(self) -> None:
        if self.transport is not None:
            try:
                self.transport.close()
            except Exception:
                pass


# ---------------------------------------------------------------------------
# CLI
# ---------------------------------------------------------------------------


def _build_transport(args: argparse.Namespace) -> Transport:
    if args.transport == "serial":
        return SerialTransport(args.device, args.baudrate)
    if args.transport == "tcp_client":
        return TcpClientTransport(args.host, args.port)
    if args.transport == "tcp_server":
        return TcpServerTransport(args.listen_host, args.listen_port)
    raise ValueError(f"unknown transport {args.transport!r}")


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="K230 v4 mock (no hardware)")
    parser.add_argument(
        "--transport",
        choices=("serial", "tcp_client", "tcp_server"),
        default="tcp_client",
    )
    parser.add_argument("--device", default="/dev/k230")
    parser.add_argument("--baudrate", type=int, default=115200)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=5001)
    parser.add_argument("--listen-host", default="0.0.0.0")
    parser.add_argument("--listen-port", type=int, default=5001)
    parser.add_argument("--proto-path", default=None)
    parser.add_argument("--fps", type=int, default=25)
    parser.add_argument("--mode", type=int, default=2)
    parser.add_argument("--aligned", action="store_true")
    parser.add_argument("--no-fire", action="store_true")
    parser.add_argument("--no-pad", action="store_true")
    parser.add_argument("--self-drop", action="store_true")
    parser.add_argument("--duration", type=float, default=0.0)
    args = parser.parse_args(argv)

    try:
        proto = load_k230_proto(args.proto_path)
    except RuntimeError as exc:
        print(exc, file=sys.stderr)
        return 2

    config = MockConfig(
        fire_present=not args.no_fire,
        pad_present=not args.no_pad,
        force_aligned=args.aligned,
        self_drop=args.self_drop,
        fps=max(1, args.fps),
    )
    transport = _build_transport(args)
    try:
        transport.open()
    except TransportError as exc:
        print(f"传输层打开失败：{exc}", file=sys.stderr)
        return 2

    mock = K230Mock(transport=transport, proto=proto, config=config, mode=args.mode)
    if isinstance(transport, TcpServerTransport):
        print(f"k230_mock 监听 {transport.bound_port}，等待树莓派连接……")
    else:
        print(f"k230_mock 已启动：{transport.description}")

    started = time.monotonic()
    try:
        while True:
            now = time.monotonic()
            mock.poll_once(0.0, now)
            mock.tick(now)
            if args.duration > 0 and now - started >= args.duration:
                break
            time.sleep(0.01)
    except KeyboardInterrupt:
        pass
    finally:
        mock.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
