"""Pure bridge logic + TCP loopback tests (no ROS, no hardware).

Covers:
  * 2 Hz heartbeat / 10 Hz flight-state cadence;
  * two CMD_MODE frames per mode transition;
  * drop burst, action-id de-duplication and reset;
  * VISION_STATE -> VisionState mapping (cm -> m);
  * 1 s link timeout -> online=false;
  * event de-duplication and all five reject-reason counters;
  * a real TCP loopback end-to-end run between BridgeCore and K230Mock.
"""

from __future__ import annotations

import time

import pytest

from k230_bridge import protocol
from k230_bridge.bridge_core import BridgeConfig, BridgeCore
from k230_bridge.k230_mock import K230Mock, MockConfig, load_k230_proto
from k230_bridge.transport import TcpClientTransport, TcpServerTransport


def _types(frames):
    return [protocol.decode_frame(frame)[0] for frame in frames]


def _payloads(frames):
    return [protocol.decode_frame(frame)[1] for frame in frames]


def _core(**config_kwargs):
    sent = []
    core = BridgeCore(send=sent.append, config=BridgeConfig(**config_kwargs))
    return core, sent


# ---------------------------------------------------------------------------
# Periodic downlink
# ---------------------------------------------------------------------------


def test_initial_tick_and_cadence():
    core, sent = _core()
    core.tick(0.0)
    assert _types(sent) == [
        protocol.TYPE_HEARTBEAT,
        protocol.TYPE_CMD_FLIGHT_STATE,
    ]

    for step in range(1, 11):
        core.tick(step * 0.1)

    heartbeats = sum(1 for t in _types(sent) if t == protocol.TYPE_HEARTBEAT)
    states = sum(1 for t in _types(sent) if t == protocol.TYPE_CMD_FLIGHT_STATE)
    # 1.0 s: heartbeats at 0.0, 0.5, 1.0; flight states at 0.0..1.0 (11).
    assert heartbeats == 3
    assert states == 11


def test_flight_state_encodes_command_fields():
    core, sent = _core()
    core.update_command(
        mode=protocol.MODE_APPROACH,
        height_m=1.23,
        field_x_m=2.50,
        field_y_m=-1.0,
        yaw_deg=90.0,
        now_s=0.0,
    )
    core.tick(0.0)
    states = [
        protocol.decode_cmd_flight_state(payload)
        for t, payload in (protocol.decode_frame(f) for f in sent)
        if t == protocol.TYPE_CMD_FLIGHT_STATE
    ]
    assert len(states) == 1
    decoded = states[0]
    assert decoded["height_cm"] == 123
    assert decoded["height_ok"] is True
    assert decoded["height_from_range"] is False
    assert decoded["field_x_cm"] == 250
    assert decoded["field_y_cm"] == -100
    assert decoded["yaw_deg"] == 90


def test_invalid_height_and_mode_are_sanitised():
    core, sent = _core()
    result = core.update_command(
        mode=99,
        height_m=float("nan"),
        field_x_m=float("inf"),
        field_y_m=float("-inf"),
        yaw_deg=float("nan"),
        now_s=0.0,
    )
    assert result["mode"] == protocol.MODE_IDLE
    assert result["height_valid"] is False
    assert core.command.field_x_cm == 0
    assert core.command.field_y_cm == 0
    assert core.command.yaw_deg == 0
    _ = sent


def test_mode_transition_sends_two_frames_only_once():
    core, sent = _core()
    core.update_command(protocol.MODE_PATROL, 1.8, now_s=0.0)
    mode_frames = [
        payload
        for t, payload in (protocol.decode_frame(f) for f in sent)
        if t == protocol.TYPE_CMD_MODE
    ]
    assert mode_frames == [b"\x02", b"\x02"]

    sent.clear()
    core.update_command(protocol.MODE_PATROL, 1.8, now_s=0.1)
    assert sent == []

    core.update_command(protocol.MODE_APPROACH, 1.8, now_s=0.2)
    assert _types(sent) == [protocol.TYPE_CMD_MODE, protocol.TYPE_CMD_MODE]
    assert _payloads(sent) == [b"\x03", b"\x03"]
    assert core.stats["mode_bursts"] == 2


# ---------------------------------------------------------------------------
# Drop / reset safety
# ---------------------------------------------------------------------------


def test_drop_burst_action_id_edge_and_dedup():
    core, sent = _core()
    result = core.update_command(
        protocol.MODE_DROP,
        1.0,
        drop_authorized=True,
        action_id=7,
        now_s=0.0,
    )
    assert result["drop_burst"] == 3
    assert _types(sent).count(protocol.TYPE_CMD_DROP) == 3
    drops = [
        protocol.decode_cmd_drop(payload)
        for t, payload in (protocol.decode_frame(f) for f in sent)
        if t == protocol.TYPE_CMD_DROP
    ]
    assert [item["action_id"] for item in drops] == [7, 7, 7]
    assert all(item["magic_ok"] for item in drops)

    sent.clear()
    core.update_command(
        protocol.MODE_DROP, 1.0, drop_authorized=True, action_id=7, now_s=0.1
    )
    assert sent == []
    assert core.stats["drop_duplicate_skipped"] == 0

    core.update_command(
        protocol.MODE_DROP, 1.0, drop_authorized=False, action_id=7, now_s=0.2
    )
    core.update_command(
        protocol.MODE_DROP, 1.0, drop_authorized=True, action_id=7, now_s=0.3
    )
    assert sent == []
    assert core.stats["drop_duplicate_skipped"] == 1

    core.update_command(
        protocol.MODE_DROP, 1.0, drop_authorized=True, action_id=8, now_s=0.4
    )
    assert _types(sent).count(protocol.TYPE_CMD_DROP) == 3
    assert core.stats["drop_bursts"] == 2


def test_reset_burst_and_history_clear():
    core, sent = _core()
    core.update_command(
        protocol.MODE_DROP,
        1.0,
        drop_authorized=True,
        action_id=7,
        now_s=0.0,
    )
    sent.clear()

    count = core.request_reset_payload(7)
    assert count == 3
    assert _types(sent) == [protocol.TYPE_CMD_RESET_PAYLOAD] * 3
    decoded = [
        protocol.decode_cmd_reset_payload(payload)
        for t, payload in (protocol.decode_frame(f) for f in sent)
    ]
    assert all(item["magic_ok"] for item in decoded)
    assert all(item["action_id"] == 7 for item in decoded)

    sent.clear()
    core.update_command(
        protocol.MODE_DROP, 1.0, drop_authorized=True, action_id=7, now_s=0.1
    )
    # Reset cleared the per-action history, so action 7 can arm a new mission.
    assert _types(sent).count(protocol.TYPE_CMD_DROP) == 3


# ---------------------------------------------------------------------------
# Uplink mapping
# ---------------------------------------------------------------------------


def test_vision_state_mapping_cm_to_m_and_flags():
    core, _sent = _core()
    states = []
    core.set_state_callback(states.append)
    frame = protocol.encode_vision_state(
        protocol.MODE_APPROACH,
        True,
        True,
        False,
        -37,
        12,
        100,
        protocol.FLAG_ALIGNED
        | protocol.FLAG_LED_ON
        | protocol.FLAG_HEIGHT_FIXED,
        0x1234,
    )
    core.feed_bytes(frame, now_s=0.0)

    assert len(states) == 1
    state = states[0]
    assert state["online"] is True
    assert state["found"] is True
    assert state["confirmed"] is True
    assert state["aligned"] is True
    assert state["dropped"] is False
    assert state["off_x_m"] == pytest.approx(-0.37)
    assert state["off_y_m"] == pytest.approx(0.12)
    assert state["height_m"] == pytest.approx(1.0)
    assert state["flags"] == 0x000D
    assert core.stats["frames_rx"] == 1
    assert core.online is True


def test_status_is_recorded():
    core, _sent = _core()
    core.feed_bytes(protocol.encode_status(25, 2, 7, 123456), now_s=1.0)
    assert core.last_status == {
        "fps": 25,
        "drop_count": 2,
        "bad_crc": 7,
        "uptime_ms": 123456,
    }


def test_link_timeout_publishes_offline_then_recovers():
    core, _sent = _core(link_timeout_s=1.0, offline_report_period_s=1.0)
    states = []
    core.set_state_callback(states.append)

    core.feed_bytes(
        protocol.encode_vision_state(2, True, True, False, 1, 2, 180, 1, 1),
        now_s=0.0,
    )
    assert core.online is True
    core.tick(0.5)
    assert core.online is True

    core.tick(1.2)
    assert core.online is False
    assert states[-1]["online"] is False
    assert core.stats["link_down"] == 1

    core.feed_bytes(protocol.encode_heartbeat(), now_s=1.3)
    assert core.online is True

    core.tick(2.5)
    assert core.online is False
    assert core.stats["link_down"] == 2


def test_heartbeat_alone_keeps_link_alive():
    core, _sent = _core(link_timeout_s=1.0)
    core.feed_bytes(protocol.encode_heartbeat(), now_s=1.0)
    core.tick(1.5)
    assert core.online is True
    core.tick(2.1)
    assert core.online is False


# ---------------------------------------------------------------------------
# Events
# ---------------------------------------------------------------------------


def test_event_dedup_counts_single_decision_per_burst():
    core, _sent = _core(event_dedup_s=1.0)
    frame = protocol.encode_event(protocol.EVENT_DROP_DONE, 7, 0)
    core.feed_bytes(frame, now_s=0.0)
    core.feed_bytes(frame, now_s=0.05)
    core.feed_bytes(frame, now_s=0.10)
    assert core.stats["events_rx"] == 1
    assert core.stats["events_duplicate"] == 2
    assert core.stats["drop_done"] == 1

    # Outside the window the same event is a new observation.
    core.feed_bytes(frame, now_s=2.0)
    assert core.stats["drop_done"] == 2


def test_all_reject_reasons_are_counted():
    core, _sent = _core(event_dedup_s=1.0)
    reasons = [
        protocol.REJECT_BAD_MAGIC,
        protocol.REJECT_WRONG_MODE,
        protocol.REJECT_ALREADY_DROPPED,
        protocol.REJECT_DUPLICATE_ACTION_ID,
        protocol.REJECT_HW_FAULT,
    ]
    for index, reason in enumerate(reasons):
        core.feed_bytes(
            protocol.encode_event(protocol.EVENT_DROP_REJECTED, index, reason),
            now_s=float(index),
        )

    assert core.stats["drop_rejected"] == 5
    assert core.stats["reject_bad_magic"] == 1
    assert core.stats["reject_wrong_mode"] == 1
    assert core.stats["reject_already_dropped"] == 1
    assert core.stats["reject_duplicate_action_id"] == 1
    assert core.stats["reject_hw_fault"] == 1
    assert core.last_event["reason_name"] == "HW_FAULT"


def test_bad_crc_is_counted_and_frame_dropped():
    core, _sent = _core()
    bad = bytearray(protocol.encode_cmd_mode(2))
    bad[-1] ^= 0xFF
    core.feed_bytes(bytes(bad) + protocol.encode_heartbeat())
    assert core.stats["bad_crc"] >= 1
    assert core.stats["frames_rx"] == 1


# ---------------------------------------------------------------------------
# TCP loopback: BridgeCore <-> K230Mock
# ---------------------------------------------------------------------------


def test_tcp_loopback_bridge_core_and_mock_complete_drop():
    server = TcpServerTransport("127.0.0.1", 0)
    server.open()
    client = TcpClientTransport("127.0.0.1", server.bound_port)
    client.open()
    core = None
    mock = None
    try:
        proto = load_k230_proto()
        mock = K230Mock(
            transport=client,
            proto=proto,
            config=MockConfig(force_aligned=True, fps=25),
            mode=proto.MODE_PATROL,
        )
        core = BridgeCore(
            config=BridgeConfig(event_dedup_s=1.0),
            transport=server,
        )
        states = []
        core.set_state_callback(states.append)

        # Accept the TCP client first, then send CMD_MODE + CMD_DROP.
        for _ in range(50):
            core.poll(0.0)
            if server.connected:
                break
            time.sleep(0.001)
        assert server.connected
        core.update_command(
            mode=protocol.MODE_DROP,
            height_m=1.0,
            field_x_m=1.2,
            field_y_m=0.8,
            yaw_deg=0.0,
            drop_authorized=True,
            action_id=9,
            now_s=0.0,
        )

        now = 0.0
        for _ in range(400):
            core.poll(0.0)
            core.tick(now)
            mock.poll_once(0.0, now)
            mock.tick(now)
            now += 0.01

        assert mock.cmd_drop_frames == 3
        assert mock.drop_count == 1
        assert mock.safety.dropped is True
        assert core.online is True
        assert core.stats["drop_done"] >= 1
        assert core.stats["drop_rejected"] == 0
        assert core.last_state is not None
        assert core.last_state["dropped"] is True
        assert any(state["online"] and state["dropped"] for state in states)
    finally:
        if core is not None:
            core.close()
        if mock is not None:
            mock.close()
        try:
            server.close()
        except Exception:
            pass


def test_tcp_server_without_client_records_tx_error_not_crash():
    server = TcpServerTransport("127.0.0.1", 0)
    server.open()
    core = BridgeCore(transport=server)
    try:
        core.tick(0.0)  # heartbeat + flight state; no client
        assert core.stats["tx_errors"] >= 1
    finally:
        core.close()
