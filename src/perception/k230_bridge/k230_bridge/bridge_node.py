"""ROS 2 wrapper for the K230 v4 bridge.

Subscribes ``/k230/command`` (``uav_interfaces/VisionCommand``) and publishes
``/k230/fire_state`` (``uav_interfaces/VisionState``).  All protocol and safety
logic lives in :mod:`k230_bridge.bridge_core`; this file only translates ROS
messages and owns the transport lifecycle.
"""

from __future__ import annotations

import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from uav_interfaces.msg import VisionCommand, VisionState

from k230_bridge.bridge_core import BridgeConfig, BridgeCore
from k230_bridge.transport import (
    SerialTransport,
    TcpClientTransport,
    TcpServerTransport,
    Transport,
    TransportError,
)


class K230Bridge(Node):
    """Bridge node: ROS topics <-> K230 v4 byte stream."""

    def __init__(self) -> None:
        super().__init__("k230_bridge")

        self.declare_parameter("transport", "serial")
        self.declare_parameter("serial_device", "/dev/k230")
        self.declare_parameter("baudrate", 115200)
        self.declare_parameter("tcp_host", "127.0.0.1")
        self.declare_parameter("tcp_port", 5001)
        self.declare_parameter("tcp_listen_host", "0.0.0.0")

        self.declare_parameter("command_topic", "/k230/command")
        self.declare_parameter("vision_topic", "/k230/fire_state")

        self.declare_parameter("link_timeout_s", 1.0)
        self.declare_parameter("heartbeat_hz", 2.0)
        self.declare_parameter("flight_state_hz", 10.0)
        self.declare_parameter("poll_period_ms", 10)
        self.declare_parameter("event_dedup_s", 1.0)
        self.declare_parameter("drop_burst_count", 3)
        self.declare_parameter("reset_burst_count", 3)
        self.declare_parameter("height_from_range", False)
        self.declare_parameter("offline_publish_period_s", 1.0)
        self.declare_parameter("reopen_period_s", 2.0)

        self._transport_kind = str(self.get_parameter("transport").value).strip().lower()
        self._serial_device = str(self.get_parameter("serial_device").value)
        self._baudrate = int(self.get_parameter("baudrate").value)
        self._tcp_host = str(self.get_parameter("tcp_host").value)
        self._tcp_port = int(self.get_parameter("tcp_port").value)
        self._tcp_listen_host = str(self.get_parameter("tcp_listen_host").value)
        self._reopen_period_s = max(0.5, float(self.get_parameter("reopen_period_s").value))

        command_topic = str(self.get_parameter("command_topic").value)
        vision_topic = str(self.get_parameter("vision_topic").value)

        config = BridgeConfig(
            link_timeout_s=max(0.1, float(self.get_parameter("link_timeout_s").value)),
            heartbeat_period_s=1.0
            / max(0.1, float(self.get_parameter("heartbeat_hz").value)),
            flight_state_period_s=1.0
            / max(0.1, float(self.get_parameter("flight_state_hz").value)),
            offline_report_period_s=max(
                0.1, float(self.get_parameter("offline_publish_period_s").value)
            ),
            event_dedup_s=max(0.0, float(self.get_parameter("event_dedup_s").value)),
            drop_burst_count=max(1, int(self.get_parameter("drop_burst_count").value)),
            reset_burst_count=max(
                1, int(self.get_parameter("reset_burst_count").value)
            ),
            height_from_range=bool(self.get_parameter("height_from_range").value),
        )
        self._core = BridgeCore(config=config)
        self._core.set_state_callback(self._publish_state)

        self._transport: Transport | None = None
        self._transport_open = False
        self._next_open_attempt = 0.0
        self._last_transport_errors = 0

        self._vision_pub = self.create_publisher(VisionState, vision_topic, 10)
        self.create_subscription(VisionCommand, command_topic, self._on_command, 10)

        period_ms = max(2, int(self.get_parameter("poll_period_ms").value))
        self.create_timer(period_ms / 1000.0, self._on_timer)

        self._try_open_transport(force=True)
        self.get_logger().info(
            f"k230_bridge v2.0.0 已启动：transport={self._transport_kind}，"
            f"command<={command_topic}，vision=>{vision_topic}，"
            f"link_timeout={config.link_timeout_s:.2f}s"
        )

    # ------------------------------------------------------------------
    # Transport lifecycle
    # ------------------------------------------------------------------

    def _make_transport(self) -> Transport:
        kind = self._transport_kind
        if kind in ("serial", "uart"):
            return SerialTransport(self._serial_device, self._baudrate)
        if kind == "tcp_client":
            return TcpClientTransport(self._tcp_host, self._tcp_port)
        if kind == "tcp_server":
            return TcpServerTransport(self._tcp_listen_host, self._tcp_port)
        raise TransportError(
            f"未知 transport={kind!r}（serial / tcp_client / tcp_server）"
        )

    def _try_open_transport(self, force: bool = False) -> None:
        now = time.monotonic()
        if not force and now < self._next_open_attempt:
            return
        self._next_open_attempt = now + self._reopen_period_s
        if self._transport is not None:
            try:
                self._transport.close()
            except Exception:
                pass
            self._transport = None
        try:
            transport = self._make_transport()
            transport.open()
        except TransportError as exc:
            self._transport_open = False
            self._core.attach_transport(None)
            self.get_logger().error(
                f"传输层打开失败（{self._transport_kind}）：{exc}；"
                f"{self._reopen_period_s:.1f}s 后重试",
                throttle_duration_sec=10.0,
            )
            return

        self._transport = transport
        self._transport_open = True
        self._core.attach_transport(transport)
        self._last_transport_errors = int(self._core.stats["transport_errors"])
        self.get_logger().info(f"传输层已打开：{transport.description}")

    def _on_timer(self) -> None:
        if not self._transport_open:
            self._try_open_transport()
            if not self._transport_open:
                self._core.tick()
                return

        self._core.poll(0.0)
        self._core.tick()

        transport_errors = int(self._core.stats["transport_errors"])
        if transport_errors > self._last_transport_errors:
            self._last_transport_errors = transport_errors
            self.get_logger().warning(
                f"传输层错误累计 {transport_errors} 次，尝试重连",
                throttle_duration_sec=5.0,
            )
            self._transport_open = False
            self._core.attach_transport(None)
            if self._transport is not None:
                try:
                    self._transport.close()
                except Exception:
                    pass
                self._transport = None
            self._next_open_attempt = 0.0

    # ------------------------------------------------------------------
    # ROS callbacks
    # ------------------------------------------------------------------

    def _on_command(self, msg: VisionCommand) -> None:
        result = self._core.update_command(
            mode=int(msg.mode),
            height_m=float(msg.height_m),
            field_x_m=float(msg.field_x_m),
            field_y_m=float(msg.field_y_m),
            yaw_deg=float(msg.yaw_deg),
            drop_authorized=bool(msg.drop_authorized),
            action_id=int(msg.action_id),
        )
        if result["mode_changed"]:
            self.get_logger().info(
                f"模式 -> {result['mode']}（连发 2 帧 CMD_MODE）"
            )
        if result["drop_burst"]:
            self.get_logger().warning(
                f"收到投放授权 action_id={result['action_id']}，"
                f"连发 {result['drop_burst']} 帧 CMD_DROP"
            )
        if not result["height_valid"]:
            self.get_logger().warning(
                "VisionCommand.height_m 无效，CMD_FLIGHT_STATE 置 height_valid=0",
                throttle_duration_sec=5.0,
            )

    def _publish_state(self, state) -> None:
        msg = VisionState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "base_link"
        msg.online = bool(state["online"])
        msg.found = bool(state["found"])
        msg.confirmed = bool(state["confirmed"])
        msg.aligned = bool(state["aligned"])
        msg.dropped = bool(state["dropped"])
        msg.off_x_m = float(state["off_x_m"])
        msg.off_y_m = float(state["off_y_m"])
        msg.height_m = float(state["height_m"])
        msg.flags = int(state["flags"]) & 0xFFFF
        self._vision_pub.publish(msg)

    # ------------------------------------------------------------------
    # Shutdown
    # ------------------------------------------------------------------

    def destroy_node(self) -> None:
        self._core.close()
        self._transport = None
        super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = None
    try:
        node = K230Bridge()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
