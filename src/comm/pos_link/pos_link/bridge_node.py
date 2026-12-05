"""pos_link 桥接节点 v4 —— 树莓派 ↔ 消防车（ESP32-P4 + ESP32-C6）双向链路。

数据方向：

    下行（派 → 车，1 Hz + 事件触发）
      /field/current_pose  (PoseStamped, m)   → 0x01 UAV_POS
      /pos_link/target     (PointStamped, cm) → 0x01 UAV_POS（旧手敲接口）
      /mission/fire_target (PointStamped, m)  → 0x02 FIRE_POS ×5（200 ms）
      /mission/status      (MissionStatus)    → 0x03 UAV_STATE（变化即发 + 1 Hz）

    上行（车 → 派）
      TCP 收到的 0x10 MISSION_START → /car/mission_cmd (CarCommand)

**绝对安全边界**：本链路不定义、不解析、不转发任何急停（E-stop）或立即
降落（LAND）指令。所有紧急接管严格走遥控器硬链路。

**为什么树莓派当服务端**：小车的 IP 是 DHCP 分的，树莓派在热点里的地址
固定是 192.168.50.1。所以小车主动连上来，树莓派记住这条连接，之后双向收发。
ESP32-C6 只做 WiFi 透传，字节流对 P4 完全透明，本节点无需感知桥接细节。
"""

from __future__ import annotations

import socket
import threading
import time
from dataclasses import dataclass, field
from typing import List, Optional, Tuple

import rclpy
from geometry_msgs.msg import PointStamped, PoseStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from uav_interfaces.msg import CarCommand, MissionStatus

from pos_link.frame import (
    TYPE_MISSION_START,
    RawFrameReader,
    build_fire_pos_frame,
    build_uav_pos_frame,
    build_uav_state_frame,
)
from pos_link.protocol_logic import (
    CarCommandFilter,
    FieldBoundsConfig,
    FireBurstTracker,
    apply_field_origin,
    convert_and_validate_xy,
)

ACCEPT_POLL_S = 0.5  # accept() 超时，用来定期检查退出标志
SOCK_TIMEOUT_S = 0.5  # 每连接收发超时：既保证 recv 能看退出标志，也防卡死
FIRE_POLL_S = 0.05  # 火源连发轮询周期（50 ms）
STATS_PERIOD_S = 10.0


@dataclass
class _PeerConn:
    """一条已接入的小车 TCP 连接。"""

    sock: socket.socket
    addr: Tuple[str, int]
    send_lock: threading.Lock = field(default_factory=threading.Lock)
    alive: bool = True


class PosLinkBridge(Node):
    """双向桥接：下行推送坐标/火源/状态，上行接收任务启动命令。"""

    def __init__(self) -> None:
        super().__init__("pos_link_bridge")

        # ---- 链路 / 周期 ----
        self.declare_parameter("listen_port", 5000)
        self.declare_parameter("send_period_ms", 1000)
        self.declare_parameter("hold_last_on_stale", True)
        self.declare_parameter("stale_warn_s", 5.0)

        # ---- 话题 ----
        self.declare_parameter("uav_pose_topic", "/field/current_pose")
        self.declare_parameter("map_pose_topic", "/map/current_pose")
        self.declare_parameter("use_map_pose_fallback", True)
        self.declare_parameter("field_pose_priority_timeout_s", 2.0)
        self.declare_parameter("field_origin_x_m", 0.35)
        self.declare_parameter("field_origin_y_m", 0.35)
        self.declare_parameter("field_origin_yaw_rad", 0.0)
        self.declare_parameter("input_topic", "/pos_link/target")
        self.declare_parameter("legacy_input_unit", "cm")
        self.declare_parameter("fire_target_topic", "/mission/fire_target")
        self.declare_parameter("mission_status_topic", "/mission/status")
        self.declare_parameter("car_command_topic", "/car/mission_cmd")

        # ---- 场地边界 ----
        self.declare_parameter("enforce_field_bounds", True)
        self.declare_parameter("field_x_min_cm", 0.0)
        self.declare_parameter("field_x_max_cm", 480.0)
        self.declare_parameter("field_y_min_cm", 0.0)
        self.declare_parameter("field_y_max_cm", 400.0)
        self.declare_parameter("clamp_margin_cm", 30.0)

        # ---- 业务节流 ----
        self.declare_parameter("dedup_window_s", 3.0)
        self.declare_parameter("fire_burst_count", 5)
        self.declare_parameter("fire_burst_interval_ms", 200)
        self.declare_parameter("send_idle_state_heartbeat", True)

        self._port = int(self.get_parameter("listen_port").value)
        period_ms = max(50, int(self.get_parameter("send_period_ms").value))
        self._hold_last = bool(self.get_parameter("hold_last_on_stale").value)
        self._stale_warn_s = float(self.get_parameter("stale_warn_s").value)

        self._uav_pose_topic = str(self.get_parameter("uav_pose_topic").value)
        self._map_pose_topic = str(self.get_parameter("map_pose_topic").value)
        self._use_map_pose_fallback = bool(
            self.get_parameter("use_map_pose_fallback").value
        )
        self._field_pose_priority_timeout_s = max(
            0.0, float(self.get_parameter("field_pose_priority_timeout_s").value)
        )
        self._field_origin_x_m = float(
            self.get_parameter("field_origin_x_m").value
        )
        self._field_origin_y_m = float(
            self.get_parameter("field_origin_y_m").value
        )
        self._field_origin_yaw_rad = float(
            self.get_parameter("field_origin_yaw_rad").value
        )
        self._input_topic = str(self.get_parameter("input_topic").value)
        self._legacy_input_unit = str(self.get_parameter("legacy_input_unit").value)
        self._fire_target_topic = str(self.get_parameter("fire_target_topic").value)
        self._mission_status_topic = str(
            self.get_parameter("mission_status_topic").value
        )
        self._car_command_topic = str(self.get_parameter("car_command_topic").value)

        self._bounds = FieldBoundsConfig(
            x_min_cm=float(self.get_parameter("field_x_min_cm").value),
            x_max_cm=float(self.get_parameter("field_x_max_cm").value),
            y_min_cm=float(self.get_parameter("field_y_min_cm").value),
            y_max_cm=float(self.get_parameter("field_y_max_cm").value),
            clamp_margin_cm=float(self.get_parameter("clamp_margin_cm").value),
            enforce=bool(self.get_parameter("enforce_field_bounds").value),
        )
        self._car_cmd_filter = CarCommandFilter(
            dedup_window_s=float(self.get_parameter("dedup_window_s").value)
        )
        self._fire_tracker = FireBurstTracker(
            burst_count=max(0, int(self.get_parameter("fire_burst_count").value)),
            interval_s=max(
                0.0,
                float(self.get_parameter("fire_burst_interval_ms").value) / 1000.0,
            ),
        )
        self._send_idle_state_heartbeat = bool(
            self.get_parameter("send_idle_state_heartbeat").value
        )

        self._lock = threading.Lock()
        # 别叫 _clients：rclpy 的 Node 内部也用 _clients 存 graph 实体，
        # 覆盖它会让 executor 在 spin 时把 socket 当成 client 去取 .handle 而崩溃。
        self._peers: List[_PeerConn] = []
        self._uav_pos_cm: Optional[Tuple[int, int]] = None
        self._uav_pos_time = 0.0
        self._field_pose_time = 0.0
        self._mission_state: Tuple[int, int, int] = (0, 0, 0)
        self._has_mission_status = False

        self._seq = 0
        self._frames_sent = 0
        self._peers_dropped = 0
        self._running = True

        self._car_cmd_pub = self.create_publisher(
            CarCommand, self._car_command_topic, 10
        )

        self._server = self._open_server()
        self._accept_thread = threading.Thread(
            target=self._accept_loop, name="pos_link_accept", daemon=True
        )
        self._accept_thread.start()

        self.create_subscription(
            PoseStamped, self._uav_pose_topic, self._on_uav_pose, 10
        )
        if self._use_map_pose_fallback and self._map_pose_topic:
            self.create_subscription(
                PoseStamped, self._map_pose_topic, self._on_map_pose, 10
            )
        self.create_subscription(
            PointStamped, self._input_topic, self._on_legacy_target, 10
        )
        self.create_subscription(
            PointStamped, self._fire_target_topic, self._on_fire_target, 10
        )
        self.create_subscription(
            MissionStatus, self._mission_status_topic, self._on_mission_status, 10
        )

        self.create_timer(period_ms / 1000.0, self._tick)
        self.create_timer(FIRE_POLL_S, self._fire_tick)
        self.create_timer(STATS_PERIOD_S, self._report)

        self.get_logger().info(
            f"pos_link v4 已监听 0.0.0.0:{self._port}（等小车 ESP32-P4/C6 连上来）；"
            f"UAV_POS ← {self._uav_pose_topic} / {self._input_topic}"
            f"({self._legacy_input_unit})；FIRE_POS ← {self._fire_target_topic}；"
            f"UAV_STATE ← {self._mission_status_topic}；"
            f"MISSION_START → {self._car_command_topic}；周期 {period_ms} ms"
        )

    # ---------------- TCP 服务端 ----------------

    def _open_server(self) -> socket.socket:
        srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            srv.bind(("0.0.0.0", self._port))
        except OSError as exc:
            srv.close()
            raise RuntimeError(
                f"端口 {self._port} 绑定失败（是不是已经有一个 bridge 在跑？）：{exc}"
            ) from exc
        srv.listen(4)
        srv.settimeout(ACCEPT_POLL_S)
        return srv

    def _accept_loop(self) -> None:
        """后台线程：接受小车连接，并为每条连接起一个守护读线程。"""
        while self._running:
            try:
                conn, addr = self._server.accept()
            except socket.timeout:
                continue
            except OSError:
                break  # 服务端 socket 被关掉了，正常退出

            try:
                # 12B 小包，攒包只会让对端多等几十毫秒
                conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                conn.setsockopt(socket.SOL_SOCKET, socket.SO_KEEPALIVE, 1)
            except OSError:
                pass
            conn.settimeout(SOCK_TIMEOUT_S)

            peer = _PeerConn(sock=conn, addr=(addr[0], int(addr[1])))
            with self._lock:
                self._peers.append(peer)
                count = len(self._peers)

            self.get_logger().info(
                f"小车已接入 {peer.addr[0]}:{peer.addr[1]}（当前 {count} 个连接）"
            )
            threading.Thread(
                target=self._peer_recv_loop,
                args=(peer,),
                name=f"pos_link_recv_{peer.addr[0]}_{peer.addr[1]}",
                daemon=True,
            ).start()

    def _drop_peer(self, peer: _PeerConn, why: str) -> None:
        """幂等移除并关闭连接；重复调用不会重复计数/重复告警。"""
        with self._lock:
            registered = peer in self._peers
            if registered:
                self._peers.remove(peer)
            peer.alive = False
            left = len(self._peers)
            if registered:
                self._peers_dropped += 1

        try:
            peer.sock.close()
        except OSError:
            pass

        if registered:
            self.get_logger().warning(
                f"断开一个小车连接（剩余 {left} 个）：{why}"
            )

    # ---------------- 上行：车 → 派 ----------------

    def _peer_recv_loop(self, peer: _PeerConn) -> None:
        """每条连接一个守护读线程：只解析 0x10 MISSION_START。"""
        reader = RawFrameReader(allowed_types=frozenset({TYPE_MISSION_START}))

        while self._running and peer.alive:
            try:
                data = peer.sock.recv(256)
            except socket.timeout:
                # 正常空闲：链路还在，继续等（不要退出线程）
                continue
            except OSError as exc:
                self._drop_peer(peer, f"接收出错：{exc}")
                return

            if not data:
                self._drop_peer(peer, "对端关闭连接")
                return

            for raw in reader.feed(data):
                mission_id = self._car_cmd_filter.accept(raw)
                if mission_id is None:
                    # 非法类型/魔数/任务号或窗口内重复：静默丢弃
                    continue

                msg = CarCommand()
                msg.header.stamp = self.get_clock().now().to_msg()
                msg.mission_id = mission_id
                msg.seq = raw.seq
                self._car_cmd_pub.publish(msg)
                self.get_logger().info(
                    f"收到 MISSION_START：mission_id={mission_id} seq={raw.seq} "
                    f"→ {self._car_command_topic}"
                )

    # ---------------- 下行：派 → 车 ----------------

    def _next_seq(self) -> int:
        """所有下行帧共用同一个 0..255 自增序号（受 _lock 保护）。"""
        with self._lock:
            seq = self._seq
            self._seq = (self._seq + 1) & 0xFF
            return seq

    def _send_frame(self, frame: bytes, label: str) -> int:
        """向所有在线连接发送同一帧；每条连接发送时必须持有其 send_lock。"""
        with self._lock:
            peers = [p for p in self._peers if p.alive]

        if not peers:
            return 0

        broken: List[Tuple[_PeerConn, OSError]] = []
        sent = 0
        for peer in peers:
            try:
                # 同一连接的 sendall 必须串行，否则多线程可能把帧切碎交错
                with peer.send_lock:
                    if not peer.alive:
                        continue
                    peer.sock.sendall(frame)
                    sent += 1
            except OSError as exc:
                broken.append((peer, exc))

        if sent > 0:
            with self._lock:
                self._frames_sent += sent
        for peer, exc in broken:
            self._drop_peer(peer, f"{label} 发送失败：{exc}")
        return sent

    def _send_uav_pos(self, x_cm: int, y_cm: int) -> int:
        frame = build_uav_pos_frame(x_cm, y_cm, self._next_seq())
        ok = self._send_frame(frame, "UAV_POS")
        if ok > 0:
            self.get_logger().info(
                f"已下发 UAV_POS seq={frame[3]} x={x_cm} y={y_cm}（{ok} 个连接）",
                throttle_duration_sec=5.0,
            )
        return ok

    def _send_fire_pos(self, x_cm: int, y_cm: int) -> int:
        frame = build_fire_pos_frame(x_cm, y_cm, self._next_seq())
        ok = self._send_frame(frame, "FIRE_POS")
        if ok > 0:
            self.get_logger().info(
                f"已下发 FIRE_POS seq={frame[3]} x={x_cm} y={y_cm}（{ok} 个连接）",
                throttle_duration_sec=1.0,
            )
        return ok

    def _send_uav_state(self, state: int, mission_id: int, flags: int) -> int:
        frame = build_uav_state_frame(
            state & 0xFF, mission_id & 0xFF, flags & 0xFF, self._next_seq()
        )
        ok = self._send_frame(frame, "UAV_STATE")
        if ok > 0:
            self.get_logger().info(
                f"已下发 UAV_STATE seq={frame[3]} state={state & 0xFF} "
                f"mission={mission_id & 0xFF} flags=0x{flags & 0xFF:02X}"
                f"（{ok} 个连接）",
                throttle_duration_sec=5.0,
            )
        return ok

    # ---------------- 话题回调 ----------------

    def _update_uav_pos(
        self, x: float, y: float, unit: str, source: str
    ) -> None:
        """换算 + 校验上游坐标，成功则更新 UAV_POS 缓存。"""
        converted, reason, clamped = convert_and_validate_xy(
            x, y, unit, self._bounds
        )
        if converted is None:
            self.get_logger().warning(
                f"丢弃 {source} 坐标 ({x:.3f}, {y:.3f}) {unit}：{reason}",
                throttle_duration_sec=5.0,
            )
            return
        if clamped:
            self.get_logger().info(
                f"{source} 坐标 ({x:.3f}, {y:.3f}) {unit} 已夹紧到 "
                f"{converted} cm",
                throttle_duration_sec=10.0,
            )

        with self._lock:
            self._uav_pos_cm = converted
            self._uav_pos_time = time.monotonic()

    def _on_uav_pose(self, msg: PoseStamped) -> None:
        """定位节点输出：场地坐标，单位米（优先于 map_pose 回退）。"""
        self._field_pose_time = time.monotonic()
        self._update_uav_pos(
            msg.pose.position.x, msg.pose.position.y, "m", "uav_pose"
        )

    def _on_map_pose(self, msg: PoseStamped) -> None:
        """旁路回退：当 /field/current_pose 未发布时，用 /map/current_pose + 起飞点偏置。"""
        if not self._use_map_pose_fallback:
            return
        if (
            self._field_pose_time > 0.0
            and (time.monotonic() - self._field_pose_time)
            <= self._field_pose_priority_timeout_s
        ):
            return
        fx, fy = apply_field_origin(
            msg.pose.position.x,
            msg.pose.position.y,
            self._field_origin_x_m,
            self._field_origin_y_m,
            self._field_origin_yaw_rad,
        )
        self._update_uav_pos(fx, fy, "m", "map_pose_fallback")

    def _on_legacy_target(self, msg: PointStamped) -> None:
        """兼容旧的手敲测试话题；单位由 legacy_input_unit 决定，默认 cm。"""
        self._update_uav_pos(
            msg.point.x, msg.point.y, self._legacy_input_unit, "legacy_target"
        )

    def _on_fire_target(self, msg: PointStamped) -> None:
        """火源坐标（米）→ 触发 5 帧 × 200 ms 连发。"""
        converted, reason, clamped = convert_and_validate_xy(
            msg.point.x, msg.point.y, "m", self._bounds
        )
        if converted is None:
            self.get_logger().warning(
                f"丢弃火源坐标 ({msg.point.x:.3f}, {msg.point.y:.3f}) m：{reason}",
                throttle_duration_sec=5.0,
            )
            return
        if clamped:
            self.get_logger().info(
                f"火源坐标 ({msg.point.x:.3f}, {msg.point.y:.3f}) m 已夹紧到 "
                f"{converted} cm",
                throttle_duration_sec=10.0,
            )

        x_cm, y_cm = converted
        self._fire_tracker.trigger(x_cm, y_cm)
        # 立即发第 1 帧，不等 50 ms 定时器；其余 4 帧由 _fire_tick 补发
        first = self._fire_tracker.poll_due()
        if first is not None:
            self._send_fire_pos(*first)

    def _on_mission_status(self, msg: MissionStatus) -> None:
        """任务状态三元组变化 → 立即回一帧 UAV_STATE（兼作启动 ACK）。"""
        triple = (
            int(msg.state) & 0xFF,
            int(msg.active_mission_id) & 0xFF,
            int(msg.flags) & 0xFF,
        )
        with self._lock:
            changed = (not self._has_mission_status) or triple != self._mission_state
            self._mission_state = triple
            self._has_mission_status = True

        if changed:
            self._send_uav_state(*triple)

    # ---------------- 周期任务 ----------------

    def _tick(self) -> None:
        with self._lock:
            peer_count = len(self._peers)
            target = self._uav_pos_cm
            age = time.monotonic() - self._uav_pos_time
            state, mission_id, flags = self._mission_state
            has_status = self._has_mission_status

        if peer_count == 0:
            self.get_logger().info(
                "还没有小车连上来，等待中……", throttle_duration_sec=10.0
            )
            return

        if target is None:
            self.get_logger().info(
                f"{self._uav_pose_topic} / {self._input_topic} 上还没有坐标，"
                "暂不发送 UAV_POS",
                throttle_duration_sec=10.0,
            )
        elif age > self._stale_warn_s and not self._hold_last:
            self.get_logger().warning(
                f"坐标已 {age:.1f}s 未更新，暂停发送 UAV_POS",
                throttle_duration_sec=5.0,
            )
        else:
            if age > self._stale_warn_s:
                # 保持最后值：对执行机构来说「知道位置但不动」比「突然没指令」安全
                self.get_logger().warning(
                    f"坐标已 {age:.1f}s 未更新，继续下发最后一次值",
                    throttle_duration_sec=10.0,
                )
            self._send_uav_pos(*target)

        # 1 Hz 状态保活：参数为 true 时即使还没收到 /mission/status，
        # 也以 (0,0,0) 发送，让小车知道树莓派还活着。
        if self._send_idle_state_heartbeat or has_status:
            self._send_uav_state(state, mission_id, flags)

    def _fire_tick(self) -> None:
        due = self._fire_tracker.poll_due()
        if due is not None:
            self._send_fire_pos(*due)

    def _report(self) -> None:
        with self._lock:
            peers = len(self._peers)
            sent = self._frames_sent
            dropped = self._peers_dropped
            seq = self._seq
        self.get_logger().info(
            f"统计：已发 {sent} 帧，在线连接 {peers} 个，"
            f"累计断开 {dropped} 次，下一个 seq={seq}"
        )

    # ---------------- 收尾 ----------------

    def destroy_node(self) -> None:
        self._running = False
        server = getattr(self, "_server", None)
        if server is not None:
            try:
                server.close()
            except OSError:
                pass

        with self._lock:
            peers = list(self._peers)
            self._peers.clear()
            for peer in peers:
                peer.alive = False

        for peer in peers:
            try:
                peer.sock.close()
            except OSError:
                pass

        super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = None
    try:
        node = PosLinkBridge()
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
