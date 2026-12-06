# -*- coding: utf-8 -*-
"""competition_g 自动 Offboard 实飞验证 ROS 2 节点。

只做消息翻译与发布：所有安全判定都在纯 Python 的
`competition_g.offboard_test_logic.OffboardTestStateMachine` 中完成，
以便在本机无 ROS 环境下用 pytest 钉死。
"""

from __future__ import annotations

import math
import time

from geometry_msgs.msg import PoseStamped
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool

from uav_interfaces.msg import (
    CarCommand,
    FlightCommand,
    FlightStatus,
    MissionStatus,
)

from competition_g.offboard_test_logic import (
    FLAG_ARMED,
    FLAG_EV_READY,
    FLAG_MANUAL_OVERRIDE,
    CMD_ARM,
    CMD_DISARM,
    CMD_LAND,
    CMD_PREARM_STREAM,
    CMD_SET_OFFBOARD,
    CMD_STOP_STREAM,
    FlightStatusSnapshot,
    OffboardTestStateMachine,
    Phase,
    PoseSnapshot,
    StepResult,
    mission_mode_from_id,
)

# /flight/status 与位姿话题的陈旧保护：超过该时长没收到新消息，就按链路失效
# 处理（communication_ok/ev_healthy=false、pose_valid=false），避免拿着僵死
# 的旧快照继续飞。px4_offboard 状态默认 10 Hz、位姿默认 20 Hz，0.5 s 足够宽。
STATUS_STALE_TIMEOUT_S = 0.5
POSE_STALE_TIMEOUT_S = 0.5

COMMAND_NAMES = {
    CMD_PREARM_STREAM: "CMD_PREARM_STREAM",
    CMD_SET_OFFBOARD: "CMD_SET_OFFBOARD",
    CMD_ARM: "CMD_ARM",
    CMD_LAND: "CMD_LAND",
    CMD_DISARM: "CMD_DISARM",
    CMD_STOP_STREAM: "CMD_STOP_STREAM",
}


class OffboardTestNode(Node):
    """20 Hz 驱动 Offboard 验证状态机的薄 ROS 包装层。"""

    def __init__(self) -> None:
        super().__init__("offboard_test_node")

        self.declare_parameter("test_mode", "hover")
        self.declare_parameter("takeoff_alt_m", 1.2)
        self.declare_parameter("hover_sec", 10.0)
        self.declare_parameter("line_dist_m", 0.6)
        self.declare_parameter("box_size_m", 0.8)
        self.declare_parameter("dwell_sec", 3.0)
        self.declare_parameter("geofence_radius_m", 2.0)
        self.declare_parameter("auto_start", False)
        self.declare_parameter("start_delay_s", 3.0)
        self.declare_parameter("prearm_sec", 1.5)
        self.declare_parameter("offboard_timeout_s", 5.0)
        self.declare_parameter("arm_timeout_s", 5.0)
        self.declare_parameter("alt_tol_m", 0.15)
        self.declare_parameter("alt_hold_s", 1.0)
        self.declare_parameter("wp_tol_m", 0.15)
        self.declare_parameter("land_confirm_s", 1.0)
        self.declare_parameter("takeoff_timeout_s", 15.0)
        self.declare_parameter("waypoint_timeout_s", 20.0)
        self.declare_parameter("health_loss_timeout_s", 1.0)
        self.declare_parameter("map_frame", "odom")
        self.declare_parameter("patrol_alt_m", 1.8)
        self.declare_parameter("patrol_dwell_sec", 0.5)
        self.declare_parameter("patrol_home_dwell_sec", 2.0)
        self.declare_parameter("patrol_takeoff_timeout_s", 20.0)
        self.declare_parameter("patrol_waypoint_timeout_s", 30.0)
        self.declare_parameter("patrol_origin_x_m", 0.35)
        self.declare_parameter("patrol_origin_y_m", 0.35)
        self.declare_parameter("patrol_geofence_margin_m", 0.35)

        self._map_frame = str(self._param("map_frame"))
        self._auto_start = bool(self._param("auto_start"))
        self._logic = OffboardTestStateMachine(
            mode=str(self._param("test_mode")),
            takeoff_alt_m=float(self._param("takeoff_alt_m")),
            hover_sec=float(self._param("hover_sec")),
            line_dist_m=float(self._param("line_dist_m")),
            box_size_m=float(self._param("box_size_m")),
            dwell_sec=float(self._param("dwell_sec")),
            geofence_radius_m=float(self._param("geofence_radius_m")),
            prearm_sec=float(self._param("prearm_sec")),
            offboard_timeout_s=float(self._param("offboard_timeout_s")),
            arm_timeout_s=float(self._param("arm_timeout_s")),
            alt_tol_m=float(self._param("alt_tol_m")),
            alt_hold_s=float(self._param("alt_hold_s")),
            wp_tol_m=float(self._param("wp_tol_m")),
            land_confirm_s=float(self._param("land_confirm_s")),
            takeoff_timeout_s=float(self._param("takeoff_timeout_s")),
            waypoint_timeout_s=float(self._param("waypoint_timeout_s")),
            health_loss_timeout_s=float(self._param("health_loss_timeout_s")),
            start_delay_s=float(self._param("start_delay_s")),
            patrol_alt_m=float(self._param("patrol_alt_m")),
            patrol_dwell_sec=float(self._param("patrol_dwell_sec")),
            patrol_home_dwell_sec=float(self._param("patrol_home_dwell_sec")),
            patrol_takeoff_timeout_s=float(
                self._param("patrol_takeoff_timeout_s")
            ),
            patrol_waypoint_timeout_s=float(
                self._param("patrol_waypoint_timeout_s")
            ),
            patrol_origin_x_m=float(self._param("patrol_origin_x_m")),
            patrol_origin_y_m=float(self._param("patrol_origin_y_m")),
            patrol_geofence_margin_m=float(
                self._param("patrol_geofence_margin_m")
            ),
        )

        self._status = FlightStatusSnapshot()
        self._status_received_time: float | None = None
        self._pose_x = 0.0
        self._pose_y = 0.0
        self._pose_received = False
        self._pose_coords_ok = False
        self._pose_valid_message = False
        self._pose_time: float | None = None
        self._pose_valid_time: float | None = None
        self._pid_target_reached = False
        self._last_published_setpoint: tuple[float, float] | None = None
        self._sequence = 0
        self._last_phase = Phase.IDLE
        self._auto_start_deadline: float | None = None

        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)

        self._command_publisher = self.create_publisher(
            FlightCommand, "/flight/command", qos
        )
        self._target_publisher = self.create_publisher(
            PoseStamped, "/pid/target_pose", qos
        )
        self._visual_mode_publisher = self.create_publisher(
            Bool, "/pid/visual_mode", qos
        )
        self._mission_status_publisher = self.create_publisher(
            MissionStatus, "/mission/status", qos
        )

        self.create_subscription(
            FlightStatus, "/flight/status", self._on_flight_status, qos
        )
        self.create_subscription(
            PoseStamped, "/map/current_pose", self._on_pose, qos
        )
        self.create_subscription(
            Bool, "/map/current_pose_valid", self._on_pose_valid, qos
        )
        self.create_subscription(
            Bool, "/pid/target_reached", self._on_target_reached, qos
        )
        self.create_subscription(
            Bool, "/offboard_test/start", self._on_start_request, qos
        )
        self.create_subscription(
            CarCommand, "/car/mission_cmd", self._on_car_command, qos
        )

        self.create_timer(0.05, self._tick)

        self.get_logger().info(
            "offboard_test_node v0.2.0 已启动：mode=%s，起飞高度=%.2f m，"
            "auto_start=%s，start_delay=%.1f s，enable_uplink 由 px4_offboard 决定"
            % (
                self._logic.mode,
                self._logic.takeoff_alt_m,
                self._auto_start,
                self._logic.start_delay_s,
            )
        )
        if self._auto_start:
            self.get_logger().warning(
                "auto_start=true：门控就绪后 %.1f s 将自动起飞，确保现场已清空"
                % self._logic.start_delay_s
            )

    # ------------------------------------------------------------------
    # 参数与时间
    # ------------------------------------------------------------------
    def _param(self, name: str):
        return self.get_parameter(name).value

    @staticmethod
    def _now() -> float:
        return time.monotonic()

    # ------------------------------------------------------------------
    # 订阅回调
    # ------------------------------------------------------------------
    def _on_flight_status(self, message: FlightStatus) -> None:
        self._status_received_time = self._now()
        self._status = FlightStatusSnapshot(
            communication_ok=bool(message.communication_ok),
            ev_healthy=bool(message.ev_healthy),
            armed=bool(message.armed),
            in_offboard=bool(message.in_offboard),
            landed=bool(message.landed),
            airborne=bool(message.airborne),
            height_valid=bool(message.height_valid),
            current_height=float(message.current_height),
            manual_override_latched=bool(message.manual_override_latched),
        )

    def _on_pose(self, message: PoseStamped) -> None:
        if message.header.frame_id != self._map_frame:
            self._pose_coords_ok = False
            return
        x = float(message.pose.position.x)
        y = float(message.pose.position.y)
        if not (math.isfinite(x) and math.isfinite(y)):
            self._pose_coords_ok = False
            return
        self._pose_x = x
        self._pose_y = y
        self._pose_time = self._now()
        self._pose_received = True
        self._pose_coords_ok = True

    def _on_pose_valid(self, message: Bool) -> None:
        self._pose_valid_message = bool(message.data)
        self._pose_valid_time = self._now()

    def _on_target_reached(self, message: Bool) -> None:
        self._pid_target_reached = bool(message.data)

    def _on_start_request(self, message: Bool) -> None:
        if message.data:
            self._request_start("收到 /offboard_test/start=true")

    def _on_car_command(self, message: CarCommand) -> None:
        mode = mission_mode_from_id(message.mission_id)
        if mode is None:
            self.get_logger().info(
                "忽略 CarCommand mission_id=%d（本节点支持 1=patrol_m1、3=hover、4=box）"
                % int(message.mission_id)
            )
            return
        if not self._logic.set_mode(mode):
            self.get_logger().warning(
                "已忽略 CarCommand mission_id=%d：状态机已在运行，不能中途改模式"
                % int(message.mission_id)
            )
            return
        self.get_logger().info(
            "CarCommand mission_id=%d -> test_mode=%s"
            % (int(message.mission_id), mode)
        )
        self._request_start("收到 CarCommand mission_id=%d" % int(message.mission_id))

    # ------------------------------------------------------------------
    # 启动
    # ------------------------------------------------------------------
    def _pose_snapshot(self) -> PoseSnapshot:
        now = self._now()
        fresh = (
            self._pose_received
            and self._pose_coords_ok
            and self._pose_valid_message
            and self._pose_time is not None
            and self._pose_valid_time is not None
            and now - self._pose_time <= POSE_STALE_TIMEOUT_S
            and now - self._pose_valid_time <= POSE_STALE_TIMEOUT_S
        )
        return PoseSnapshot(valid=fresh, x=self._pose_x, y=self._pose_y)

    def _status_snapshot(self) -> FlightStatusSnapshot:
        """`/flight/status` 超时未更新时，强制按通信与 EV 失效处理。"""
        if self._status_received_time is None:
            return FlightStatusSnapshot()
        if self._now() - self._status_received_time <= STATUS_STALE_TIMEOUT_S:
            return self._status
        status = self._status
        return FlightStatusSnapshot(
            communication_ok=False,
            ev_healthy=False,
            armed=status.armed,
            in_offboard=status.in_offboard,
            landed=status.landed,
            airborne=status.airborne,
            height_valid=status.height_valid,
            current_height=status.current_height,
            manual_override_latched=status.manual_override_latched,
        )

    def _request_start(self, reason: str) -> bool:
        ok, message = self._logic.start(
            self._status_snapshot(), self._pose_snapshot(), self._now()
        )
        if ok:
            self.get_logger().info(
                "%s，启动成功：起飞点=(%.3f, %.3f) m，模式=%s，航点数=%d"
                % (
                    reason,
                    self._logic.origin_x,
                    self._logic.origin_y,
                    self._logic.mode,
                    self._logic.total_waypoints,
                )
            )
        else:
            self.get_logger().warning("%s，但拒绝启动：%s" % (reason, message))
        return ok

    def _maybe_auto_start(self, now: float) -> None:
        ok, reason = self._logic.evaluate_gate(
            self._status_snapshot(), self._pose_snapshot()
        )
        if not ok:
            if self._auto_start_deadline is not None:
                self.get_logger().warning("自动启动已取消：%s" % reason)
            self._auto_start_deadline = None
            return
        if self._auto_start_deadline is None:
            self._auto_start_deadline = now + self._logic.start_delay_s
            self.get_logger().warning(
                "启动门控已就绪，%.1f s 后自动起飞"
                % self._logic.start_delay_s
            )
        elif now >= self._auto_start_deadline:
            self._auto_start_deadline = None
            self._request_start("auto_start 倒计时结束")

    # ------------------------------------------------------------------
    # 主循环
    # ------------------------------------------------------------------
    def _tick(self) -> None:
        now = self._now()
        if self._auto_start and self._logic.phase is Phase.IDLE:
            self._maybe_auto_start(now)

        result = self._logic.step(
            self._status_snapshot(),
            self._pose_snapshot(),
            self._pid_target_reached,
            now,
        )
        self._publish_result(result)

        if result.phase is not self._last_phase:
            text = "阶段 %s -> %s" % (
                self._last_phase.value,
                result.phase.value,
            )
            if result.event:
                text += "：%s" % result.event
            if result.phase is Phase.ABORTED:
                self.get_logger().error(text)
            elif result.phase in (Phase.LANDING, Phase.DISARMING):
                self.get_logger().warning(text)
            else:
                self.get_logger().info(text)
            self._last_phase = result.phase
        elif result.event:
            # 航点切换不改变 Phase，但事件必须进日志便于复盘。
            self.get_logger().info("阶段 %s：%s" % (result.phase.value, result.event))

    def _publish_result(self, result: StepResult) -> None:
        stamp = self.get_clock().now().to_msg()

        # 先关闭视觉接管并刷新目标，最后才发飞控命令：PREARM 开始推流时
        # PID 已经拿到起飞点目标，避免用上一拍的旧目标起流。
        visual_mode = Bool()
        visual_mode.data = False
        self._visual_mode_publisher.publish(visual_mode)

        if result.setpoint is not None:
            setpoint = (float(result.setpoint[0]), float(result.setpoint[1]))
            if (
                self._last_published_setpoint is None
                or math.hypot(
                    setpoint[0] - self._last_published_setpoint[0],
                    setpoint[1] - self._last_published_setpoint[1],
                )
                > 1.0e-9
            ):
                # 换航点后旧目标的 target_reached 立即作废，避免提前开始稳停。
                self._pid_target_reached = False
            self._last_published_setpoint = setpoint

            target = PoseStamped()
            target.header.stamp = stamp
            target.header.frame_id = self._map_frame
            target.pose.position.x = setpoint[0]
            target.pose.position.y = setpoint[1]
            target.pose.position.z = self._logic.takeoff_alt_m
            target.pose.orientation.w = 1.0
            self._target_publisher.publish(target)

        if result.flight_command is not None:
            command = FlightCommand()
            command.header.stamp = stamp
            command.command = int(result.flight_command)
            self._sequence += 1
            command.seq = self._sequence
            command.target_altitude_m = (
                float(result.target_altitude_m)
                if result.target_altitude_m is not None
                else float("nan")
            )
            self._command_publisher.publish(command)
            name = COMMAND_NAMES.get(
                command.command, "CMD_%d" % command.command
            )
            extra = (
                "，目标高度=%.2f m" % command.target_altitude_m
                if math.isfinite(command.target_altitude_m)
                else ""
            )
            self.get_logger().info(
                "→ /flight/command %s seq=%d%s"
                % (name, command.seq, extra)
            )

        self._publish_mission_status(result, stamp)

    def _publish_mission_status(self, result: StepResult, stamp) -> None:
        status = MissionStatus()
        status.header.stamp = stamp
        status.state = int(result.mission_state)
        status.active_mission_id = int(self._logic.mission_id)

        flags = 0
        status_snapshot = self._status_snapshot()
        if status_snapshot.ev_healthy:
            flags |= FLAG_EV_READY
        if status_snapshot.armed:
            flags |= FLAG_ARMED
        if status_snapshot.manual_override_latched:
            flags |= FLAG_MANUAL_OVERRIDE
        status.flags = flags

        status.current_waypoint_index = int(self._logic.current_waypoint_index)
        status.total_waypoints = int(self._logic.total_waypoints)
        self._mission_status_publisher.publish(status)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = OffboardTestNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
