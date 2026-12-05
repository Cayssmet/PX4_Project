# -*- coding: utf-8 -*-
"""G 题基本部分（选项 1）自主巡逻 ROS 2 节点。

薄包装层：所有安全判定都在纯 Python 的
`competition_g.basic_mission_logic.BasicMissionStateMachine` 中完成，本节点
只做消息翻译与发布，20 Hz 驱动状态机。

    订阅 /flight/status      (FlightStatus)   -> 飞控快照
         /map/current_pose   (PoseStamped)    -> odom 位姿
         /map/current_pose_valid (Bool)       -> 定位有效性
         /car/mission_cmd    (CarCommand)     -> 车端一键启动（mission_id=1）
         /mission/start      (Bool)           -> 手动调试启动
    发布 /flight/command     (FlightCommand)
         /pid/target_pose    (PoseStamped, frame_id="odom")
         /field/current_pose (PoseStamped, frame_id="field", m)
         /mission/status     (MissionStatus)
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

from competition_g.basic_mission_logic import (
    CMD_ARM,
    CMD_DISARM,
    CMD_LAND,
    CMD_PREARM_STREAM,
    CMD_SET_OFFBOARD,
    CMD_STOP_STREAM,
    BasicMissionStateMachine,
    FlightStatusSnapshot,
    Phase,
    PoseSnapshot,
    StepResult,
)

# /flight/status 与位姿话题的陈旧保护：超过该时长没收到新消息，就按链路失效
# 处理，避免拿着僵死的旧快照继续飞。px4_offboard 状态默认 10 Hz、位姿 20 Hz。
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


class BasicMissionNode(Node):
    """20 Hz 驱动 G 题基本部分巡逻状态机的薄 ROS 包装层。"""

    def __init__(self) -> None:
        super().__init__("basic_mission_node")

        # ---- 航点 / 场地 ----
        self.declare_parameter("takeoff_alt_m", 1.8)
        self.declare_parameter("home_field_x_m", 0.35)
        self.declare_parameter("home_field_y_m", 0.35)
        self.declare_parameter("field_scale", 1.0)
        self.declare_parameter("patrol_axis", "y_first")
        self.declare_parameter("x_min_m", 0.55)
        self.declare_parameter("x_max_m", 4.25)
        self.declare_parameter(
            "y_rows_m", [0.55, 1.20, 2.00, 2.80, 3.35]
        )
        self.declare_parameter(
            "x_cols_m", [0.55, 1.20, 2.00, 2.80, 3.60, 4.25]
        )
        self.declare_parameter("y_min_m", 0.55)
        self.declare_parameter("y_max_m", 3.35)
        self.declare_parameter("return_safe_y_m", 0.0)
        self.declare_parameter("fence_x_min_m", 0.05)
        self.declare_parameter("fence_x_max_m", 4.55)
        self.declare_parameter("fence_y_min_m", 0.05)
        self.declare_parameter("fence_y_max_m", 3.75)
        self.declare_parameter("scale_fence_with_field", True)
        self.declare_parameter("takeoff_inset_m", 0.15)

        # ---- 时序 ----
        self.declare_parameter("waypoint_dwell_sec", 1.0)
        self.declare_parameter("home_dwell_sec", 2.0)
        self.declare_parameter("wp_tol_m", 0.18)
        self.declare_parameter("prearm_sec", 1.5)
        self.declare_parameter("offboard_timeout_s", 8.0)
        self.declare_parameter("arm_timeout_s", 8.0)
        self.declare_parameter("alt_tol_m", 0.20)
        self.declare_parameter("alt_hold_s", 1.0)
        self.declare_parameter("land_height_max_m", 0.35)
        self.declare_parameter("land_confirm_s", 1.0)
        self.declare_parameter("takeoff_timeout_s", 20.0)
        self.declare_parameter("waypoint_timeout_s", 35.0)
        self.declare_parameter("return_timeout_s", 35.0)
        self.declare_parameter("health_loss_timeout_s", 1.0)

        # ---- 坐标系 / 发布 ----
        self.declare_parameter("map_frame", "odom")
        self.declare_parameter("hold_yaw_rad", 0.0)
        self.declare_parameter("field_publish_period_s", 1.0)
        self.declare_parameter("print_status", True)

        self._map_frame = str(self._param("map_frame"))
        self._print_status = bool(self._param("print_status"))
        hold_yaw = float(self._param("hold_yaw_rad"))
        self._hold_yaw = hold_yaw if math.isfinite(hold_yaw) else None
        self._field_publish_period_s = max(
            0.0, float(self._param("field_publish_period_s"))
        )

        self._logic = BasicMissionStateMachine(
            takeoff_alt_m=float(self._param("takeoff_alt_m")),
            home_field_x_m=float(self._param("home_field_x_m")),
            home_field_y_m=float(self._param("home_field_y_m")),
            field_scale=float(self._param("field_scale")),
            patrol_axis=str(self._param("patrol_axis")),
            x_min_m=float(self._param("x_min_m")),
            x_max_m=float(self._param("x_max_m")),
            y_rows_m=tuple(
                float(v) for v in list(self._param("y_rows_m"))
            ),
            x_cols_m=tuple(
                float(v) for v in list(self._param("x_cols_m"))
            ),
            y_min_m=float(self._param("y_min_m")),
            y_max_m=float(self._param("y_max_m")),
            return_safe_y_m=float(self._param("return_safe_y_m")),
            fence_x_min_m=float(self._param("fence_x_min_m")),
            fence_x_max_m=float(self._param("fence_x_max_m")),
            fence_y_min_m=float(self._param("fence_y_min_m")),
            fence_y_max_m=float(self._param("fence_y_max_m")),
            scale_fence_with_field=bool(
                self._param("scale_fence_with_field")
            ),
            takeoff_inset_m=float(self._param("takeoff_inset_m")),
            waypoint_dwell_sec=float(self._param("waypoint_dwell_sec")),
            home_dwell_sec=float(self._param("home_dwell_sec")),
            wp_tol_m=float(self._param("wp_tol_m")),
            prearm_sec=float(self._param("prearm_sec")),
            offboard_timeout_s=float(self._param("offboard_timeout_s")),
            arm_timeout_s=float(self._param("arm_timeout_s")),
            alt_tol_m=float(self._param("alt_tol_m")),
            alt_hold_s=float(self._param("alt_hold_s")),
            land_height_max_m=float(self._param("land_height_max_m")),
            land_confirm_s=float(self._param("land_confirm_s")),
            takeoff_timeout_s=float(self._param("takeoff_timeout_s")),
            waypoint_timeout_s=float(self._param("waypoint_timeout_s")),
            return_timeout_s=float(self._param("return_timeout_s")),
            health_loss_timeout_s=float(
                self._param("health_loss_timeout_s")
            ),
        )

        # ---- 输入缓存 ----
        self._status = FlightStatusSnapshot()
        self._status_received_time: float | None = None
        self._pose_x = 0.0
        self._pose_y = 0.0
        self._pose_received = False
        self._pose_frame_ok = False
        self._pose_coords_ok = False
        self._pose_valid_message = False
        self._pose_time: float | None = None
        self._pose_valid_time: float | None = None

        self._sequence = 0
        self._last_phase = Phase.IDLE
        self._last_field_publish = -math.inf

        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)

        self._command_publisher = self.create_publisher(
            FlightCommand, "/flight/command", qos
        )
        self._target_publisher = self.create_publisher(
            PoseStamped, "/pid/target_pose", qos
        )
        self._field_pose_publisher = self.create_publisher(
            PoseStamped, "/field/current_pose", qos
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
            CarCommand, "/car/mission_cmd", self._on_car_command, qos
        )
        self.create_subscription(
            Bool, "/mission/start", self._on_start_request, qos
        )

        self.create_timer(0.05, self._tick)

        self.get_logger().info(
            "basic_mission_node v0.3.0 已启动：起飞高度=%.2f m，field_scale=%.2f，"
            "H=(%.2f, %.2f) m，围栏 x[%.2f, %.2f] y[%.2f, %.2f] m，"
            "蛇形航点=%d 个"
            % (
                self._logic.takeoff_alt_m,
                self._logic.field_scale,
                self._logic.home_field_x_m,
                self._logic.home_field_y_m,
                *self._logic.fence_field,
                self._logic.total_waypoints,
            )
        )
        self.get_logger().info(
            "等待 /car/mission_cmd mission_id=1 或 /mission/start=true；"
            "enable_uplink 由 px4_offboard 决定（默认 false 安全锁）"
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
            self._pose_frame_ok = False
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
        self._pose_frame_ok = True
        self._pose_coords_ok = True

    def _on_pose_valid(self, message: Bool) -> None:
        self._pose_valid_message = bool(message.data)
        self._pose_valid_time = self._now()

    def _on_car_command(self, message: CarCommand) -> None:
        accepted, reason = self._logic.handle_car_command(
            message.mission_id,
            message.seq,
            self._status_snapshot(),
            self._pose_snapshot(),
            self._now(),
        )
        if accepted:
            self.get_logger().info(reason)
        else:
            self.get_logger().warning(reason)

    def _on_start_request(self, message: Bool) -> None:
        if not message.data:
            return
        ok, reason = self._logic.start(
            self._status_snapshot(), self._pose_snapshot(), self._now()
        )
        if ok:
            self.get_logger().info("收到 /mission/start=true，启动成功：%s" % reason)
        else:
            self.get_logger().warning(
                "收到 /mission/start=true，但拒绝启动：%s" % reason
            )

    # ------------------------------------------------------------------
    # 快照（带陈旧保护）
    # ------------------------------------------------------------------
    def _pose_snapshot(self) -> PoseSnapshot:
        now = self._now()
        fresh = (
            self._pose_received
            and self._pose_frame_ok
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
        # 陈旧快照绝不能用于落地确认：即使最后一帧是 landed=true，
        # 也可能已经过去很久。保守地按“仍在空中”处理，让状态机继续保持
        # LANDING 等待新鲜状态，避免提前 CMD_DISARM。
        return FlightStatusSnapshot(
            communication_ok=False,
            ev_healthy=False,
            armed=status.armed,
            in_offboard=status.in_offboard,
            landed=False,
            airborne=True,
            height_valid=False,
            current_height=status.current_height,
            manual_override_latched=status.manual_override_latched,
        )

    # ------------------------------------------------------------------
    # 主循环
    # ------------------------------------------------------------------
    def _tick(self) -> None:
        now = self._now()
        result = self._logic.step(
            self._status_snapshot(), self._pose_snapshot(), False, now
        )
        self._publish_result(result, now)
        self._publish_field_pose(now)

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
        elif result.event and self._print_status:
            self.get_logger().info(
                "阶段 %s：%s" % (result.phase.value, result.event)
            )

    def _publish_result(self, result: StepResult, now: float) -> None:
        stamp = self.get_clock().now().to_msg()

        if result.setpoint is not None:
            target = PoseStamped()
            target.header.stamp = stamp
            target.header.frame_id = self._map_frame
            target.pose.position.x = float(result.setpoint[0])
            target.pose.position.y = float(result.setpoint[1])
            target.pose.position.z = float(self._logic.takeoff_alt_m)
            if self._hold_yaw is None:
                target.pose.orientation.w = 1.0
            else:
                target.pose.orientation.z = math.sin(self._hold_yaw / 2.0)
                target.pose.orientation.w = math.cos(self._hold_yaw / 2.0)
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
        status.active_mission_id = int(result.active_mission_id)
        status.flags = int(result.flags)
        status.current_waypoint_index = int(result.current_waypoint_index)
        status.total_waypoints = int(result.total_waypoints)
        self._mission_status_publisher.publish(status)

    def _publish_field_pose(self, now: float) -> None:
        """按 field_publish_period_s 输出场地坐标给 pos_link（它再 1 Hz 发小车）。

        起飞点未锁存时状态机把当前位姿当参考原点，直接输出 H 点，方便上电
        地面测试与小车显示。
        """
        if now - self._last_field_publish < self._field_publish_period_s:
            return
        pose = self._pose_snapshot()
        if not pose.valid:
            return
        field_x, field_y = self._logic.odom_to_field(pose.x, pose.y)
        status = self._status_snapshot()

        message = PoseStamped()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = "field"
        message.pose.position.x = float(field_x)
        message.pose.position.y = float(field_y)
        message.pose.position.z = (
            float(status.current_height) if status.height_valid else 0.0
        )
        message.pose.orientation.w = 1.0
        self._field_pose_publisher.publish(message)
        self._last_field_publish = now


def main(args=None) -> None:
    rclpy.init(args=args)
    node = BasicMissionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
