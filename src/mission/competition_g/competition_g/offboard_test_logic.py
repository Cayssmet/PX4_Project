# -*- coding: utf-8 -*-
"""competition_g 自动 Offboard 实飞验证状态机（纯 Python，零 rclpy 依赖）。

本模块只做决策，不订阅话题、不写串口，便于在本机用 pytest 覆盖全部安全逻辑。
ROS 2 节点 `offboard_test_node.py` 只负责把消息翻译成这里的快照，再把返回的
命令/设定点发布出去。

内部阶段：
    IDLE -> PREARM -> WAIT_OFFBOARD -> ARMING -> TAKEOFF -> WAYPOINT
         -> LANDING -> DISARMING -> DONE / ABORTED

三种渐进式验证模式：
    hover  原地起飞到 takeoff_alt_m，悬停 hover_sec 后降落；
    line   原点稳停 dwell_sec -> (line_dist_m, 0) -> 原点，每点稳停；
    box    原点稳停 -> (d,0) -> (d,d) -> (0,d) -> (0,0)，每点稳停。
"""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
import math

# ---------------------------------------------------------------------------
# FlightCommand.msg（必须逐值一致）
# ---------------------------------------------------------------------------
CMD_NONE = 0
CMD_PREARM_STREAM = 1
CMD_SET_OFFBOARD = 2
CMD_ARM = 3
CMD_LAND = 4
CMD_DISARM = 5
CMD_STOP_STREAM = 6
CMD_RESET_OVERRIDE = 7

# ---------------------------------------------------------------------------
# MissionStatus.msg 状态码
# ---------------------------------------------------------------------------
STATE_IDLE = 0
STATE_READY = 1
STATE_TAKEOFF = 2
STATE_PATROL = 3
STATE_RETURN_HOME = 7
STATE_LANDING = 8
STATE_DONE = 9
STATE_ABORTED = 10

# MissionStatus.msg flags
FLAG_EV_READY = 1
FLAG_ARMED = 2
FLAG_FIRE_FOUND = 4
FLAG_DROPPED = 8
FLAG_MANUAL_OVERRIDE = 16

MODE_PATROL_M1 = "patrol_m1"
MODE_HOVER = "hover"
MODE_LINE = "line"
MODE_BOX = "box"
SUPPORTED_MODES = (MODE_PATROL_M1, MODE_HOVER, MODE_LINE, MODE_BOX)

# CarCommand.mission_id -> 执行模式（2/5 发挥部分视觉投放后续接入）
MISSION_ID_TO_MODE = {
    1: MODE_PATROL_M1,
    3: MODE_HOVER,
    4: MODE_BOX,
}
MODE_TO_MISSION_ID = {
    MODE_PATROL_M1: 1,
    MODE_HOVER: 3,
    MODE_LINE: 0,
    MODE_BOX: 4,
}


class Phase(Enum):
    """内部细粒度阶段。"""

    IDLE = "idle"
    PREARM = "prearm"
    WAIT_OFFBOARD = "wait_offboard"
    ARMING = "arming"
    TAKEOFF = "takeoff"
    WAYPOINT = "waypoint"
    LANDING = "landing"
    DISARMING = "disarming"
    DONE = "done"
    ABORTED = "aborted"


# 运行态：从 PREARM 到 DISARMING 都属于“已启动”，人工接管熔断对它们生效。
ACTIVE_PHASES = frozenset(
    {
        Phase.PREARM,
        Phase.WAIT_OFFBOARD,
        Phase.ARMING,
        Phase.TAKEOFF,
        Phase.WAYPOINT,
        Phase.LANDING,
        Phase.DISARMING,
    }
)

PHASE_TO_MISSION_STATE = {
    Phase.IDLE: STATE_IDLE,
    Phase.PREARM: STATE_READY,
    Phase.WAIT_OFFBOARD: STATE_READY,
    Phase.ARMING: STATE_READY,
    Phase.TAKEOFF: STATE_TAKEOFF,
    Phase.WAYPOINT: STATE_PATROL,
    Phase.LANDING: STATE_LANDING,
    Phase.DISARMING: STATE_LANDING,
    Phase.DONE: STATE_DONE,
    Phase.ABORTED: STATE_ABORTED,
}


def mission_mode_from_id(mission_id) -> str | None:
    """CarCommand.mission_id 映射到验证模式；未知选项返回 None。

    注意函数名不能以 ``test`` 开头，否则 pytest 会把导入到测试模块里的它
    当成测试函数收集。
    """
    try:
        value = int(mission_id)
    except (TypeError, ValueError):
        return None
    return MISSION_ID_TO_MODE.get(value)


@dataclass
class FlightStatusSnapshot:
    """`/flight/status`（FlightStatus.msg）的纯数据快照。"""

    communication_ok: bool = False
    ev_healthy: bool = False
    armed: bool = False
    in_offboard: bool = False
    landed: bool = False
    airborne: bool = False
    height_valid: bool = False
    current_height: float = 0.0
    manual_override_latched: bool = False


@dataclass
class PoseSnapshot:
    """`/map/current_pose` + `/map/current_pose_valid` 的纯数据快照。"""

    valid: bool = False
    x: float = 0.0
    y: float = 0.0


@dataclass
class StepResult:
    """一拍状态机的输出。"""

    phase: Phase
    mission_state: int
    flight_command: int | None = None
    target_altitude_m: float | None = None
    setpoint: tuple[float, float] | None = None
    event: str = ""


class OffboardTestStateMachine:
    """自动 Offboard 验证状态机。

    时间全部由调用方传入（`step(..., now_s)`），因此单测可以随意快进。
    """

    def __init__(
        self,
        *,
        mode: str = MODE_HOVER,
        takeoff_alt_m: float = 1.2,
        hover_sec: float = 10.0,
        line_dist_m: float = 0.6,
        box_size_m: float = 0.8,
        dwell_sec: float = 3.0,
        geofence_radius_m: float = 2.0,
        prearm_sec: float = 1.5,
        offboard_timeout_s: float = 5.0,
        arm_timeout_s: float = 5.0,
        alt_tol_m: float = 0.15,
        alt_hold_s: float = 1.0,
        wp_tol_m: float = 0.15,
        land_confirm_s: float = 1.0,
        takeoff_timeout_s: float = 15.0,
        waypoint_timeout_s: float = 20.0,
        health_loss_timeout_s: float = 1.0,
        start_delay_s: float = 3.0,
        patrol_alt_m: float = 1.8,
        patrol_dwell_sec: float = 0.5,
        patrol_home_dwell_sec: float = 2.0,
        patrol_takeoff_timeout_s: float = 20.0,
        patrol_waypoint_timeout_s: float = 30.0,
        patrol_origin_x_m: float = 0.35,
        patrol_origin_y_m: float = 0.35,
        patrol_field_x_min_m: float = 0.0,
        patrol_field_x_max_m: float = 4.8,
        patrol_field_y_min_m: float = 0.0,
        patrol_field_y_max_m: float = 4.0,
        patrol_geofence_margin_m: float = 0.35,
    ) -> None:
        self.mode = str(mode).strip().lower()
        if self.mode not in SUPPORTED_MODES:
            raise ValueError(f"不支持的 test_mode: {mode!r}")
        self.takeoff_alt_m = _require_positive(takeoff_alt_m, "takeoff_alt_m")
        self.hover_sec = _require_non_negative(hover_sec, "hover_sec")
        self.line_dist_m = _require_positive(line_dist_m, "line_dist_m")
        self.box_size_m = _require_positive(box_size_m, "box_size_m")
        self.dwell_sec = _require_non_negative(dwell_sec, "dwell_sec")
        self.geofence_radius_m = _require_positive(
            geofence_radius_m, "geofence_radius_m"
        )
        self.prearm_sec = _require_non_negative(prearm_sec, "prearm_sec")
        self.offboard_timeout_s = _require_positive(
            offboard_timeout_s, "offboard_timeout_s"
        )
        self.arm_timeout_s = _require_positive(arm_timeout_s, "arm_timeout_s")
        self.alt_tol_m = _require_positive(alt_tol_m, "alt_tol_m")
        self.alt_hold_s = _require_non_negative(alt_hold_s, "alt_hold_s")
        self.wp_tol_m = _require_positive(wp_tol_m, "wp_tol_m")
        self.land_confirm_s = _require_non_negative(land_confirm_s, "land_confirm_s")
        self.takeoff_timeout_s = _require_positive(
            takeoff_timeout_s, "takeoff_timeout_s"
        )
        self.waypoint_timeout_s = _require_positive(
            waypoint_timeout_s, "waypoint_timeout_s"
        )
        self.health_loss_timeout_s = _require_positive(
            health_loss_timeout_s, "health_loss_timeout_s"
        )
        self.start_delay_s = _require_non_negative(start_delay_s, "start_delay_s")
        self.patrol_alt_m = _require_positive(patrol_alt_m, "patrol_alt_m")
        self.patrol_dwell_sec = _require_non_negative(
            patrol_dwell_sec, "patrol_dwell_sec"
        )
        self.patrol_home_dwell_sec = _require_non_negative(
            patrol_home_dwell_sec, "patrol_home_dwell_sec"
        )
        self.patrol_takeoff_timeout_s = _require_positive(
            patrol_takeoff_timeout_s, "patrol_takeoff_timeout_s"
        )
        self.patrol_waypoint_timeout_s = _require_positive(
            patrol_waypoint_timeout_s, "patrol_waypoint_timeout_s"
        )
        self.patrol_origin_x_m = _require_time(patrol_origin_x_m)
        self.patrol_origin_y_m = _require_time(patrol_origin_y_m)
        self.patrol_field_x_min_m = _require_time(patrol_field_x_min_m)
        self.patrol_field_x_max_m = _require_time(patrol_field_x_max_m)
        self.patrol_field_y_min_m = _require_time(patrol_field_y_min_m)
        self.patrol_field_y_max_m = _require_time(patrol_field_y_max_m)
        self.patrol_geofence_margin_m = _require_non_negative(
            patrol_geofence_margin_m, "patrol_geofence_margin_m"
        )

        self.phase = Phase.IDLE
        self.origin_x = 0.0
        self.origin_y = 0.0
        self.abort_reason = ""
        self._waypoints: list[tuple[float, float, float]] = []
        self._return_start_index: int | None = None
        self._waypoint_index = 0
        self._phase_start = 0.0
        self._dwell_since: float | None = None
        self._alt_hold_since: float | None = None
        self._health_lost_since: float | None = None
        self._land_confirm_since: float | None = None
        self._pending_command: int | None = None
        self._pending_altitude: float | None = None
        self._pending_event = ""
        self._prearm_sent = False

    # ------------------------------------------------------------------
    # 只读信息
    # ------------------------------------------------------------------
    @property
    def is_active(self) -> bool:
        return self.phase in ACTIVE_PHASES

    @property
    def mission_id(self) -> int:
        return MODE_TO_MISSION_ID[self.mode]

    @property
    def current_waypoint_index(self) -> int:
        return self._waypoint_index if self.phase is Phase.WAYPOINT else 0

    @property
    def total_waypoints(self) -> int:
        return len(self._waypoints)

    @property
    def active_takeoff_alt_m(self) -> float:
        """M1 基本部分固定起飞 18 dm (patrol_alt_m)，调试模式维持 takeoff_alt_m。"""
        if self.mode == MODE_PATROL_M1:
            return self.patrol_alt_m
        return self.takeoff_alt_m

    @property
    def active_takeoff_timeout_s(self) -> float:
        if self.mode == MODE_PATROL_M1:
            return self.patrol_takeoff_timeout_s
        return self.takeoff_timeout_s

    @property
    def active_waypoint_timeout_s(self) -> float:
        if self.mode == MODE_PATROL_M1:
            return self.patrol_waypoint_timeout_s
        return self.waypoint_timeout_s

    # ------------------------------------------------------------------
    # 启动
    # ------------------------------------------------------------------
    def evaluate_gate(self, status: FlightStatusSnapshot,
                      pose: PoseSnapshot) -> tuple[bool, str]:
        """启动前置硬门控；返回 (是否允许, 清晰原因)。"""
        problems: list[str] = []
        if not status.communication_ok:
            problems.append("communication_ok=false")
        if not status.ev_healthy:
            problems.append("ev_healthy=false")
        if not status.height_valid:
            problems.append("height_valid=false")
        if not status.landed:
            problems.append("landed=false")
        if status.armed:
            problems.append("armed=true")
        if status.manual_override_latched:
            problems.append("manual_override_latched=true")
        if not pose.valid:
            problems.append("pose_valid=false")
        elif not (math.isfinite(pose.x) and math.isfinite(pose.y)):
            problems.append("pose 坐标非有限值")
        if problems:
            return False, "启动前置条件不满足：" + "、".join(problems)
        return True, ""

    def set_mode(self, mode: str) -> bool:
        """仅允许在 IDLE 或已完成落地 (DONE) 后改模式；运行中与 ABORTED 均拒绝。"""
        normalized = str(mode).strip().lower()
        if normalized not in SUPPORTED_MODES:
            raise ValueError(f"不支持的 test_mode: {mode!r}")
        if self.phase not in (Phase.IDLE, Phase.DONE):
            return False
        self.mode = normalized
        return True

    def start(self, status: FlightStatusSnapshot, pose: PoseSnapshot,
              now_s: float) -> tuple[bool, str]:
        """通过门控后锁存起飞点，进入 PREARM。"""
        now = _require_time(now_s)
        if self.phase not in (Phase.IDLE, Phase.DONE):
            return False, f"状态机不在 IDLE/DONE（当前 {self.phase.value}），不能重复启动"
        ok, reason = self.evaluate_gate(status, pose)
        if not ok:
            return False, reason

        # 起飞点锁存：所有相对航点都在此基础上加偏移。
        self.origin_x = float(pose.x)
        self.origin_y = float(pose.y)
        self._waypoints = self._build_waypoints()
        self._waypoint_index = 0
        self.abort_reason = ""
        # PREARM 只发一次 CMD_PREARM_STREAM：重复发会重置 px4_offboard 的
        # _was_in_offboard 观察沿，破坏人工接管检测。命令在第一个 PREARM
        # 控制拍发出（见 step），因此即使首拍被延迟也不会丢。
        self._set_phase(
            Phase.PREARM,
            now,
            event=(
                f"门控通过，锁存起飞点 ({self.origin_x:.3f}, "
                f"{self.origin_y:.3f}) m"
            ),
        )
        self._prearm_sent = False
        return True, "已启动"

    # ------------------------------------------------------------------
    # 每拍推进
    # ------------------------------------------------------------------
    def step(
        self,
        status: FlightStatusSnapshot,
        pose: PoseSnapshot,
        pid_target_reached: bool,
        now_s: float,
    ) -> StepResult:
        now = _require_time(now_s)
        status = status or FlightStatusSnapshot()
        pose = pose or PoseSnapshot()
        reached = bool(pid_target_reached)
        setpoint: tuple[float, float] | None = None

        # 人工接管永久熔断：绝不反抢，也不再输出任何 /flight/command。
        if self.is_active and status.manual_override_latched:
            return self._abort(
                "manual_override_latched=true：判定人工接管，永久熔断",
                now,
            )

        # 进入过 Offboard 后在 TAKEOFF/WAYPOINT 掉线，同样视为人工接管。
        if self.phase in (Phase.TAKEOFF, Phase.WAYPOINT) and not status.in_offboard:
            return self._abort(
                "TAKEOFF/WAYPOINT 期间 in_offboard=false：判定人工接管",
                now,
            )

        if self.phase is Phase.IDLE:
            pass

        elif self.phase is Phase.PREARM:
            # PREARM 期间持续输出起飞点目标，让 PID / 设定点流先稳定。
            setpoint = (self.origin_x, self.origin_y)
            if not self._prearm_sent:
                # 第一拍先保证 PREARM 一定发出，再在后续拍切换到 Offboard。
                # 若首拍被延迟，则从真正发出的时刻重新计时满 prearm_sec。
                self._prearm_sent = True
                self._phase_start = now
                self._pending_command = CMD_PREARM_STREAM
                self._pending_altitude = self.active_takeoff_alt_m
            elif now - self._phase_start >= self.prearm_sec:
                self._set_phase(
                    Phase.WAIT_OFFBOARD,
                    now,
                    command=CMD_SET_OFFBOARD,
                    event="PREARM 预热完成，请求切换 Offboard",
                )

        elif self.phase is Phase.WAIT_OFFBOARD:
            setpoint = (self.origin_x, self.origin_y)
            if status.in_offboard:
                self._set_phase(
                    Phase.ARMING,
                    now,
                    command=CMD_ARM,
                    event="已进入 Offboard，请求解锁",
                )
            elif now - self._phase_start > self.offboard_timeout_s:
                return self._abort(
                    "等待 in_offboard 超时，停流回退 ABORTED",
                    now,
                    stop_stream=True,
                )

        elif self.phase is Phase.ARMING:
            setpoint = (self.origin_x, self.origin_y)
            if status.armed:
                self._set_phase(
                    Phase.TAKEOFF,
                    now,
                    event="已解锁，开始爬升",
                )
            elif now - self._phase_start > self.arm_timeout_s:
                return self._abort(
                    "等待 armed 超时，停流回退 ABORTED",
                    now,
                    stop_stream=True,
                )

        elif self.phase is Phase.TAKEOFF:
            setpoint = (self.origin_x, self.origin_y)
            issue = self._airborne_safety_issue(
                status, pose, now, self.active_takeoff_timeout_s
            )
            if issue is not None:
                self._enter_landing(now, issue)
            elif (
                status.height_valid
                and math.isfinite(status.current_height)
                and abs(status.current_height - self.active_takeoff_alt_m) <= self.alt_tol_m
            ):
                if self._alt_hold_since is None:
                    self._alt_hold_since = now
                elif now - self._alt_hold_since >= self.alt_hold_s:
                    if self._waypoints:
                        self._waypoint_index = 0
                        self._set_phase(
                            Phase.WAYPOINT,
                            now,
                            event="起飞高度稳定，开始执行航点",
                        )
                    else:
                        self._enter_landing(now, "没有航点，直接降落")
            else:
                self._alt_hold_since = None

        elif self.phase is Phase.WAYPOINT:
            wx, wy, dwell = self._waypoints[self._waypoint_index]
            setpoint = (wx, wy)
            issue = self._airborne_safety_issue(
                status, pose, now, self.active_waypoint_timeout_s
            )
            if issue is not None:
                self._enter_landing(now, issue)
            else:
                arrived = reached
                if pose.valid and math.isfinite(pose.x) and math.isfinite(pose.y):
                    if math.hypot(pose.x - wx, pose.y - wy) <= self.wp_tol_m:
                        arrived = True
                if arrived:
                    if self._dwell_since is None:
                        self._dwell_since = now
                    elif now - self._dwell_since >= dwell:
                        if self._waypoint_index + 1 < len(self._waypoints):
                            self._waypoint_index += 1
                            self._phase_start = now
                            self._dwell_since = None
                            # 同一拍就发布新航点，避免下游晚一拍才换目标。
                            next_x, next_y, _ = self._waypoints[
                                self._waypoint_index
                            ]
                            setpoint = (next_x, next_y)
                            self._pending_event = "航点稳停完成，前往下一个航点"
                        else:
                            self._enter_landing(now, "全部航点完成，开始降落")
                else:
                    self._dwell_since = None

        elif self.phase is Phase.LANDING:
            # CMD_LAND 已在进入本阶段那一拍发出，这里只做落地确认。
            if status.landed and not status.airborne:
                if self._land_confirm_since is None:
                    self._land_confirm_since = now
                elif now - self._land_confirm_since >= self.land_confirm_s:
                    self._set_phase(
                        Phase.DISARMING,
                        now,
                        command=CMD_DISARM,
                        event="落地确认，请求上锁",
                    )
            else:
                self._land_confirm_since = None

        elif self.phase is Phase.DISARMING:
            if not status.armed:
                self._set_phase(Phase.DONE, now, event="已上锁，验证完成")

        elif self.phase in (Phase.DONE, Phase.ABORTED):
            pass

        command = self._pending_command
        altitude = self._pending_altitude
        self._pending_command = None
        self._pending_altitude = None
        event = self._pending_event
        self._pending_event = ""

        mission_state = PHASE_TO_MISSION_STATE[self.phase]
        if (
            self.phase is Phase.WAYPOINT
            and self._return_start_index is not None
            and self._waypoint_index >= self._return_start_index
        ):
            mission_state = STATE_RETURN_HOME

        return StepResult(
            phase=self.phase,
            mission_state=mission_state,
            flight_command=command,
            target_altitude_m=altitude,
            setpoint=setpoint,
            event=event,
        )

    # ------------------------------------------------------------------
    # 内部辅助
    # ------------------------------------------------------------------
    def _build_waypoints(self) -> list[tuple[float, float, float]]:
        self._return_start_index = None
        if self.mode == MODE_PATROL_M1:
            # 2023 电赛 G 题基本部分：48×40 dm 场地，5 条蛇形横线 y=4/12/20/28/36 dm，
            # 每条横线 x=4..44 dm（加中点 24 dm 保证单段 <= 2.65 m），最后返航回 H (3.5, 3.5) dm。
            ox = self.patrol_origin_x_m
            oy = self.patrol_origin_y_m
            turn_dwell = self.patrol_dwell_sec
            field_pts: list[tuple[float, float, float]] = [
                (ox, oy, 1.0),
            ]
            lanes_y = (0.40, 1.20, 2.00, 2.80, 3.60)
            for idx, lane_y in enumerate(lanes_y):
                if idx % 2 == 0:
                    xs = (0.40, 2.40, 4.40)
                else:
                    xs = (4.40, 2.40, 0.40)
                field_pts.append((xs[0], lane_y, 0.3 if idx == 0 else turn_dwell))
                field_pts.append((xs[1], lane_y, 0.0))
                field_pts.append((xs[2], lane_y, turn_dwell))
            # 返航段：中点过渡 -> 起降块 H 中心稳停后降落
            self._return_start_index = len(field_pts)
            field_pts.append((2.40, 2.00, 0.0))
            field_pts.append((ox, oy, self.patrol_home_dwell_sec))
            return [
                (self.origin_x + (fx - ox), self.origin_y + (fy - oy), dwell)
                for fx, fy, dwell in field_pts
            ]

        distance = self.box_size_m
        if self.mode == MODE_HOVER:
            offsets = [(0.0, 0.0, self.hover_sec)]
        elif self.mode == MODE_LINE:
            offsets = [
                (0.0, 0.0, self.dwell_sec),
                (self.line_dist_m, 0.0, self.dwell_sec),
                (0.0, 0.0, self.dwell_sec),
            ]
        else:
            offsets = [
                (0.0, 0.0, self.dwell_sec),
                (distance, 0.0, self.dwell_sec),
                (distance, distance, self.dwell_sec),
                (0.0, distance, self.dwell_sec),
                (0.0, 0.0, self.dwell_sec),
            ]
        return [
            (self.origin_x + dx, self.origin_y + dy, dwell)
            for dx, dy, dwell in offsets
        ]

    def _set_phase(
        self,
        phase: Phase,
        now: float,
        *,
        command: int | None = None,
        altitude: float | None = None,
        event: str = "",
    ) -> None:
        self.phase = phase
        self._phase_start = now
        self._dwell_since = None
        self._alt_hold_since = None
        self._health_lost_since = None
        self._land_confirm_since = None
        self._pending_command = command
        self._pending_altitude = altitude
        if event:
            self._pending_event = event

    def _enter_landing(self, now: float, reason: str) -> None:
        self._set_phase(
            Phase.LANDING,
            now,
            command=CMD_LAND,
            event=f"进入安全降落：{reason}",
        )

    def _airborne_safety_issue(
        self,
        status: FlightStatusSnapshot,
        pose: PoseSnapshot,
        now: float,
        phase_timeout_s: float,
    ) -> str | None:
        """空中异常判定：电子围栏 / 单阶段超时 / 健康状态持续丢失。"""
        if pose.valid and math.isfinite(pose.x) and math.isfinite(pose.y):
            if self.mode == MODE_PATROL_M1:
                fx = self.patrol_origin_x_m + (pose.x - self.origin_x)
                fy = self.patrol_origin_y_m + (pose.y - self.origin_y)
                m = self.patrol_geofence_margin_m
                if (
                    fx < self.patrol_field_x_min_m - m
                    or fx > self.patrol_field_x_max_m + m
                    or fy < self.patrol_field_y_min_m - m
                    or fy > self.patrol_field_y_max_m + m
                ):
                    return (
                        f"场地坐标 ({fx:.2f}, {fy:.2f}) m 超出 M1 场地围栏 "
                        f"[{self.patrol_field_x_min_m - m:.2f}, {self.patrol_field_x_max_m + m:.2f}]×"
                        f"[{self.patrol_field_y_min_m - m:.2f}, {self.patrol_field_y_max_m + m:.2f}] m"
                    )
            else:
                distance = math.hypot(
                    pose.x - self.origin_x, pose.y - self.origin_y
                )
                if distance > self.geofence_radius_m:
                    return (
                        f"距起飞点 {distance:.2f} m 超过电子围栏 "
                        f"{self.geofence_radius_m:.2f} m"
                    )

        if now - self._phase_start > phase_timeout_s:
            return f"单阶段超时（>{phase_timeout_s:.1f} s）"

        healthy = bool(status.communication_ok and status.ev_healthy)
        if not healthy:
            if self._health_lost_since is None:
                self._health_lost_since = now
            elif now - self._health_lost_since > self.health_loss_timeout_s:
                return (
                    "communication_ok/ev_healthy 持续丢失超过 "
                    f"{self.health_loss_timeout_s:.1f} s"
                )
        else:
            self._health_lost_since = None
        return None

    def _abort(self, reason: str, now: float, *,
               stop_stream: bool = False) -> StepResult:
        self.phase = Phase.ABORTED
        self._phase_start = now
        self._dwell_since = None
        self._alt_hold_since = None
        self._health_lost_since = None
        self._land_confirm_since = None
        self.abort_reason = reason
        self._pending_event = ""
        self._pending_command = None
        self._pending_altitude = None
        command = CMD_STOP_STREAM if stop_stream else None
        return StepResult(
            phase=Phase.ABORTED,
            mission_state=STATE_ABORTED,
            flight_command=command,
            target_altitude_m=None,
            setpoint=None,
            event=reason,
        )


def _require_time(value) -> float:
    try:
        result = float(value)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"时间必须是数值，收到 {value!r}") from exc
    if not math.isfinite(result):
        raise ValueError(f"时间必须是有限数值，收到 {value!r}")
    return result


def _require_positive(value, name: str) -> float:
    try:
        result = float(value)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"{name} 必须是数值") from exc
    if not math.isfinite(result) or result <= 0.0:
        raise ValueError(f"{name} 必须是大于 0 的有限数值")
    return result


def _require_non_negative(value, name: str) -> float:
    try:
        result = float(value)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"{name} 必须是数值") from exc
    if not math.isfinite(result) or result < 0.0:
        raise ValueError(f"{name} 必须是非负有限数值")
    return result
