# -*- coding: utf-8 -*-
"""2023 电赛 G 题基本部分（选项 1）自主巡逻状态机（纯 Python，零 rclpy 依赖）。

任务动作（全部在场地坐标系下描述，单位 m）：

    起飞到 1.8 m -> 5 行蛇形覆盖 4.8 m x 4.0 m 巡防区（10 个航点）
    -> 直飞返航点 H(0.35, 0.35) -> 稳停 2 s -> 降落 -> 落地确认后上锁。

本模块只做决策：不订阅话题、不碰串口、不依赖 ROS 2 运行时，方便在本机用
pytest 把门控 / 围栏 / 超时 / 落地确认等安全逻辑全部钉死。ROS 2 节点
`basic_mission_node.py` 只负责把消息翻译成这里的快照，再把返回的命令与
设定点发布出去。

坐标约定：

    odom : 定位（cartographer/map_coordinate_node）输出的米制坐标；
    field: 以场地左下角为原点的米制坐标，起降区 H 中心固定为 (0.35, 0.35)。

启动门控通过时锁存当前 odom 位姿为 H，做纯平移的刚体映射：

    field = home + (odom - origin)
    odom  = origin + (field - home)

`field_scale` 只等比缩放巡逻航点相对 H 的偏移，不改变上述 1:1 米制映射：
小场地用 0.4，全尺寸用 1.0。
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
# MissionStatus.msg 状态码（必须逐值一致）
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

# CarCommand.mission_id：1 = 基本部分（本状态机唯一处理的选项）。
MISSION_ID_BASIC = 1

FIELD_SCALE_MIN = 0.2
FIELD_SCALE_MAX = 1.0


class Phase(Enum):
    """内部细粒度阶段。"""

    IDLE = "idle"
    PREARM = "prearm"
    WAIT_OFFBOARD = "wait_offboard"
    ARMING = "arming"
    TAKEOFF = "takeoff"
    PATROL = "patrol"
    RETURN_HOME = "return_home"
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
        Phase.PATROL,
        Phase.RETURN_HOME,
        Phase.LANDING,
        Phase.DISARMING,
    }
)

# 飞行阶段：掉出 Offboard 就判定人工接管。
FLIGHT_PHASES = frozenset({Phase.TAKEOFF, Phase.PATROL, Phase.RETURN_HOME})

# IDLE 的对外状态是动态的（门控全过报 READY），其余阶段直接查表。
PHASE_TO_MISSION_STATE = {
    Phase.PREARM: STATE_READY,
    Phase.WAIT_OFFBOARD: STATE_READY,
    Phase.ARMING: STATE_READY,
    Phase.TAKEOFF: STATE_TAKEOFF,
    Phase.PATROL: STATE_PATROL,
    Phase.RETURN_HOME: STATE_RETURN_HOME,
    Phase.LANDING: STATE_LANDING,
    Phase.DISARMING: STATE_LANDING,
    Phase.DONE: STATE_DONE,
    Phase.ABORTED: STATE_ABORTED,
}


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
    flags: int = 0
    active_mission_id: int = 0
    current_waypoint_index: int = 0
    total_waypoints: int = 0


class BasicMissionStateMachine:
    """G 题基本部分自主巡逻状态机。

    时间全部由调用方传入（`step(..., now_s)`），因此单测可以随意快进。
    """

    def __init__(
        self,
        *,
        takeoff_alt_m: float = 1.8,
        home_field_x_m: float = 0.35,
        home_field_y_m: float = 0.35,
        field_scale: float = 1.0,
        patrol_axis: str = "x_first",
        x_min_m: float = 0.55,
        x_max_m: float = 4.25,
        y_rows_m: tuple[float, ...] = (0.55, 1.20, 2.00, 2.80, 3.45),
        x_cols_m: tuple[float, ...] = (0.55, 1.20, 2.00, 2.80, 3.60, 4.25),
        y_min_m: float = 0.55,
        y_max_m: float = 3.35,
        return_safe_y_m: float = 0.0,
        fence_x_min_m: float = 0.05,
        fence_x_max_m: float = 4.55,
        fence_y_min_m: float = 0.05,
        fence_y_max_m: float = 3.75,
        scale_fence_with_field: bool = True,
        takeoff_inset_m: float = 0.0,
        waypoint_dwell_sec: float = 1.0,
        home_dwell_sec: float = 2.0,
        wp_tol_m: float = 0.18,
        prearm_sec: float = 1.5,
        offboard_timeout_s: float = 8.0,
        arm_timeout_s: float = 8.0,
        alt_tol_m: float = 0.20,
        alt_hold_s: float = 1.0,
        land_height_max_m: float = 0.35,
        land_confirm_s: float = 1.0,
        takeoff_timeout_s: float = 20.0,
        waypoint_timeout_s: float = 35.0,
        return_timeout_s: float = 35.0,
        health_loss_timeout_s: float = 1.0,
    ) -> None:
        self.takeoff_alt_m = _require_positive(takeoff_alt_m, "takeoff_alt_m")
        self.home_field_x_m = _require_finite(home_field_x_m, "home_field_x_m")
        self.home_field_y_m = _require_finite(home_field_y_m, "home_field_y_m")
        self.field_scale = _require_finite(field_scale, "field_scale")
        if not (FIELD_SCALE_MIN <= self.field_scale <= FIELD_SCALE_MAX):
            raise ValueError(
                "field_scale 必须在 %.1f ~ %.1f 之间，收到 %r"
                % (FIELD_SCALE_MIN, FIELD_SCALE_MAX, field_scale)
            )

        axis = str(patrol_axis).strip().lower()
        if axis not in ("x_first", "y_first"):
            raise ValueError(
                f"patrol_axis 必须为 'x_first' 或 'y_first'，收到 {patrol_axis!r}"
            )
        self.patrol_axis = axis

        self.x_min_m = _require_finite(x_min_m, "x_min_m")
        self.x_max_m = _require_finite(x_max_m, "x_max_m")
        if self.x_min_m >= self.x_max_m:
            raise ValueError("x_min_m 必须小于 x_max_m")
        if not y_rows_m:
            raise ValueError("y_rows_m 不能为空")
        self.y_rows_m = tuple(_require_finite(v, "y_rows_m") for v in y_rows_m)

        self.y_min_m = _require_finite(y_min_m, "y_min_m")
        self.y_max_m = _require_finite(y_max_m, "y_max_m")
        if self.y_min_m >= self.y_max_m:
            raise ValueError("y_min_m 必须小于 y_max_m")
        self.return_safe_y_m = _require_non_negative(
            return_safe_y_m, "return_safe_y_m"
        )
        if not x_cols_m:
            raise ValueError("x_cols_m 不能为空")
        self.x_cols_m = tuple(_require_finite(v, "x_cols_m") for v in x_cols_m)

        self.takeoff_inset_m = _require_non_negative(
            takeoff_inset_m, "takeoff_inset_m"
        )
        self.waypoint_dwell_sec = _require_non_negative(
            waypoint_dwell_sec, "waypoint_dwell_sec"
        )
        self.home_dwell_sec = _require_non_negative(home_dwell_sec, "home_dwell_sec")
        self.wp_tol_m = _require_positive(wp_tol_m, "wp_tol_m")
        self.prearm_sec = _require_non_negative(prearm_sec, "prearm_sec")
        self.offboard_timeout_s = _require_positive(
            offboard_timeout_s, "offboard_timeout_s"
        )
        self.arm_timeout_s = _require_positive(arm_timeout_s, "arm_timeout_s")
        self.alt_tol_m = _require_positive(alt_tol_m, "alt_tol_m")
        self.alt_hold_s = _require_non_negative(alt_hold_s, "alt_hold_s")
        self.land_height_max_m = _require_non_negative(
            land_height_max_m, "land_height_max_m"
        )
        self.land_confirm_s = _require_non_negative(land_confirm_s, "land_confirm_s")
        self.takeoff_timeout_s = _require_positive(
            takeoff_timeout_s, "takeoff_timeout_s"
        )
        self.waypoint_timeout_s = _require_positive(
            waypoint_timeout_s, "waypoint_timeout_s"
        )
        self.return_timeout_s = _require_positive(
            return_timeout_s, "return_timeout_s"
        )
        self.health_loss_timeout_s = _require_positive(
            health_loss_timeout_s, "health_loss_timeout_s"
        )

        # 电子围栏：默认随 field_scale 以 H 为中心同步缩放；也可显式关闭，
        # 让围栏始终使用配置的绝对场地坐标。无论哪种方式都必须覆盖 H 点。
        self.scale_fence_with_field = bool(scale_fence_with_field)
        self._fence_x_min_m = _require_finite(fence_x_min_m, "fence_x_min_m")
        self._fence_x_max_m = _require_finite(fence_x_max_m, "fence_x_max_m")
        self._fence_y_min_m = _require_finite(fence_y_min_m, "fence_y_min_m")
        self._fence_y_max_m = _require_finite(fence_y_max_m, "fence_y_max_m")
        self._fs_x_min = self._scale_bound(
            self._fence_x_min_m, self.home_field_x_m
        )
        self._fs_x_max = self._scale_bound(
            self._fence_x_max_m, self.home_field_x_m
        )
        self._fs_y_min = self._scale_bound(
            self._fence_y_min_m, self.home_field_y_m
        )
        self._fs_y_max = self._scale_bound(
            self._fence_y_max_m, self.home_field_y_m
        )
        if self._fs_x_min >= self._fs_x_max or self._fs_y_min >= self._fs_y_max:
            raise ValueError("电子围栏上下限非法：必须满足 min < max")
        if not (
            self._fs_x_min <= self.home_field_x_m <= self._fs_x_max
            and self._fs_y_min <= self.home_field_y_m <= self._fs_y_max
        ):
            raise ValueError(
                "电子围栏必须覆盖起降点 H(%.2f, %.2f)，当前为 x[%.2f, %.2f] "
                "y[%.2f, %.2f]"
                % (
                    self.home_field_x_m,
                    self.home_field_y_m,
                    self._fs_x_min,
                    self._fs_x_max,
                    self._fs_y_min,
                    self._fs_y_max,
                )
            )

        self._patrol_field = self._build_patrol_waypoints()

        # ---- 运行态 ----
        self.phase = Phase.IDLE
        self.origin_x = 0.0
        self.origin_y = 0.0
        self._origin_latched = False
        self.abort_reason = ""
        self._waypoint_index = 0
        self._phase_start = 0.0
        self._dwell_since: float | None = None
        self._home_dwell_since: float | None = None
        self._alt_hold_since: float | None = None
        self._health_lost_since: float | None = None
        self._land_confirm_since: float | None = None
        self._pending_command: int | None = None
        self._pending_altitude: float | None = None
        self._pending_event = ""
        self._prearm_sent = False
        self._last_status = FlightStatusSnapshot()

    # ------------------------------------------------------------------
    # 只读信息
    # ------------------------------------------------------------------
    @property
    def is_active(self) -> bool:
        return self.phase in ACTIVE_PHASES

    @property
    def has_origin(self) -> bool:
        return self._origin_latched

    @property
    def mission_id(self) -> int:
        return MISSION_ID_BASIC

    @property
    def active_mission_id(self) -> int:
        """运行态 / 熔断态为 1；IDLE 与 DONE 归零。"""
        if self.phase in (Phase.IDLE, Phase.DONE):
            return 0
        return MISSION_ID_BASIC

    @property
    def current_waypoint_index(self) -> int:
        """已走过（或正在前往）的航点下标；返航后等于 total_waypoints。"""
        return self._waypoint_index

    @property
    def total_waypoints(self) -> int:
        return len(self._patrol_field)

    @property
    def patrol_waypoints_field(self) -> tuple[tuple[float, float], ...]:
        return tuple(self._patrol_field)

    @property
    def patrol_waypoints_odom(self) -> tuple[tuple[float, float], ...]:
        return tuple(self.field_to_odom(fx, fy) for fx, fy in self._patrol_field)

    @property
    def home_field(self) -> tuple[float, float]:
        return (self.home_field_x_m, self.home_field_y_m)

    @property
    def origin(self) -> tuple[float, float]:
        return (self.origin_x, self.origin_y)

    @property
    def fence_field(self) -> tuple[float, float, float, float]:
        """生效的电子围栏 (x_min, x_max, y_min, y_max)，单位 m。"""
        return (self._fs_x_min, self._fs_x_max, self._fs_y_min, self._fs_y_max)

    @property
    def fence_x_min_m(self) -> float:
        return self._fs_x_min

    @property
    def fence_x_max_m(self) -> float:
        return self._fs_x_max

    @property
    def fence_y_min_m(self) -> float:
        return self._fs_y_min

    @property
    def fence_y_max_m(self) -> float:
        return self._fs_y_max

    # ------------------------------------------------------------------
    # 场地坐标 <-> odom 坐标
    # ------------------------------------------------------------------
    def odom_to_field(self, x: float, y: float) -> tuple[float, float]:
        """odom -> field 的 1:1 米制刚体映射。

        尚未锁存起飞点（地面测试）时，把传入的当前位姿当作参考原点，
        直接输出 H 点，方便上电后在地面就把 `/field/current_pose` 显示到
        场地坐标里。
        """
        x = _require_finite(x, "odom.x")
        y = _require_finite(y, "odom.y")
        if not self._origin_latched:
            return (self.home_field_x_m, self.home_field_y_m)
        return (
            self.home_field_x_m + (x - self.origin_x),
            self.home_field_y_m + (y - self.origin_y),
        )

    def field_to_odom(self, field_x: float, field_y: float) -> tuple[float, float]:
        """field -> odom 的逆映射；未锁存起飞点前以 odom 原点为基准。"""
        field_x = _require_finite(field_x, "field.x")
        field_y = _require_finite(field_y, "field.y")
        origin_x = self.origin_x if self._origin_latched else 0.0
        origin_y = self.origin_y if self._origin_latched else 0.0
        return (
            origin_x + (field_x - self.home_field_x_m),
            origin_y + (field_y - self.home_field_y_m),
        )

    # ------------------------------------------------------------------
    # 启动
    # ------------------------------------------------------------------
    def evaluate_gate(
        self, status: FlightStatusSnapshot, pose: PoseSnapshot
    ) -> tuple[bool, str]:
        """启动前置硬门控；返回 (是否允许, 清晰原因)。

        与任务单严格一致：communication_ok、ev_healthy、height_valid、
        pose.valid、未人工熔断、未解锁。`landed` 不作为额外条件。
        """
        status = status or FlightStatusSnapshot()
        pose = pose or PoseSnapshot()
        problems: list[str] = []
        if not status.communication_ok:
            problems.append("communication_ok=false")
        if not status.ev_healthy:
            problems.append("ev_healthy=false")
        if not status.height_valid:
            problems.append("height_valid=false")
        if status.manual_override_latched:
            problems.append("manual_override_latched=true")
        if status.armed:
            problems.append("armed=true")
        if not pose.valid:
            problems.append("pose_valid=false")
        elif not (math.isfinite(pose.x) and math.isfinite(pose.y)):
            problems.append("pose 坐标非有限值")
        if problems:
            return False, "启动前置条件不满足：" + "、".join(problems)
        return True, ""

    def start(
        self,
        status: FlightStatusSnapshot,
        pose: PoseSnapshot,
        now_s: float,
    ) -> tuple[bool, str]:
        """手动 `/mission/start` 调试入口：与车端走同一硬门控。"""
        now = _require_time(now_s)
        if self.phase is not Phase.IDLE:
            return False, f"状态机不在 IDLE（当前 {self.phase.value}），不能重复启动"
        ok, reason = self.evaluate_gate(status, pose)
        if not ok:
            return False, reason

        # 起飞点锁存：H 点就是这一刻的 odom 位姿。
        self.origin_x = float(pose.x)
        self.origin_y = float(pose.y)
        self._origin_latched = True
        self._waypoint_index = 0
        self.abort_reason = ""
        self._last_status = status
        # 新任务从干净的健康计时开始（_set_phase 不再负责清它）。
        self._health_lost_since = None
        self._set_phase(
            Phase.PREARM,
            now,
            event=(
                "门控通过，锁存起飞点 odom=(%.3f, %.3f) m -> H(%.2f, %.2f) m"
                % (
                    self.origin_x,
                    self.origin_y,
                    self.home_field_x_m,
                    self.home_field_y_m,
                )
            ),
        )
        self._prearm_sent = False
        return True, "已启动"

    def handle_car_command(
        self,
        mission_id,
        seq,
        status: FlightStatusSnapshot,
        pose: PoseSnapshot,
        now_s: float,
    ) -> tuple[bool, str]:
        """车端 `CarCommand` 入口：仅 IDLE 且 mission_id==1 时尝试启动。

        其它 mission_id（本任务只做选项 1）或非 IDLE 一律安全忽略，并把原因
        返回给节点写日志，绝不打断正在执行/降落的流程。
        """
        try:
            value = int(mission_id)
        except (TypeError, ValueError):
            return False, f"忽略非法 CarCommand mission_id={mission_id!r}"
        if value != MISSION_ID_BASIC:
            return (
                False,
                "忽略 CarCommand mission_id=%d（本节点只处理 1=基本部分）"
                % value,
            )
        if self.phase is not Phase.IDLE:
            return (
                False,
                "忽略 CarCommand mission_id=%d seq=%s：状态机当前 %s，不是 IDLE"
                % (value, seq, self.phase.value),
            )
        ok, reason = self.start(status, pose, now_s)
        if ok:
            return True, "收到 CarCommand mission_id=1 seq=%s，启动成功" % (seq,)
        return False, "收到 CarCommand mission_id=1 seq=%s，但拒绝启动：%s" % (
            seq,
            reason,
        )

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
        self._last_status = status
        reached = bool(pid_target_reached)
        setpoint: tuple[float, float] | None = None

        # 人工接管永久熔断：绝不反抢，也不再输出任何 /flight/command。
        if self.is_active and status.manual_override_latched:
            return self._abort(
                "manual_override_latched=true：判定人工接管，永久熔断", now
            )

        # 飞行阶段掉出 Offboard（遥控器拨杆/飞控 failsafe）同样视为人工接管。
        if self.phase in FLIGHT_PHASES and not status.in_offboard:
            return self._abort(
                "%s 期间 in_offboard=false：判定人工接管/Offboard 丢失，永久熔断"
                % self.phase.value.upper(),
                now,
            )

        if self.phase is Phase.IDLE:
            pass

        elif self.phase is Phase.PREARM:
            # PREARM 期间持续输出起飞点目标，让位置环先稳定。
            setpoint = (self.origin_x, self.origin_y)
            if not self._prearm_sent:
                # 第一拍保证 PREARM 一定发出，并从真正发出的时刻重新计时。
                self._prearm_sent = True
                self._phase_start = now
                self._pending_command = CMD_PREARM_STREAM
                self._pending_altitude = self.takeoff_alt_m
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
                self._set_phase(Phase.TAKEOFF, now, event="已解锁，开始爬升")
                setpoint = self._takeoff_setpoint_odom()
            elif now - self._phase_start > self.arm_timeout_s:
                return self._abort(
                    "等待 armed 超时，停流回退 ABORTED",
                    now,
                    stop_stream=True,
                )

        elif self.phase is Phase.TAKEOFF:
            setpoint = self._takeoff_setpoint_odom()
            issue = self._airborne_safety_issue(
                status, pose, now, self.takeoff_timeout_s
            )
            if issue is not None:
                setpoint = None
                self._enter_landing(now, issue)
            elif self._takeoff_altitude_reached(status):
                if self._alt_hold_since is None:
                    self._alt_hold_since = now
                elif now - self._alt_hold_since >= self.alt_hold_s:
                    self._waypoint_index = 0
                    self._set_phase(
                        Phase.PATROL,
                        now,
                        event="起飞高度稳定 %.2f m，开始蛇形巡逻"
                        % self.takeoff_alt_m,
                    )
                    if self._patrol_field:
                        setpoint = self.field_to_odom(*self._patrol_field[0])
                    else:
                        setpoint = None
                        self._enter_landing(now, "没有巡逻航点，直接降落")
            else:
                self._alt_hold_since = None

        elif self.phase is Phase.PATROL:
            if not self._patrol_field:
                setpoint = None
                self._enter_landing(now, "没有巡逻航点，直接降落")
            else:
                field_x, field_y = self._patrol_field[self._waypoint_index]
                setpoint = self.field_to_odom(field_x, field_y)
                issue = self._airborne_safety_issue(
                    status, pose, now, self.waypoint_timeout_s
                )
                if issue is not None:
                    setpoint = None
                    self._enter_landing(now, issue)
                elif self._at_target(pose, setpoint, reached):
                    if self._dwell_since is None:
                        self._dwell_since = now
                    elif now - self._dwell_since >= self.waypoint_dwell_sec:
                        if self._waypoint_index + 1 < len(self._patrol_field):
                            self._waypoint_index += 1
                            self._phase_start = now
                            self._dwell_since = None
                            # 同一拍就发布新航点，避免下游晚一拍才换目标。
                            setpoint = self.field_to_odom(
                                *self._patrol_field[self._waypoint_index]
                            )
                            self._pending_event = (
                                "航点 %d/%d 稳停完成，前往下一个航点"
                                % (
                                    self._waypoint_index,
                                    len(self._patrol_field),
                                )
                            )
                        else:
                            self._waypoint_index = len(self._patrol_field)
                            setpoint = (self.origin_x, self.origin_y)
                            self._set_phase(
                                Phase.RETURN_HOME,
                                now,
                                event="全部 %d 个巡逻航点完成，直飞返航点 H"
                                % len(self._patrol_field),
                            )
                else:
                    self._dwell_since = None

        elif self.phase is Phase.RETURN_HOME:
            setpoint = (self.origin_x, self.origin_y)
            issue = self._airborne_safety_issue(
                status, pose, now, self.return_timeout_s
            )
            if issue is not None:
                setpoint = None
                self._enter_landing(now, issue)
            elif self._at_target(pose, setpoint, reached):
                if self._home_dwell_since is None:
                    self._home_dwell_since = now
                elif now - self._home_dwell_since >= self.home_dwell_sec:
                    setpoint = None
                    self._enter_landing(
                        now,
                        "返航点稳停 %.1f s 完成，开始降落" % self.home_dwell_sec,
                    )
            else:
                self._home_dwell_since = None

        elif self.phase is Phase.LANDING:
            # CMD_LAND 已在进入本阶段那一拍发出，这里只做落地安全确认。
            if self._landing_confirmed(status):
                if self._land_confirm_since is None:
                    self._land_confirm_since = now
                elif now - self._land_confirm_since >= self.land_confirm_s:
                    self._set_phase(
                        Phase.DISARMING,
                        now,
                        command=CMD_DISARM,
                        event="落地确认（landed && !airborne && height<=%.2f m）"
                        "持续 %.1f s，请求上锁"
                        % (self.land_height_max_m, self.land_confirm_s),
                    )
            else:
                self._land_confirm_since = None

        elif self.phase is Phase.DISARMING:
            if not status.armed:
                self._set_phase(Phase.DONE, now, event="已上锁，基本部分任务完成")

        elif self.phase in (Phase.DONE, Phase.ABORTED):
            pass

        command = self._pending_command
        altitude = self._pending_altitude
        self._pending_command = None
        self._pending_altitude = None
        event = self._pending_event
        self._pending_event = ""

        return StepResult(
            phase=self.phase,
            mission_state=self._mission_state(status, pose),
            flight_command=command,
            target_altitude_m=altitude,
            setpoint=setpoint,
            event=event,
            flags=self._flags(status),
            active_mission_id=self.active_mission_id,
            current_waypoint_index=self.current_waypoint_index,
            total_waypoints=self.total_waypoints,
        )

    # ------------------------------------------------------------------
    # 内部辅助
    # ------------------------------------------------------------------
    def _takeoff_setpoint_odom(self) -> tuple[float, float]:
        """起飞爬升目标：向开阔场地内侧偏移 takeoff_inset_m，防角落护网挂碰。"""
        if self.takeoff_inset_m <= 0.0:
            return (self.origin_x, self.origin_y)
        fx = _clamp(
            self.home_field_x_m + self.takeoff_inset_m,
            self._fs_x_min,
            self._fs_x_max,
        )
        fy = _clamp(
            self.home_field_y_m + self.takeoff_inset_m,
            self._fs_y_min,
            self._fs_y_max,
        )
        return self.field_to_odom(fx, fy)

    def _scale_bound(self, value: float, home: float) -> float:
        """围栏上界随 field_scale 缩放；下界（H 后/右侧）不缩小，保起飞裕量。"""
        if not self.scale_fence_with_field or value < home:
            return value
        return home + (value - home) * self.field_scale

    def _build_patrol_waypoints(self) -> list[tuple[float, float]]:
        """生成蛇形航点（field 坐标），并按生效围栏裁剪。

        - ``y_first``：沿 6 列推进（先左移扫 Y，前进一格再右移），偶数扫完后
          Y 坐标回到起飞点同侧，返航 H 点仅需单轴直线后退。
        - ``x_first``：沿 5 行推进（先前进扫 X，左移一格再后退）。
        """
        waypoints: list[tuple[float, float]] = []
        if self.patrol_axis == "y_first":
            for col_index, x_base in enumerate(self.x_cols_m):
                if col_index % 2 == 0:
                    y_values = (self.y_min_m, self.y_max_m)
                else:
                    y_values = (self.y_max_m, self.y_min_m)
                for y_base in y_values:
                    field_x = self.home_field_x_m + (
                        x_base - self.home_field_x_m
                    ) * self.field_scale
                    field_y = self.home_field_y_m + (
                        y_base - self.home_field_y_m
                    ) * self.field_scale
                    waypoints.append(
                        (
                            _clamp(field_x, self._fs_x_min, self._fs_x_max),
                            _clamp(field_y, self._fs_y_min, self._fs_y_max),
                        )
                    )
            if self.return_safe_y_m > 0.0 and waypoints:
                safe_y = self.home_field_y_m + (
                    self.return_safe_y_m - self.home_field_y_m
                ) * self.field_scale
                safe_y = _clamp(safe_y, self._fs_y_min, self._fs_y_max)
                last_x = waypoints[-1][0]
                home_x = _clamp(
                    self.home_field_x_m, self._fs_x_min, self._fs_x_max
                )
                waypoints.append((last_x, safe_y))
                waypoints.append((home_x, safe_y))
            return waypoints

        for row_index, y_base in enumerate(self.y_rows_m):
            if row_index % 2 == 0:
                x_values = (self.x_min_m, self.x_max_m)
            else:
                x_values = (self.x_max_m, self.x_min_m)
            for x_base in x_values:
                field_x = self.home_field_x_m + (
                    x_base - self.home_field_x_m
                ) * self.field_scale
                field_y = self.home_field_y_m + (
                    y_base - self.home_field_y_m
                ) * self.field_scale
                waypoints.append(
                    (
                        _clamp(field_x, self._fs_x_min, self._fs_x_max),
                        _clamp(field_y, self._fs_y_min, self._fs_y_max),
                    )
                )
        return waypoints

    def _takeoff_altitude_reached(self, status: FlightStatusSnapshot) -> bool:
        if not status.height_valid:
            return False
        height = float(status.current_height)
        if not math.isfinite(height):
            return False
        return abs(height - self.takeoff_alt_m) <= self.alt_tol_m

    def _at_target(
        self,
        pose: PoseSnapshot,
        setpoint: tuple[float, float] | None,
        pid_target_reached: bool,
    ) -> bool:
        if pid_target_reached:
            return True
        if setpoint is None:
            return False
        if not (pose.valid and math.isfinite(pose.x) and math.isfinite(pose.y)):
            return False
        # 容差在 odom 米制下判断；field_scale 不改变米制长度。
        return (
            math.hypot(pose.x - setpoint[0], pose.y - setpoint[1])
            <= self.wp_tol_m
        )

    def _landing_confirmed(self, status: FlightStatusSnapshot) -> bool:
        """修复 log_27/29/30 提前 DISARM：必须落地 + 高度安全 + 持续确认。"""
        if not status.landed or status.airborne:
            return False
        if not status.height_valid:
            return True
        height = float(status.current_height)
        if not math.isfinite(height):
            return False
        return height <= self.land_height_max_m

    def _mission_state(
        self, status: FlightStatusSnapshot, pose: PoseSnapshot
    ) -> int:
        if self.phase is Phase.IDLE:
            ready, _ = self.evaluate_gate(status, pose)
            return STATE_READY if ready else STATE_IDLE
        return PHASE_TO_MISSION_STATE[self.phase]

    @staticmethod
    def _flags(status: FlightStatusSnapshot) -> int:
        flags = 0
        if status.ev_healthy:
            flags |= FLAG_EV_READY
        if status.armed:
            flags |= FLAG_ARMED
        if status.manual_override_latched:
            flags |= FLAG_MANUAL_OVERRIDE
        return flags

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
        self._home_dwell_since = None
        self._alt_hold_since = None
        # 注意：不要在这里清 _health_lost_since。健康连续丢失必须跨阶段累计
        # （任务单要求“连续丢失超过 health_loss_timeout_s 立即 CMD_LAND”），
        # 阶段切换/航点推进都不能把计时清零。只有恢复健康或 abort 才清零。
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
        """空中异常判定：矩形电子围栏 / 单阶段超时 / 健康持续丢失。"""
        if pose.valid and math.isfinite(pose.x) and math.isfinite(pose.y):
            field_x, field_y = self.odom_to_field(pose.x, pose.y)
            if self._outside_fence(field_x, field_y):
                return (
                    "实测场地坐标 (%.2f, %.2f) m 越出电子围栏 "
                    "x[%.2f, %.2f] y[%.2f, %.2f]"
                    % (
                        field_x,
                        field_y,
                        self._fs_x_min,
                        self._fs_x_max,
                        self._fs_y_min,
                        self._fs_y_max,
                    )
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

    def _outside_fence(self, field_x: float, field_y: float) -> bool:
        return (
            field_x < self._fs_x_min
            or field_x > self._fs_x_max
            or field_y < self._fs_y_min
            or field_y > self._fs_y_max
        )

    def _abort(
        self, reason: str, now: float, *, stop_stream: bool = False
    ) -> StepResult:
        self.phase = Phase.ABORTED
        self._phase_start = now
        self._dwell_since = None
        self._home_dwell_since = None
        self._alt_hold_since = None
        self._health_lost_since = None
        self._land_confirm_since = None
        self.abort_reason = reason
        self._pending_event = ""
        self._pending_command = None
        self._pending_altitude = None
        return StepResult(
            phase=Phase.ABORTED,
            mission_state=STATE_ABORTED,
            flight_command=CMD_STOP_STREAM if stop_stream else None,
            target_altitude_m=None,
            setpoint=None,
            event=reason,
            flags=self._flags(self._last_status),
            active_mission_id=self.active_mission_id,
            current_waypoint_index=self.current_waypoint_index,
            total_waypoints=self.total_waypoints,
        )


def _clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


def _require_time(value) -> float:
    try:
        result = float(value)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"时间必须是数值，收到 {value!r}") from exc
    if not math.isfinite(result):
        raise ValueError(f"时间必须是有限数值，收到 {value!r}")
    return result


def _require_finite(value, name: str) -> float:
    try:
        result = float(value)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"{name} 必须是数值") from exc
    if not math.isfinite(result):
        raise ValueError(f"{name} 必须是有限数值")
    return result


def _require_positive(value, name: str) -> float:
    result = _require_finite(value, name)
    if result <= 0.0:
        raise ValueError(f"{name} 必须是大于 0 的有限数值")
    return result


def _require_non_negative(value, name: str) -> float:
    result = _require_finite(value, name)
    if result < 0.0:
        raise ValueError(f"{name} 必须是非负有限数值")
    return result
