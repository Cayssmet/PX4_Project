# -*- coding: utf-8 -*-
"""flight_guard.py —— 纯 Python 飞控安全门控 / 预热设定点 / 人工接管熔断。

本模块**不依赖 rclpy、pymavlink、pyserial**，只做状态判断，方便在本机
（Windows，无 ROS）用纯逻辑单测覆盖。真正的 MAVLink 编码与串口读写在
`px4_node.py` / `mavlink_codec.py` 中完成。

设计要点
--------
1. `enable_uplink=false` 是安全底线：任何命令都拒绝。
2. 人工接管**永久熔断**：进入过 Offboard 后，只要飞控自行脱离 Offboard
   （main_mode != 6），且不是本节点主动 `CMD_LAND` / `CMD_STOP_STREAM` /
   `CMD_DISARM`，立即熔断、停发设定点，之后拒绝 `CMD_SET_OFFBOARD` 与
   `CMD_ARM`。熔断只影响 `SET_POSITION_TARGET_LOCAL_NED`，**绝不影响 EV
   `ODOMETRY(331)` 的持续发送**（熔断状态不影响该判定）。
3. `CMD_PREARM_STREAM` 允许在 `/pid/cmd_vel` 尚未发布时用零速度预热，
   满足 PX4 切 Offboard 前“持续 ≥2 Hz 设定点”的前置条件。
"""

from __future__ import annotations

import math
from dataclasses import dataclass

NAN = float("nan")

# ---------------------------------------------------------------------------
# FlightCommand 常量（必须与 uav_interfaces/msg/FlightCommand.msg 一致）
# ---------------------------------------------------------------------------

CMD_NONE = 0
CMD_PREARM_STREAM = 1
CMD_SET_OFFBOARD = 2
CMD_ARM = 3
CMD_LAND = 4
CMD_DISARM = 5
CMD_STOP_STREAM = 6
CMD_RESET_OVERRIDE = 7

COMMAND_NAMES = {
    CMD_NONE: "CMD_NONE",
    CMD_PREARM_STREAM: "CMD_PREARM_STREAM",
    CMD_SET_OFFBOARD: "CMD_SET_OFFBOARD",
    CMD_ARM: "CMD_ARM",
    CMD_LAND: "CMD_LAND",
    CMD_DISARM: "CMD_DISARM",
    CMD_STOP_STREAM: "CMD_STOP_STREAM",
    CMD_RESET_OVERRIDE: "CMD_RESET_OVERRIDE",
}

# PX4 custom_mode
MAIN_MODE_AUTO = 4
MAIN_MODE_OFFBOARD = 6
AUTO_SUB_MODE_LAND = 6
MAV_MODE_FLAG_CUSTOM_MODE_ENABLED = 1

# 决策动作（px4_node 据此决定是否写串口）
ACTION_NONE = "none"
ACTION_DO_SET_MODE = "do_set_mode"
ACTION_ARM_DISARM = "arm_disarm"
ACTION_START_STREAM = "start_stream"
ACTION_STOP_STREAM = "stop_stream"


def _is_finite(value) -> bool:
    try:
        return math.isfinite(float(value))
    except (TypeError, ValueError):
        return False


@dataclass(frozen=True)
class CommandDecision:
    """一条 `/flight/command` 的处理结果（纯数据，可直接单测）。"""

    accepted: bool
    reason: str = ""
    action: str = ACTION_NONE
    main_mode: int = 0
    sub_mode: int = 0
    arm: bool = False
    mark_active_exit: bool = False
    target_altitude_m: float | None = None


@dataclass(frozen=True)
class OverrideEvent:
    """飞控心跳驱动的接管检测结果。"""

    latched: bool = False
    stopped_stream: bool = False
    reason: str = ""


@dataclass(frozen=True)
class SetpointPlan:
    """一帧 SET_POSITION_TARGET_LOCAL_NED 的纯数据计划（仍是 ENU 世界系速度）。"""

    vx: float
    vy: float
    vz: float
    yaw_rate: float
    altitude_m: float
    use_position_z: bool
    source: str


@dataclass(frozen=True)
class PositionSetpointPlan:
    """一帧原生位置目标 SET_POSITION_TARGET_LOCAL_NED 的纯数据计划（仍是 ENU 坐标）。"""

    x: float
    y: float
    altitude_m: float
    source: str


class FlightGuard:
    """安全门控与人工接管状态机。

    调用约定：本类不是线程安全的。`px4_node` 在同一个 `threading.Lock`
    下调用它（ROS 命令回调、串口线程、状态发布定时器共用）。
    """

    def __init__(self, enable_uplink: bool = False,
                 target_altitude_m: float = NAN):
        self.enable_uplink = bool(enable_uplink)
        self.target_altitude_m = float(target_altitude_m)
        self._streaming = False
        self._prearm_zero = False
        self._manual_override = False
        self._ever_in_offboard = False
        self._was_in_offboard = False
        self._active_exit = False

    # ------------------------------------------------------------------
    # 只读状态
    # ------------------------------------------------------------------

    @property
    def streaming(self) -> bool:
        return self._streaming

    @property
    def manual_override_latched(self) -> bool:
        return self._manual_override

    @property
    def active_exit(self) -> bool:
        """本节点主动离开 Offboard（LAND/STOP_STREAM/DISARM）后为 True。"""
        return self._active_exit

    @property
    def ever_in_offboard(self) -> bool:
        return self._ever_in_offboard

    @property
    def allow_prearm_zero(self) -> bool:
        """PREARM 后、尚未收到 `/pid/cmd_vel` 时允许用零速度预热。"""
        return (self._streaming and self._prearm_zero
                and not self._manual_override)

    def should_send_setpoint(self) -> bool:
        return (self.enable_uplink and self._streaming
                and not self._manual_override)

    def note_cmd_vel(self) -> None:
        """收到第一帧 `/pid/cmd_vel` 后不再用零速度兜底。"""
        self._prearm_zero = False

    # ------------------------------------------------------------------
    # 命令门控
    # ------------------------------------------------------------------

    def handle_command(self, command: int, *, communication_ok: bool = False,
                       ev_healthy: bool = False, armed: bool = False,
                       landed: bool = False, airborne: bool = False,
                       target_altitude_m: float = NAN) -> CommandDecision:
        """处理一条 FlightCommand，返回**纯逻辑**决策。

        `communication_ok` / `ev_healthy` / `armed` / `landed` / `airborne`
        由调用方从最新 FlightStatus 状态算出，本模块不读串口、不读 ROS。
        """
        try:
            command = int(command)
        except (TypeError, ValueError):
            return CommandDecision(False, f"非法命令值 {command!r}")

        if command == CMD_NONE:
            return CommandDecision(False, "CMD_NONE 不是有效命令")
        if not self.enable_uplink:
            return CommandDecision(False, "enable_uplink=false：拒绝一切飞控命令")
        if command not in COMMAND_NAMES:
            return CommandDecision(False, f"未知命令 {command}")

        # RESET 与 STOP/LAND/DISARM 在熔断后仍必须可用：
        #   STOP 是“立即停发”，LAND/DISARM 是收尾动作，RESET 是落地后的解锁。
        if command == CMD_RESET_OVERRIDE:
            if armed:
                return CommandDecision(
                    False, "armed=true 时禁止复位人工熔断（必须先落地 disarm）")
            self._manual_override = False
            self._ever_in_offboard = False
            self._was_in_offboard = False
            self._active_exit = False
            self._streaming = False
            self._prearm_zero = False
            return CommandDecision(True, "人工熔断已复位", action=ACTION_NONE)

        if command == CMD_STOP_STREAM:
            self._streaming = False
            self._prearm_zero = False
            self._active_exit = True
            self._was_in_offboard = False
            return CommandDecision(
                True, "停止 SET_POSITION_TARGET_LOCAL_NED（EV 继续发送）",
                action=ACTION_STOP_STREAM, mark_active_exit=True)

        if command == CMD_LAND:
            self._streaming = False
            self._prearm_zero = False
            self._active_exit = True
            self._was_in_offboard = False
            return CommandDecision(
                True, "切 AUTO_LAND", action=ACTION_DO_SET_MODE,
                main_mode=MAIN_MODE_AUTO, sub_mode=AUTO_SUB_MODE_LAND,
                mark_active_exit=True)

        if command == CMD_DISARM:
            if not (landed and not airborne):
                return CommandDecision(
                    False, "仅 landed && !airborne 允许 disarm")
            self._streaming = False
            self._prearm_zero = False
            self._active_exit = True
            self._was_in_offboard = False
            return CommandDecision(
                True, "落地 disarm", action=ACTION_ARM_DISARM, arm=False,
                mark_active_exit=True)

        # 以下三条是“反抢”路径：熔断后永久拒绝。
        if self._manual_override:
            return CommandDecision(
                False, "manual_override_latched=true：永久拒绝反抢")

        if command == CMD_PREARM_STREAM:
            new_alt = None
            if _is_finite(target_altitude_m):
                self.target_altitude_m = float(target_altitude_m)
                new_alt = self.target_altitude_m
            self._streaming = True
            self._prearm_zero = True
            self._active_exit = False
            # 新一次控制会话从当前心跳重新开始观察下降沿，避免把上一次
            # STOP/LAND 期间残留的 offboard 状态误判成人工接管。
            self._was_in_offboard = False
            return CommandDecision(
                True, "开始推送预热设定点", action=ACTION_START_STREAM,
                target_altitude_m=new_alt)

        if command == CMD_SET_OFFBOARD:
            if not communication_ok:
                return CommandDecision(
                    False, "communication_ok=false：拒绝切 Offboard")
            if not self._streaming:
                return CommandDecision(
                    False, "尚未推送设定点：禁止切 Offboard（PX4 会立即退出）")
            self._active_exit = False
            return CommandDecision(
                True, "切 Offboard", action=ACTION_DO_SET_MODE,
                main_mode=MAIN_MODE_OFFBOARD, sub_mode=0)

        # command == CMD_ARM
        if not communication_ok:
            return CommandDecision(
                False, "communication_ok=false：拒绝解锁")
        if not ev_healthy:
            return CommandDecision(False, "ev_healthy=false：拒绝解锁")
        return CommandDecision(
            True, "解锁", action=ACTION_ARM_DISARM, arm=True)

    # ------------------------------------------------------------------
    # 人工接管永久熔断
    # ------------------------------------------------------------------

    def observe_flight_state(self, *, in_offboard: bool, main_mode: int,
                             armed: bool = False) -> OverrideEvent:
        """吃一帧飞控 HEARTBEAT，检测“进入过 Offboard 后自行脱离”。

        只有**下降沿**（上一帧在 Offboard、这一帧不在）才熔断；本节点主动
        LAND/STOP/DISARM 置 `active_exit` 后不会误判。
        """
        del armed  # 熔断与当前是否 armed 无关，保留参数便于调用方对齐
        if self._manual_override:
            self._streaming = False
            return OverrideEvent()

        offboard_now = bool(in_offboard) or int(main_mode) == MAIN_MODE_OFFBOARD
        if offboard_now:
            self._ever_in_offboard = True
            self._was_in_offboard = True
            return OverrideEvent()

        was = self._was_in_offboard
        self._was_in_offboard = False
        if not was:
            return OverrideEvent()
        if self._active_exit:
            return OverrideEvent()

        self._manual_override = True
        self._streaming = False
        self._prearm_zero = False
        return OverrideEvent(
            latched=True, stopped_stream=True,
            reason="进入过 Offboard 后飞控自行脱离（main_mode != 6），"
                   "判定为人工接管，永久熔断")

    def latch_manual_override(self, reason: str = "人工接管") -> OverrideEvent:
        """外部显式熔断入口（供未来 RC/地面站事件复用）。"""
        if self._manual_override:
            return OverrideEvent()
        self._manual_override = True
        self._streaming = False
        self._prearm_zero = False
        return OverrideEvent(latched=True, stopped_stream=True, reason=reason)

    def reset_manual_override(self) -> None:
        """仅供测试/显式复位；生产路径必须走 `CMD_RESET_OVERRIDE`。"""
        self._manual_override = False
        self._ever_in_offboard = False
        self._was_in_offboard = False
        self._active_exit = False
        self._streaming = False
        self._prearm_zero = False


# ---------------------------------------------------------------------------
# 纯函数：设定点选择 / EV 健康 / ACK 过滤
# ---------------------------------------------------------------------------


def plan_setpoint(*, streaming: bool, cmd_vel=None, cmd_vel_age_s=None,
                  cmd_vel_timeout_s: float = 0.3,
                  zero_when_missing: bool = False,
                  target_altitude_m: float = NAN,
                  current_height_m: float = NAN,
                  height_valid: bool = False,
                  altitude_mode: str = "off") -> SetpointPlan | None:
    """决定这一拍发什么设定点；返回 None 表示“这拍不要发”。

    * 有新鲜 `/pid/cmd_vel` → 用它（ENU 世界系速度）；
    * 没有/过期，但处于 PREARM 预热期 → 零速度 `(0,0,0,0)`；
    * 其它情况 → None（保持“数据过期就停发”的既有安全行为）。

    `position_z` 模式下高度目标优先用 `target_altitude_m`，没有有限目标时
    退回新鲜当前高度；两者都没有则退回纯速度模式。
    """
    if not streaming:
        return None

    fresh = (cmd_vel is not None and cmd_vel_age_s is not None
             and _is_finite(cmd_vel_age_s)
             and float(cmd_vel_age_s) <= float(cmd_vel_timeout_s))
    if fresh:
        try:
            vx, vy, vz, yaw_rate = (float(v) for v in cmd_vel)
        except (TypeError, ValueError):
            return None
        if not all(math.isfinite(v) for v in (vx, vy, vz, yaw_rate)):
            return None
        source = "cmd_vel"
    elif zero_when_missing:
        vx = vy = vz = yaw_rate = 0.0
        source = "prearm_zero"
    else:
        return None

    use_position_z = str(altitude_mode).strip().lower() == "position_z"
    altitude = NAN
    if use_position_z:
        if _is_finite(target_altitude_m):
            altitude = float(target_altitude_m)
        elif height_valid and _is_finite(current_height_m):
            altitude = float(current_height_m)
        else:
            use_position_z = False

    return SetpointPlan(vx=vx, vy=vy, vz=vz, yaw_rate=yaw_rate,
                        altitude_m=altitude, use_position_z=use_position_z,
                        source=source)


def plan_position_setpoint(
        *, streaming: bool, target_pose=None, target_pose_age_s=None,
        target_pose_timeout_s: float = 1.0,
        zero_when_missing: bool = False,
        current_pose=None, current_pose_fresh: bool = False,
        target_altitude_m: float = NAN,
        current_height_m: float = NAN,
        height_valid: bool = False) -> PositionSetpointPlan | None:
    """决定原生位置模式下这一拍发什么 ENU 位置设定点；返回 None 表示停发。

    * 有新鲜 `/pid/target_pose` → 用它 `(tx, ty)`；
    * 尚无 `/pid/target_pose` 但处于 PREARM 预热期且当前定位新鲜 → 锁当前 `(cx, cy)`；
    * 其它情况 → None（过期即停发，绝不发旧目标）。
    * 高度优先用有限 `target_altitude_m`，退回新鲜 `current_height_m`；两者均无效则返回 None。
    """
    if not streaming:
        return None

    fresh_target = (
        target_pose is not None
        and target_pose_age_s is not None
        and _is_finite(target_pose_age_s)
        and float(target_pose_age_s) <= float(target_pose_timeout_s)
    )
    if fresh_target:
        try:
            tx, ty = float(target_pose[0]), float(target_pose[1])
        except (TypeError, ValueError, IndexError):
            return None
        if not (_is_finite(tx) and _is_finite(ty)):
            return None
        source = "target_pose"
    elif zero_when_missing and current_pose_fresh and current_pose is not None:
        try:
            tx, ty = float(current_pose[0]), float(current_pose[1])
        except (TypeError, ValueError, IndexError):
            return None
        if not (_is_finite(tx) and _is_finite(ty)):
            return None
        source = "prearm_hold"
    else:
        return None

    if _is_finite(target_altitude_m):
        altitude = float(target_altitude_m)
    elif height_valid and _is_finite(current_height_m):
        altitude = float(current_height_m)
    else:
        return None

    return PositionSetpointPlan(x=tx, y=ty, altitude_m=altitude, source=source)


def evaluate_ev_health(estimator_status, estimator_age_s,
                       stale_timeout_s: float, *,
                       pose_age_s=None, pose_timeout_s: float = 0.3,
                       require_pose: bool = False) -> bool:
    """`ev_healthy` 的纯函数判定。

    条件：ESTIMATOR_STATUS 新鲜，且 `attitude_ok && vel_horiz_ok &&
    (pos_horiz_rel_ok || pos_horiz_abs_ok)`；当本节点正在发送 EV 时，还要求
    `/map/current_pose` 在超时阈值内。
    """
    if not estimator_status:
        return False
    if not _is_finite(estimator_age_s) or float(estimator_age_s) > float(stale_timeout_s):
        return False
    if not estimator_status.get("attitude_ok"):
        return False
    if not estimator_status.get("vel_horiz_ok"):
        return False
    if not (estimator_status.get("pos_horiz_rel_ok")
            or estimator_status.get("pos_horiz_abs_ok")):
        return False
    if require_pose:
        if pose_age_s is None or not _is_finite(pose_age_s):
            return False
        if float(pose_age_s) > float(pose_timeout_s):
            return False
    return True


def should_send_ev_odometry(*, enable_uplink: bool, want_pose: bool,
                            pose_fresh: bool) -> bool:
    """EV `ODOMETRY(331)` 的保活判定。

    ★ 与人工熔断/设定点流**完全解耦**：飞手接管后本函数仍然返回 True，
    因为板载磁力计已关闭，Position 模式稳姿仍依赖 EV。
    """
    return bool(enable_uplink and want_pose and pose_fresh)


def should_record_ack(command: int) -> bool:
    """只记录“非 512 例行命令”的 COMMAND_ACK（512 是点名，会刷屏）。"""
    return int(command) != 512
