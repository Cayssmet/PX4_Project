"""OffboardTestStateMachine 纯逻辑单测（零 rclpy / 零硬件）。

覆盖：启动门控逐项拒绝、三种模式全流程、起飞点锁存、PREARM 只发一次、
人工接管与 Offboard 掉线永久熔断、电子围栏、阶段超时、EV/通信短暂抖动与
持续丢失、仅落地后 CMD_DISARM、CarCommand 选项映射等。
"""

from __future__ import annotations

import pytest

from competition_g.offboard_test_logic import (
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
    STATE_ABORTED,
    STATE_DONE,
    STATE_IDLE,
    STATE_LANDING,
    STATE_PATROL,
    STATE_RETURN_HOME,
    STATE_TAKEOFF,
    mission_mode_from_id,
)


# ---------------------------------------------------------------------------
# 测试夹具
# ---------------------------------------------------------------------------
def make_status(**overrides) -> FlightStatusSnapshot:
    values = dict(
        communication_ok=True,
        ev_healthy=True,
        armed=False,
        in_offboard=False,
        landed=True,
        airborne=False,
        height_valid=True,
        current_height=0.0,
        manual_override_latched=False,
    )
    values.update(overrides)
    return FlightStatusSnapshot(**values)


def make_pose(x=0.0, y=0.0, valid=True) -> PoseSnapshot:
    return PoseSnapshot(valid=valid, x=x, y=y)


def new_logic(mode="hover", **kwargs) -> OffboardTestStateMachine:
    return OffboardTestStateMachine(mode=mode, **kwargs)


def start_logic(mode="hover", origin=(0.0, 0.0), **kwargs):
    logic = new_logic(mode=mode, **kwargs)
    status = make_status()
    pose = make_pose(*origin)
    ok, reason = logic.start(status, pose, 0.0)
    assert ok, reason
    return logic, status, pose, 0.0


def to_takeoff(logic, status, pose, t):
    """PREARM -> SET_OFFBOARD -> ARM -> TAKEOFF，返回进入 TAKEOFF 的时刻。"""
    result = logic.step(status, pose, False, t)
    assert result.flight_command == CMD_PREARM_STREAM
    t += logic.prearm_sec
    result = logic.step(status, pose, False, t)
    assert result.flight_command == CMD_SET_OFFBOARD
    assert logic.phase is Phase.WAIT_OFFBOARD

    status.in_offboard = True
    t += 0.05
    result = logic.step(status, pose, False, t)
    assert result.flight_command == CMD_ARM
    assert logic.phase is Phase.ARMING

    status.armed = True
    t += 0.05
    result = logic.step(status, pose, False, t)
    assert logic.phase is Phase.TAKEOFF
    assert result.mission_state == STATE_TAKEOFF
    status.landed = False
    status.airborne = True
    return t


def to_waypoint(logic, status, pose, t):
    """把高度稳定在目标高度并进入第一个航点。"""
    status.height_valid = True
    status.current_height = logic.takeoff_alt_m
    t += 0.1
    logic.step(status, pose, False, t)
    assert logic.phase is Phase.TAKEOFF
    t += logic.alt_hold_s + 0.01
    result = logic.step(status, pose, False, t)
    assert logic.phase is Phase.WAYPOINT
    assert result.mission_state == STATE_PATROL
    return t


def to_hover_landing(logic, status, pose, t):
    """hover 模式：起飞 -> 到高 -> 悬停结束 -> LANDING。"""
    t = to_takeoff(logic, status, pose, t)
    t = to_waypoint(logic, status, pose, t)
    logic.step(status, pose, False, t)  # 开始悬停计时
    t += logic.hover_sec + 0.01
    result = logic.step(status, pose, False, t)
    assert logic.phase is Phase.LANDING
    assert result.flight_command == CMD_LAND
    assert result.mission_state == STATE_LANDING
    return t


# ---------------------------------------------------------------------------
# 启动前置硬门控
# ---------------------------------------------------------------------------
def test_idle_steps_have_no_flight_command():
    logic = new_logic()
    result = logic.step(make_status(), make_pose(), False, 0.0)
    assert logic.phase is Phase.IDLE
    assert result.mission_state == STATE_IDLE
    assert result.flight_command is None
    assert result.setpoint is None


def test_gate_rejects_communication_lost():
    logic = new_logic()
    ok, reason = logic.start(make_status(communication_ok=False), make_pose(), 0.0)
    assert not ok
    assert "communication_ok=false" in reason
    assert logic.phase is Phase.IDLE


def test_gate_rejects_ev_unhealthy():
    logic = new_logic()
    ok, reason = logic.start(make_status(ev_healthy=False), make_pose(), 0.0)
    assert not ok
    assert "ev_healthy=false" in reason


def test_gate_rejects_invalid_height():
    logic = new_logic()
    ok, reason = logic.start(make_status(height_valid=False), make_pose(), 0.0)
    assert not ok
    assert "height_valid=false" in reason


def test_gate_rejects_not_landed():
    logic = new_logic()
    ok, reason = logic.start(make_status(landed=False), make_pose(), 0.0)
    assert not ok
    assert "landed=false" in reason


def test_gate_rejects_already_armed():
    logic = new_logic()
    ok, reason = logic.start(make_status(armed=True), make_pose(), 0.0)
    assert not ok
    assert "armed=true" in reason


def test_gate_rejects_manual_override():
    logic = new_logic()
    ok, reason = logic.start(
        make_status(manual_override_latched=True), make_pose(), 0.0
    )
    assert not ok
    assert "manual_override_latched=true" in reason


def test_gate_rejects_invalid_pose():
    logic = new_logic()
    ok, reason = logic.start(make_status(), make_pose(valid=False), 0.0)
    assert not ok
    assert "pose_valid=false" in reason


def test_gate_reports_all_problems():
    logic = new_logic()
    status = FlightStatusSnapshot()
    ok, reason = logic.start(status, make_pose(valid=False), 0.0)
    assert not ok
    for token in (
        "communication_ok=false",
        "ev_healthy=false",
        "height_valid=false",
        "landed=false",
        "pose_valid=false",
    ):
        assert token in reason


# ---------------------------------------------------------------------------
# PREARM 与启动序列
# ---------------------------------------------------------------------------
def test_prearm_command_sent_exactly_once():
    logic, status, pose, _ = start_logic()
    commands = []
    for index in range(29):
        result = logic.step(status, pose, False, index * 0.05)
        if result.flight_command is not None:
            commands.append(result.flight_command)
    assert commands == [CMD_PREARM_STREAM]
    assert logic.phase is Phase.PREARM


def test_prearm_not_lost_when_first_tick_is_delayed():
    logic, status, pose, _ = start_logic()
    # 首拍晚于 prearm_sec 时也必须先发 PREARM，不能在下一拍漏掉。
    first = logic.step(status, pose, False, 10.0)
    assert first.flight_command == CMD_PREARM_STREAM
    assert first.target_altitude_m == pytest.approx(logic.takeoff_alt_m)
    assert logic.phase is Phase.PREARM

    second = logic.step(status, pose, False, 10.0 + logic.prearm_sec + 0.1)
    assert second.flight_command == CMD_SET_OFFBOARD
    assert logic.phase is Phase.WAIT_OFFBOARD


def test_offboard_timeout_aborts_and_stops_stream():
    logic, status, pose, t = start_logic()
    logic.step(status, pose, False, t)  # CMD_PREARM_STREAM
    t += logic.prearm_sec
    logic.step(status, pose, False, t)  # CMD_SET_OFFBOARD
    t += logic.offboard_timeout_s + 0.1
    result = logic.step(status, pose, False, t)
    assert logic.phase is Phase.ABORTED
    assert result.mission_state == STATE_ABORTED
    assert result.flight_command == CMD_STOP_STREAM
    # ABORTED 之后不得再输出任何 /flight/command。
    assert logic.step(status, pose, False, t + 0.1).flight_command is None


def test_arm_timeout_aborts_and_stops_stream():
    logic, status, pose, t = start_logic()
    logic.step(status, pose, False, t)
    t += logic.prearm_sec
    logic.step(status, pose, False, t)
    status.in_offboard = True
    t += 0.05
    result = logic.step(status, pose, False, t)
    assert result.flight_command == CMD_ARM
    t += logic.arm_timeout_s + 0.1
    result = logic.step(status, pose, False, t)
    assert logic.phase is Phase.ABORTED
    assert result.flight_command == CMD_STOP_STREAM


# ---------------------------------------------------------------------------
# 三种模式全流程
# ---------------------------------------------------------------------------
def test_hover_full_sequence():
    logic, status, pose, t = start_logic()
    t = to_takeoff(logic, status, pose, t)
    t = to_waypoint(logic, status, pose, t)

    result = logic.step(status, pose, False, t)
    assert result.setpoint == pytest.approx((0.0, 0.0))
    t += logic.hover_sec + 0.01
    result = logic.step(status, pose, False, t)
    assert result.flight_command == CMD_LAND

    # 仍在空中：绝不能提前 CMD_DISARM。
    for _ in range(4):
        t += 1.0
        assert logic.step(status, pose, False, t).flight_command is None
    assert logic.phase is Phase.LANDING

    status.landed = True
    status.airborne = False
    t += 0.1
    result = logic.step(status, pose, False, t)
    assert result.flight_command is None
    t += logic.land_confirm_s + 0.01
    result = logic.step(status, pose, False, t)
    assert logic.phase is Phase.DISARMING
    assert result.flight_command == CMD_DISARM

    status.armed = False
    t += 0.1
    result = logic.step(status, pose, False, t)
    assert logic.phase is Phase.DONE
    assert result.mission_state == STATE_DONE
    assert result.flight_command is None


def test_line_full_sequence():
    logic, status, pose, t = start_logic("line")
    t = to_takeoff(logic, status, pose, t)
    t = to_waypoint(logic, status, pose, t)

    expected = [(0.0, 0.0), (logic.line_dist_m, 0.0), (0.0, 0.0)]
    for index, point in enumerate(expected):
        result = logic.step(status, pose, True, t)
        assert result.setpoint == pytest.approx(point)
        t += logic.dwell_sec + 0.01
        result = logic.step(status, pose, True, t)
        if index + 1 < len(expected):
            assert logic.phase is Phase.WAYPOINT
            assert logic.current_waypoint_index == index + 1
        else:
            assert logic.phase is Phase.LANDING
            assert result.flight_command == CMD_LAND


def test_box_full_sequence():
    logic, status, pose, t = start_logic("box")
    t = to_takeoff(logic, status, pose, t)
    t = to_waypoint(logic, status, pose, t)

    d = logic.box_size_m
    expected = [(0.0, 0.0), (d, 0.0), (d, d), (0.0, d), (0.0, 0.0)]
    for index, point in enumerate(expected):
        result = logic.step(status, pose, True, t)
        assert result.setpoint == pytest.approx(point)
        assert result.mission_state == STATE_PATROL
        t += logic.dwell_sec + 0.01
        result = logic.step(status, pose, True, t)
        if index + 1 < len(expected):
            assert logic.phase is Phase.WAYPOINT
        else:
            assert logic.phase is Phase.LANDING
            assert result.flight_command == CMD_LAND


def test_origin_offset_latched_for_line():
    logic, status, pose, t = start_logic("line", origin=(3.5, -1.2))
    assert (logic.origin_x, logic.origin_y) == pytest.approx((3.5, -1.2))
    t = to_takeoff(logic, status, pose, t)

    # TAKEOFF 阶段持续输出起飞点目标。
    result = logic.step(status, pose, False, t)
    assert result.setpoint == pytest.approx((3.5, -1.2))

    t = to_waypoint(logic, status, pose, t)
    expected = [
        (3.5, -1.2),
        (3.5 + logic.line_dist_m, -1.2),
        (3.5, -1.2),
    ]
    for index, point in enumerate(expected):
        result = logic.step(status, pose, True, t)
        assert result.setpoint == pytest.approx(point)
        t += logic.dwell_sec + 0.01
        logic.step(status, pose, True, t)
        if index + 1 < len(expected):
            assert logic.phase is Phase.WAYPOINT


# ---------------------------------------------------------------------------
# 人工接管 / Offboard 掉线永久熔断
# ---------------------------------------------------------------------------
def test_manual_override_in_takeoff_aborts_without_command():
    logic, status, pose, t = start_logic()
    t = to_takeoff(logic, status, pose, t)
    status.manual_override_latched = True
    result = logic.step(status, pose, False, t + 0.1)
    assert logic.phase is Phase.ABORTED
    assert result.mission_state == STATE_ABORTED
    assert result.flight_command is None
    assert "人工接管" in logic.abort_reason
    # 后续绝不反抢。
    assert logic.step(status, pose, False, t + 0.2).flight_command is None


def test_in_offboard_drop_in_takeoff_aborts():
    logic, status, pose, t = start_logic()
    t = to_takeoff(logic, status, pose, t)
    status.in_offboard = False
    result = logic.step(status, pose, False, t + 0.1)
    assert logic.phase is Phase.ABORTED
    assert result.flight_command is None


def test_in_offboard_drop_in_waypoint_aborts():
    logic, status, pose, t = start_logic("line")
    t = to_takeoff(logic, status, pose, t)
    t = to_waypoint(logic, status, pose, t)
    status.in_offboard = False
    result = logic.step(status, pose, False, t + 0.1)
    assert logic.phase is Phase.ABORTED
    assert result.flight_command is None


# ---------------------------------------------------------------------------
# 空中异常安全降落
# ---------------------------------------------------------------------------
def test_geofence_triggers_land():
    logic, status, pose, t = start_logic("line")
    t = to_takeoff(logic, status, pose, t)
    t = to_waypoint(logic, status, pose, t)
    pose.x = logic.geofence_radius_m + 0.5
    result = logic.step(status, pose, False, t + 0.1)
    assert logic.phase is Phase.LANDING
    assert result.flight_command == CMD_LAND
    assert "电子围栏" in result.event


def test_takeoff_timeout_triggers_land():
    logic, status, pose, t = start_logic()
    t = to_takeoff(logic, status, pose, t)
    # 高度一直不上升。
    result = logic.step(
        status, pose, False, t + logic.takeoff_timeout_s + 0.1
    )
    assert logic.phase is Phase.LANDING
    assert result.flight_command == CMD_LAND


def test_waypoint_timeout_triggers_land():
    logic, status, pose, t = start_logic("line")
    t = to_takeoff(logic, status, pose, t)
    t = to_waypoint(logic, status, pose, t)
    # 完成第一个 (0,0) 航点，进入 (0.6,0)；位姿仍停在原点，永远到不了。
    logic.step(status, pose, True, t)
    t += logic.dwell_sec + 0.01
    logic.step(status, pose, True, t)
    assert logic.current_waypoint_index == 1
    t += 0.1
    logic.step(status, pose, False, t)
    result = logic.step(
        status, pose, False, t + logic.waypoint_timeout_s + 0.1
    )
    assert logic.phase is Phase.LANDING
    assert result.flight_command == CMD_LAND


def test_short_ev_flicker_does_not_land():
    logic, status, pose, t = start_logic()
    t = to_takeoff(logic, status, pose, t)
    t = to_waypoint(logic, status, pose, t)

    status.ev_healthy = False
    logic.step(status, pose, False, t + 0.1)   # 开始计时
    status.ev_healthy = True
    logic.step(status, pose, False, t + 0.6)   # 0.5 s 内恢复 -> 计时清零
    status.ev_healthy = False
    logic.step(status, pose, False, t + 0.7)   # 重新开始计时
    logic.step(status, pose, False, t + 1.5)   # 0.8 s < 1.0 s
    assert logic.phase is Phase.WAYPOINT


def test_sustained_ev_loss_triggers_land():
    logic, status, pose, t = start_logic()
    t = to_takeoff(logic, status, pose, t)
    t = to_waypoint(logic, status, pose, t)
    status.ev_healthy = False
    logic.step(status, pose, False, t + 0.1)
    result = logic.step(
        status, pose, False, t + 0.1 + logic.health_loss_timeout_s + 0.1
    )
    assert logic.phase is Phase.LANDING
    assert result.flight_command == CMD_LAND


def test_sustained_communication_loss_triggers_land():
    logic, status, pose, t = start_logic()
    t = to_takeoff(logic, status, pose, t)
    t = to_waypoint(logic, status, pose, t)
    status.communication_ok = False
    logic.step(status, pose, False, t + 0.1)
    result = logic.step(
        status, pose, False, t + 0.1 + logic.health_loss_timeout_s + 0.1
    )
    assert logic.phase is Phase.LANDING
    assert result.flight_command == CMD_LAND


def test_health_loss_timer_not_reset_by_waypoint_advance():
    logic, status, pose, t = start_logic("line", dwell_sec=0.2)
    t = to_takeoff(logic, status, pose, t)
    t = to_waypoint(logic, status, pose, t)

    logic.step(status, pose, True, t)              # wp0 开始稳停
    logic.step(status, pose, True, t + 0.25)       # 前进到 wp1
    assert logic.current_waypoint_index == 1

    start = t + 0.3
    status.ev_healthy = False
    logic.step(status, pose, True, start)          # 健康丢失计时开始
    logic.step(status, pose, True, start + 0.2)    # 推进到 wp2，计时不得清零
    assert logic.phase is Phase.WAYPOINT
    result = logic.step(status, pose, True, start + 1.1)
    assert logic.phase is Phase.LANDING
    assert result.flight_command == CMD_LAND


# ---------------------------------------------------------------------------
# 落地确认与航点判定
# ---------------------------------------------------------------------------
def test_disarm_only_after_landed_and_not_airborne():
    logic, status, pose, t = start_logic()
    t = to_hover_landing(logic, status, pose, t)

    status.landed = False
    status.airborne = True
    for _ in range(5):
        t += 0.5
        assert logic.step(status, pose, False, t).flight_command is None
    assert logic.phase is Phase.LANDING

    # landed 但 airborne 仍为 true：依旧不允许 disarm。
    status.landed = True
    status.airborne = True
    for _ in range(3):
        t += 0.5
        assert logic.step(status, pose, False, t).flight_command is None

    status.airborne = False
    t += 0.1
    assert logic.step(status, pose, False, t).flight_command is None
    t += logic.land_confirm_s + 0.01
    result = logic.step(status, pose, False, t)
    assert result.flight_command == CMD_DISARM


def test_pid_target_reached_satisfies_waypoint_without_pose_error():
    logic, status, pose, t = start_logic("box")
    t = to_takeoff(logic, status, pose, t)
    t = to_waypoint(logic, status, pose, t)
    # 位姿仍在原点，但 /pid/target_reached=true 也应允许完成航点。
    for _ in range(5):
        logic.step(status, pose, True, t)
        t += logic.dwell_sec + 0.01
        logic.step(status, pose, True, t)
    assert logic.phase is Phase.LANDING


def test_dwell_resets_when_leaving_waypoint():
    logic, status, pose, t = start_logic("line")
    t = to_takeoff(logic, status, pose, t)
    t = to_waypoint(logic, status, pose, t)

    logic.step(status, pose, False, t)  # 在 (0,0) 开始稳停计时
    t += 2.0
    logic.step(status, pose, False, t)  # 2 s < 3 s，仍在计时
    pose.x = 1.0
    logic.step(status, pose, False, t + 0.01)  # 离开航点 -> 计时清零
    assert logic.phase is Phase.WAYPOINT
    assert logic.current_waypoint_index == 0

    pose.x = 0.0
    restart = t + 0.02
    logic.step(status, pose, False, restart)  # 重新开始计时
    logic.step(status, pose, False, restart + 2.9)
    assert logic.current_waypoint_index == 0
    logic.step(status, pose, False, restart + 3.05)
    assert logic.current_waypoint_index == 1


# ---------------------------------------------------------------------------
# CarCommand 映射与模式设置
# ---------------------------------------------------------------------------
def test_mission_id_mapping_and_unknown_options():
    assert mission_mode_from_id(1) == "patrol_m1"
    assert mission_mode_from_id(3) == "hover"
    assert mission_mode_from_id(4) == "box"
    for unknown in (0, 2, 5, 6, 255, None, "x"):
        assert mission_mode_from_id(unknown) is None


def test_set_mode_only_in_idle():
    logic = new_logic()
    assert logic.set_mode("box") is True
    assert logic.mode == "box"

    status = make_status()
    pose = make_pose()
    assert logic.start(status, pose, 0.0)[0] is True
    assert logic.set_mode("line") is False
    assert logic.mode == "box"


def test_invalid_mode_and_parameters_rejected():
    with pytest.raises(ValueError):
        new_logic(mode="circle")
    with pytest.raises(ValueError):
        new_logic(takeoff_alt_m=0.0)
    with pytest.raises(ValueError):
        new_logic(geofence_radius_m=-1.0)
    with pytest.raises(ValueError):
        new_logic(health_loss_timeout_s=0.0)


def test_patrol_m1_full_serpentine_altitude_and_return_home():
    """M1 基本部分：1.8 m 起飞 -> 5 行 30 格蛇形全覆盖 -> 返航 H 点降落上锁。"""
    logic = new_logic(mode="patrol_m1")
    assert logic.mission_id == 1
    assert logic.active_takeoff_alt_m == pytest.approx(1.8)

    status = make_status()
    pose = make_pose(0.0, 0.0)
    assert logic.start(status, pose, 0.0)[0] is True
    # 1(起飞稳停) + 5*3(5 行蛇形含中点) + 2(返航中点 + H 点) = 18 个航点
    assert logic.total_waypoints == 18

    # PREARM 下发的必须是 1.80 m
    res = logic.step(status, pose, False, 0.0)
    assert res.flight_command == CMD_PREARM_STREAM
    assert res.target_altitude_m == pytest.approx(1.8)

    # 切 Offboard -> 解锁 -> 爬升至 1.8 m
    res = logic.step(status, pose, False, 1.5)
    assert res.flight_command == CMD_SET_OFFBOARD
    status.in_offboard = True
    res = logic.step(status, pose, False, 1.6)
    assert res.flight_command == CMD_ARM
    status.armed = True
    status.landed = False
    status.airborne = True
    res = logic.step(status, pose, False, 1.7)
    assert res.phase is Phase.TAKEOFF

    # 仅到 1.2 m 时不应进入 WAYPOINT（必须达到 1.8 m ± 0.15 m）
    status.current_height = 1.2
    res = logic.step(status, pose, False, 4.0)
    assert res.phase is Phase.TAKEOFF

    status.current_height = 1.8
    logic.step(status, pose, False, 5.0)
    res = logic.step(status, pose, False, 6.0)
    assert res.phase is Phase.WAYPOINT
    assert res.mission_state == STATE_PATROL

    # 逐点走完 18 个航点，校验最远角 (4.05, 3.25) 在 M1 矩形围栏内不会触发降落，
    # 且最后 2 段报告 STATE_RETURN_HOME
    t = 6.5
    saw_far_corner = False
    saw_return_home = False
    for _ in range(18):
        assert logic.phase is Phase.WAYPOINT
        wx, wy = res.setpoint
        if wx > 4.0 and wy > 3.2:
            saw_far_corner = True
        if res.mission_state == STATE_RETURN_HOME:
            saw_return_home = True
        pose = make_pose(wx, wy)
        logic.step(status, pose, False, t)
        t += 2.1  # 覆盖最长 2.0 s 的 H 点稳停
        res = logic.step(status, pose, False, t)
        t += 0.5

    assert saw_far_corner is True
    assert saw_return_home is True
    assert res.phase is Phase.LANDING
    assert res.flight_command == CMD_LAND

    # 落地确认 -> 上锁 -> DONE，且 DONE 后允许再次切模式重新启动
    status.landed = True
    status.airborne = False
    logic.step(status, pose, False, t)
    res = logic.step(status, pose, False, t + 1.0)
    assert res.flight_command == CMD_DISARM
    status.armed = False
    res = logic.step(status, pose, False, t + 1.1)
    assert res.phase is Phase.DONE

    assert logic.set_mode("hover") is True
    status.in_offboard = False
    assert logic.start(status, pose, t + 2.0)[0] is True


def test_patrol_m1_rectangular_geofence_triggers_land():
    """M1 超出 4.8x4.0 m 场地 + 0.35 m 余量时，立即触发安全降落。"""
    logic = new_logic(mode="patrol_m1")
    status = make_status()
    pose = make_pose(0.0, 0.0)
    assert logic.start(status, pose, 0.0)[0] is True
    logic.step(status, pose, False, 0.0)
    logic.step(status, pose, False, 1.5)
    status.in_offboard = True
    logic.step(status, pose, False, 1.6)
    status.armed = True
    status.landed = False
    status.airborne = True
    status.current_height = 1.8
    logic.step(status, pose, False, 1.7)
    logic.step(status, pose, False, 2.0)
    res = logic.step(status, pose, False, 3.0)
    assert res.phase is Phase.WAYPOINT

    # 场地 x = 0.35 + 4.90 = 5.25 > 4.80 + 0.35 (5.15) -> 越界降落
    res = logic.step(status, make_pose(4.90, 1.0), False, 3.5)
    assert res.phase is Phase.LANDING
    assert res.flight_command == CMD_LAND
