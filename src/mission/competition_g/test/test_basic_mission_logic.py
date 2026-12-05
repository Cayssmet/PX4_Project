"""BasicMissionStateMachine 纯逻辑单测（零 rclpy / 零硬件）。

覆盖：硬门控逐项拒绝、车端 mission_id=1 触发与非 1 忽略、手动启动、H 点
坐标互转、field_scale 缩比、5 行蛇形航点顺序与围栏裁剪、矩形电子围栏越界
CMD_LAND、人工接管永久熔断、LANDING 高度安全门控（0.86 m 绝不 DISARM）、
阶段超时、健康丢失与短抖动容忍、全流程
IDLE -> READY -> PREARM -> TAKEOFF -> PATROL -> RETURN_HOME -> LANDING
-> DISARMING -> DONE。
"""

from __future__ import annotations

import pytest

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
    STATE_ABORTED,
    STATE_DONE,
    STATE_IDLE,
    STATE_LANDING,
    STATE_PATROL,
    STATE_READY,
    STATE_RETURN_HOME,
    STATE_TAKEOFF,
)

ORIGIN = (3.5, -1.2)
HOME = (0.35, 0.35)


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


def new_logic(**kwargs) -> BasicMissionStateMachine:
    return BasicMissionStateMachine(**kwargs)


def start_logic(**kwargs):
    logic = new_logic(**kwargs)
    status = make_status()
    pose = make_pose(*ORIGIN)
    ok, reason = logic.start(status, pose, 0.0)
    assert ok, reason
    return logic, status, pose, 0.0


def to_takeoff(logic, status, pose, t):
    """PREARM -> SET_OFFBOARD -> ARM -> TAKEOFF，返回进入 TAKEOFF 的时刻。"""
    result = logic.step(status, pose, False, t)
    assert result.flight_command == CMD_PREARM_STREAM
    assert result.target_altitude_m == pytest.approx(logic.takeoff_alt_m)
    assert result.mission_state == STATE_READY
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


def to_patrol(logic, status, pose, t):
    """到高并稳定后进入第一个巡逻航点。"""
    t = to_takeoff(logic, status, pose, t)
    status.height_valid = True
    status.current_height = logic.takeoff_alt_m
    t += 0.1
    logic.step(status, pose, False, t)
    assert logic.phase is Phase.TAKEOFF
    t += logic.alt_hold_s + 0.01
    result = logic.step(status, pose, False, t)
    assert logic.phase is Phase.PATROL
    assert result.mission_state == STATE_PATROL
    assert logic.current_waypoint_index == 0
    return t


def set_pose_to_field(logic, pose, field_point):
    pose.x, pose.y = logic.field_to_odom(*field_point)


def complete_patrol(logic, status, pose, t):
    """走完全部 10 个蛇形航点，返回进入 RETURN_HOME 的时刻。"""
    total = logic.total_waypoints
    assert total == 10
    for index, field_point in enumerate(logic.patrol_waypoints_field):
        set_pose_to_field(logic, pose, field_point)
        result = logic.step(status, pose, False, t)
        assert logic.phase is Phase.PATROL
        assert result.current_waypoint_index == index
        t += logic.waypoint_dwell_sec + 0.01
        result = logic.step(status, pose, False, t)
        if index + 1 < total:
            assert logic.phase is Phase.PATROL
            assert logic.current_waypoint_index == index + 1
        else:
            assert logic.phase is Phase.RETURN_HOME
            assert result.mission_state == STATE_RETURN_HOME
            assert logic.current_waypoint_index == total
    return t


def to_landing(logic, status, pose, t):
    """巡逻 -> 返航 -> H 点稳停 -> LANDING（已发 CMD_LAND）。"""
    t = to_patrol(logic, status, pose, t)
    t = complete_patrol(logic, status, pose, t)
    pose.x, pose.y = logic.field_to_odom(*HOME)
    result = logic.step(status, pose, False, t)
    assert logic.phase is Phase.RETURN_HOME
    assert result.setpoint == pytest.approx(ORIGIN)
    t += logic.home_dwell_sec + 0.01
    result = logic.step(status, pose, False, t)
    assert logic.phase is Phase.LANDING
    assert result.flight_command == CMD_LAND
    assert result.mission_state == STATE_LANDING
    status.landed = True
    status.airborne = False
    return t


# ---------------------------------------------------------------------------
# IDLE / READY 与启动硬门控
# ---------------------------------------------------------------------------
def test_idle_reports_ready_when_gate_ok():
    logic = new_logic()
    result = logic.step(make_status(), make_pose(1.0, 2.0), False, 0.0)
    assert logic.phase is Phase.IDLE
    assert result.mission_state == STATE_READY
    assert result.flight_command is None
    assert result.setpoint is None
    assert result.active_mission_id == 0
    assert result.total_waypoints == 10
    assert result.current_waypoint_index == 0


def test_idle_reports_idle_when_gate_fails():
    logic = new_logic()
    result = logic.step(
        make_status(communication_ok=False), make_pose(1.0, 2.0), False, 0.0
    )
    assert result.mission_state == STATE_IDLE


@pytest.mark.parametrize(
    "overrides, token",
    [
        ({"communication_ok": False}, "communication_ok=false"),
        ({"ev_healthy": False}, "ev_healthy=false"),
        ({"height_valid": False}, "height_valid=false"),
        ({"manual_override_latched": True}, "manual_override_latched=true"),
        ({"armed": True}, "armed=true"),
    ],
)
def test_gate_rejects_status_problems(overrides, token):
    logic = new_logic()
    ok, reason = logic.start(make_status(**overrides), make_pose(*ORIGIN), 0.0)
    assert not ok
    assert token in reason
    assert logic.phase is Phase.IDLE
    assert logic.has_origin is False


def test_gate_rejects_invalid_pose():
    logic = new_logic()
    ok, reason = logic.start(make_status(), make_pose(valid=False), 0.0)
    assert not ok
    assert "pose_valid=false" in reason
    assert logic.phase is Phase.IDLE


def test_gate_rejects_non_finite_pose():
    logic = new_logic()
    ok, reason = logic.start(
        make_status(), make_pose(float("nan"), 0.0), 0.0
    )
    assert not ok
    assert "非有限值" in reason


def test_gate_reports_all_problems():
    logic = new_logic()
    ok, reason = logic.start(FlightStatusSnapshot(), make_pose(valid=False), 0.0)
    assert not ok
    for token in (
        "communication_ok=false",
        "ev_healthy=false",
        "height_valid=false",
        "pose_valid=false",
    ):
        assert token in reason


# ---------------------------------------------------------------------------
# 双启动入口
# ---------------------------------------------------------------------------
def test_car_mission_id_1_starts():
    logic = new_logic()
    ok, reason = logic.handle_car_command(
        1, 7, make_status(), make_pose(*ORIGIN), 0.0
    )
    assert ok, reason
    assert logic.phase is Phase.PREARM
    assert logic.active_mission_id == 1
    assert logic.origin == pytest.approx(ORIGIN)
    assert logic.has_origin is True


@pytest.mark.parametrize("mission_id", [0, 2, 3, 4, 5, 255])
def test_car_other_mission_ids_ignored(mission_id):
    logic = new_logic()
    ok, reason = logic.handle_car_command(
        mission_id, 1, make_status(), make_pose(*ORIGIN), 0.0
    )
    assert not ok
    assert "只处理 1" in reason
    assert logic.phase is Phase.IDLE
    assert logic.has_origin is False


def test_car_command_ignored_when_not_idle():
    logic, status, pose, _ = start_logic()
    ok, reason = logic.handle_car_command(1, 9, status, pose, 0.1)
    assert not ok
    assert "不是 IDLE" in reason
    assert logic.phase is Phase.PREARM


def test_manual_start_shares_hard_gate():
    logic = new_logic()
    ok, reason = logic.start(
        make_status(ev_healthy=False), make_pose(*ORIGIN), 0.0
    )
    assert not ok
    assert "ev_healthy=false" in reason
    assert logic.phase is Phase.IDLE

    ok, reason = logic.start(make_status(), make_pose(*ORIGIN), 0.0)
    assert ok
    assert logic.phase is Phase.PREARM


def test_repeat_start_rejected_while_active():
    logic, status, pose, _ = start_logic()
    ok, reason = logic.start(status, pose, 0.1)
    assert not ok
    assert "不能重复启动" in reason


def test_car_command_after_done_ignored():
    logic = new_logic()
    logic.phase = Phase.DONE
    ok, reason = logic.handle_car_command(
        1, 1, make_status(), make_pose(*ORIGIN), 0.0
    )
    assert not ok
    assert logic.phase is Phase.DONE


# ---------------------------------------------------------------------------
# 坐标映射与 field_scale
# ---------------------------------------------------------------------------
def test_home_field_mapping_and_inverse():
    logic, _, _, _ = start_logic()
    assert logic.odom_to_field(*ORIGIN) == pytest.approx(HOME)
    assert logic.field_to_odom(*HOME) == pytest.approx(ORIGIN)
    for field_point in ((0.55, 0.55), (4.25, 3.45), (1.0, 2.0)):
        odom_point = logic.field_to_odom(*field_point)
        assert logic.odom_to_field(*odom_point) == pytest.approx(field_point)


def test_mapping_before_latch_outputs_home():
    logic = new_logic()
    assert logic.has_origin is False
    assert logic.odom_to_field(9.0, -4.0) == pytest.approx(HOME)


def test_field_scale_shrinks_waypoint_offsets():
    logic = new_logic(field_scale=0.4)
    assert logic.field_scale == pytest.approx(0.4)
    waypoints = logic.patrol_waypoints_field
    assert waypoints[0] == pytest.approx(
        (
            HOME[0] + (0.55 - HOME[0]) * 0.4,
            HOME[1] + (0.55 - HOME[1]) * 0.4,
        )
    )
    assert waypoints[-1] == pytest.approx(
        (
            HOME[0] + (4.25 - HOME[0]) * 0.4,
            HOME[1] + (3.45 - HOME[1]) * 0.4,
        )
    )
    full = new_logic(field_scale=1.0).patrol_waypoints_field
    for scaled, unscaled in zip(waypoints, full):
        assert scaled[0] - HOME[0] == pytest.approx(
            (unscaled[0] - HOME[0]) * 0.4
        )
        assert scaled[1] - HOME[1] == pytest.approx(
            (unscaled[1] - HOME[1]) * 0.4
        )


@pytest.mark.parametrize("scale", [0.1, 0.19, 1.01, 2.0])
def test_field_scale_out_of_range_rejected(scale):
    with pytest.raises(ValueError):
        new_logic(field_scale=scale)


def test_scale_fence_option():
    scaled = new_logic(field_scale=0.4, scale_fence_with_field=True)
    # 上界随 field_scale 缩放，下界（H 后/右侧）不缩小以保起飞安全裕量
    assert scaled.fence_field == pytest.approx((0.05, 2.03, 0.05, 1.71))
    unscaled = new_logic(field_scale=0.4, scale_fence_with_field=False)
    assert unscaled.fence_field == pytest.approx((0.05, 4.55, 0.05, 3.75))


def test_takeoff_inset_shifts_takeoff_setpoint_inward():
    logic = new_logic(takeoff_inset_m=0.15)
    ok, _ = logic.start(make_status(), make_pose(1.0, 2.0), 0.0)
    assert ok
    # PREARM/WAIT_OFFBOARD 期间在地面仍保持原点
    r_pre = logic.step(make_status(), make_pose(1.0, 2.0), False, 0.1)
    assert r_pre.setpoint == pytest.approx((1.0, 2.0))
    logic.step(make_status(), make_pose(1.0, 2.0), False, 2.0)
    logic.step(make_status(in_offboard=True), make_pose(1.0, 2.0), False, 2.1)
    # 解锁进入 TAKEOFF 后目标点向开阔场内侧 (+0.15, +0.15) 偏移
    r_tko = logic.step(
        make_status(in_offboard=True, armed=True),
        make_pose(1.0, 2.0),
        False,
        2.2,
    )
    assert r_tko.phase is Phase.TAKEOFF
    assert r_tko.setpoint == pytest.approx((1.15, 2.15))


# ---------------------------------------------------------------------------
# 蛇形航点与电子围栏
# ---------------------------------------------------------------------------
def test_snake_waypoint_order_y_first_six_columns():
    logic = new_logic(
        patrol_axis="y_first",
        home_field_x_m=0.50,
        home_field_y_m=0.50,
        x_cols_m=(0.55, 1.20, 2.00, 2.80, 3.60, 4.25),
        y_min_m=0.55,
        y_max_m=3.35,
    )
    expected = [
        (0.55, 0.55),
        (0.55, 3.35),
        (1.20, 3.35),
        (1.20, 0.55),
        (2.00, 0.55),
        (2.00, 3.35),
        (2.80, 3.35),
        (2.80, 0.55),
        (3.60, 0.55),
        (3.60, 3.35),
        (4.25, 3.35),
        (4.25, 0.55),
    ]
    assert logic.total_waypoints == 12
    assert list(logic.patrol_waypoints_field) == expected
    # 最后一点 Y=0.55 与起飞点 H(0.50, 0.50) 同侧，返航纯单轴直线后退
    assert abs(logic.patrol_waypoints_field[-1][1] - 0.50) <= 0.06


def test_snake_y_first_scaled_and_validation():
    logic = new_logic(
        patrol_axis="y_first",
        home_field_x_m=0.50,
        home_field_y_m=0.50,
        field_scale=0.4,
    )
    assert logic.total_waypoints == 12
    # 最后一点 (0.50 + 3.75*0.4, 0.50 + 0.05*0.4) = (2.00, 0.52)
    assert logic.patrol_waypoints_field[-1] == pytest.approx((2.00, 0.52))
    with pytest.raises(ValueError):
        new_logic(patrol_axis="z_first")
    with pytest.raises(ValueError):
        new_logic(patrol_axis="y_first", y_min_m=3.0, y_max_m=2.0)


def test_snake_y_first_safe_center_return():
    logic = new_logic(
        patrol_axis="y_first",
        home_field_x_m=0.50,
        home_field_y_m=0.50,
        x_cols_m=(0.55, 1.20, 2.00, 2.80, 3.60, 4.35),
        y_min_m=0.70,
        y_max_m=3.55,
        return_safe_y_m=1.50,
    )
    assert logic.total_waypoints == 14
    assert logic.patrol_waypoints_field[-3:] == (
        (4.35, 0.70),
        (4.35, 1.50),
        (0.50, 1.50),
    )


def test_snake_waypoint_order_full_size():
    logic = new_logic()
    expected = [
        (0.55, 0.55),
        (4.25, 0.55),
        (4.25, 1.20),
        (0.55, 1.20),
        (0.55, 2.00),
        (4.25, 2.00),
        (4.25, 2.80),
        (0.55, 2.80),
        (0.55, 3.45),
        (4.25, 3.45),
    ]
    waypoints = logic.patrol_waypoints_field
    assert len(waypoints) == len(expected) == logic.total_waypoints
    for got, want in zip(waypoints, expected):
        assert got == pytest.approx(want)


def test_snake_row_directions_alternate():
    logic = new_logic()
    waypoints = logic.patrol_waypoints_field
    for row in range(5):
        first = waypoints[row * 2]
        second = waypoints[row * 2 + 1]
        assert first[1] == pytest.approx(second[1])
        if row % 2 == 0:
            assert first[0] < second[0]
        else:
            assert first[0] > second[0]


def test_fence_clips_generated_waypoints():
    logic = new_logic(fence_x_max_m=2.0, fence_y_max_m=2.0)
    for field_x, field_y in logic.patrol_waypoints_field:
        assert 0.05 <= field_x <= 2.0 + 1.0e-9
        assert 0.05 <= field_y <= 2.0 + 1.0e-9
    assert logic.patrol_waypoints_field[1] == pytest.approx((2.0, 0.55))
    assert logic.patrol_waypoints_field[8] == pytest.approx((0.55, 2.0))


def test_fence_must_cover_home():
    with pytest.raises(ValueError):
        new_logic(fence_x_min_m=0.5)
    with pytest.raises(ValueError):
        new_logic(fence_y_max_m=0.2)


def test_fence_violation_in_takeoff_triggers_land():
    logic, status, pose, t = start_logic()
    t = to_takeoff(logic, status, pose, t)
    x_min, x_max, y_min, y_max = logic.fence_field
    set_pose_to_field(logic, pose, (x_max + 0.2, (y_min + y_max) / 2.0))
    result = logic.step(status, pose, False, t + 0.1)
    assert logic.phase is Phase.LANDING
    assert result.flight_command == CMD_LAND
    assert "电子围栏" in result.event


def test_fence_violation_in_patrol_triggers_land():
    logic, status, pose, t = start_logic()
    t = to_patrol(logic, status, pose, t)
    y_min, y_max = logic.fence_field[2], logic.fence_field[3]
    set_pose_to_field(logic, pose, (1.0, y_max + 0.2))
    result = logic.step(status, pose, False, t + 0.1)
    assert logic.phase is Phase.LANDING
    assert result.flight_command == CMD_LAND
    assert result.setpoint is None


# ---------------------------------------------------------------------------
# 人工接管 / Offboard 掉线永久熔断
# ---------------------------------------------------------------------------
def test_manual_override_in_patrol_aborts_without_output():
    logic, status, pose, t = start_logic()
    t = to_patrol(logic, status, pose, t)
    status.manual_override_latched = True
    result = logic.step(status, pose, False, t + 0.1)
    assert logic.phase is Phase.ABORTED
    assert result.mission_state == STATE_ABORTED
    assert result.flight_command is None
    assert result.setpoint is None
    assert result.flags & 16
    assert "人工接管" in logic.abort_reason
    # 后续绝不反抢。
    follow = logic.step(status, pose, False, t + 0.2)
    assert follow.flight_command is None
    assert follow.setpoint is None
    assert logic.active_mission_id == 1


@pytest.mark.parametrize("phase", [Phase.TAKEOFF, Phase.PATROL])
def test_in_offboard_drop_aborts(phase):
    logic, status, pose, t = start_logic()
    if phase is Phase.PATROL:
        t = to_patrol(logic, status, pose, t)
    else:
        t = to_takeoff(logic, status, pose, t)
    status.in_offboard = False
    result = logic.step(status, pose, False, t + 0.1)
    assert logic.phase is Phase.ABORTED
    assert result.flight_command is None
    assert "in_offboard=false" in logic.abort_reason


# ---------------------------------------------------------------------------
# 落地安全确认（修复提前 DISARM）
# ---------------------------------------------------------------------------
def test_landing_never_disarms_at_086m():
    logic, status, pose, t = start_logic()
    t = to_landing(logic, status, pose, t)
    status.landed = True
    status.airborne = False
    status.height_valid = True
    status.current_height = 0.86
    for step in range(1, 15):
        result = logic.step(status, pose, False, t + 0.5 * step)
        assert result.flight_command is None
        assert logic.phase is Phase.LANDING


def test_landing_disarms_after_low_height_and_confirm_window():
    logic, status, pose, t = start_logic()
    t = to_landing(logic, status, pose, t)
    status.landed = True
    status.airborne = False
    status.height_valid = True
    status.current_height = 0.35

    assert logic.step(status, pose, False, t + 0.1).flight_command is None
    assert logic.step(status, pose, False, t + 0.6).flight_command is None
    result = logic.step(
        status, pose, False, t + 0.1 + logic.land_confirm_s + 0.01
    )
    assert logic.phase is Phase.DISARMING
    assert result.flight_command == CMD_DISARM

    status.armed = False
    result = logic.step(status, pose, False, t + 2.0)
    assert logic.phase is Phase.DONE
    assert result.mission_state == STATE_DONE
    assert result.active_mission_id == 0


def test_landing_accepts_invalid_height_after_confirm_window():
    logic, status, pose, t = start_logic()
    t = to_landing(logic, status, pose, t)
    status.landed = True
    status.airborne = False
    status.height_valid = False
    status.current_height = 0.0

    assert logic.step(status, pose, False, t + 0.1).flight_command is None
    result = logic.step(
        status, pose, False, t + 0.1 + logic.land_confirm_s + 0.01
    )
    assert result.flight_command == CMD_DISARM


def test_landing_waits_for_not_airborne():
    logic, status, pose, t = start_logic()
    t = to_landing(logic, status, pose, t)
    status.landed = True
    status.airborne = True
    status.height_valid = True
    status.current_height = 0.1
    for step in range(1, 6):
        assert (
            logic.step(status, pose, False, t + 0.5 * step).flight_command
            is None
        )
    assert logic.phase is Phase.LANDING
    status.airborne = False
    assert logic.step(status, pose, False, t + 3.0).flight_command is None
    result = logic.step(
        status, pose, False, t + 3.0 + logic.land_confirm_s + 0.01
    )
    assert result.flight_command == CMD_DISARM


def test_disarm_command_sent_only_once():
    logic, status, pose, t = start_logic()
    t = to_landing(logic, status, pose, t)
    status.landed = True
    status.airborne = False
    status.height_valid = True
    status.current_height = 0.1
    logic.step(status, pose, False, t + 0.1)
    result = logic.step(
        status, pose, False, t + 0.1 + logic.land_confirm_s + 0.01
    )
    assert result.flight_command == CMD_DISARM
    # 上锁 ACK 尚未回来时不得重复发 DISARM。
    for step in range(1, 5):
        assert (
            logic.step(status, pose, False, t + 2.0 + 0.1 * step).flight_command
            is None
        )
    assert logic.phase is Phase.DISARMING


# ---------------------------------------------------------------------------
# 超时与健康丢失
# ---------------------------------------------------------------------------
def test_takeoff_timeout_triggers_land():
    logic, status, pose, t = start_logic()
    t = to_takeoff(logic, status, pose, t)
    result = logic.step(
        status, pose, False, t + logic.takeoff_timeout_s + 0.1
    )
    assert logic.phase is Phase.LANDING
    assert result.flight_command == CMD_LAND


def test_waypoint_timeout_triggers_land():
    logic, status, pose, t = start_logic()
    t = to_patrol(logic, status, pose, t)
    result = logic.step(
        status, pose, False, t + logic.waypoint_timeout_s + 0.1
    )
    assert logic.phase is Phase.LANDING
    assert result.flight_command == CMD_LAND


def test_return_timeout_triggers_land():
    logic, status, pose, t = start_logic()
    t = to_patrol(logic, status, pose, t)
    t = complete_patrol(logic, status, pose, t)
    result = logic.step(
        status, pose, False, t + logic.return_timeout_s + 0.1
    )
    assert logic.phase is Phase.LANDING
    assert result.flight_command == CMD_LAND


def test_short_health_flicker_tolerated():
    logic, status, pose, t = start_logic()
    t = to_patrol(logic, status, pose, t)

    status.ev_healthy = False
    logic.step(status, pose, False, t + 0.1)  # 丢失计时开始
    status.ev_healthy = True
    logic.step(status, pose, False, t + 0.6)  # 0.5 s 内恢复 -> 清零
    status.ev_healthy = False
    logic.step(status, pose, False, t + 0.7)  # 重新计时
    logic.step(status, pose, False, t + 1.5)  # 0.8 s < 1.0 s
    assert logic.phase is Phase.PATROL


def test_sustained_ev_loss_triggers_land():
    logic, status, pose, t = start_logic()
    t = to_patrol(logic, status, pose, t)
    status.ev_healthy = False
    logic.step(status, pose, False, t + 0.1)
    result = logic.step(
        status, pose, False, t + 0.1 + logic.health_loss_timeout_s + 0.1
    )
    assert logic.phase is Phase.LANDING
    assert result.flight_command == CMD_LAND


def test_sustained_communication_loss_triggers_land():
    logic, status, pose, t = start_logic()
    t = to_patrol(logic, status, pose, t)
    status.communication_ok = False
    logic.step(status, pose, False, t + 0.1)
    result = logic.step(
        status, pose, False, t + 0.1 + logic.health_loss_timeout_s + 0.1
    )
    assert logic.phase is Phase.LANDING
    assert result.flight_command == CMD_LAND


def test_health_loss_timer_not_reset_by_waypoint_advance():
    logic, status, pose, t = start_logic()
    logic.waypoint_dwell_sec = 0.2
    t = to_patrol(logic, status, pose, t)

    set_pose_to_field(logic, pose, logic.patrol_waypoints_field[0])
    logic.step(status, pose, False, t)
    logic.step(status, pose, False, t + 0.25)
    assert logic.current_waypoint_index == 1

    start = t + 0.3
    status.ev_healthy = False
    set_pose_to_field(logic, pose, logic.patrol_waypoints_field[1])
    logic.step(status, pose, False, start)
    logic.step(status, pose, False, start + 0.2)  # 推进到 wp2，计时不得清零
    result = logic.step(status, pose, False, start + 1.1)
    assert logic.phase is Phase.LANDING
    assert result.flight_command == CMD_LAND


def test_health_loss_timer_survives_takeoff_to_patrol_transition():
    logic, status, pose, t = start_logic(alt_hold_s=0.1)
    t = to_takeoff(logic, status, pose, t)

    status.ev_healthy = False
    logic.step(status, pose, False, t + 0.05)  # TAKEOFF 中开始丢失计时
    status.current_height = logic.takeoff_alt_m
    logic.step(status, pose, False, t + 0.10)  # 高度稳定计时开始
    result = logic.step(status, pose, False, t + 0.21)  # TAKEOFF -> PATROL
    assert logic.phase is Phase.PATROL

    # 阶段切换不得重置健康计时：累计 1.15 s > 1.0 s 必须降落。
    result = logic.step(status, pose, False, t + 1.20)
    assert logic.phase is Phase.LANDING
    assert result.flight_command == CMD_LAND


def test_offboard_timeout_aborts_and_stops_stream():
    logic, status, pose, t = start_logic()
    logic.step(status, pose, False, t)
    t += logic.prearm_sec
    logic.step(status, pose, False, t)
    assert logic.phase is Phase.WAIT_OFFBOARD
    result = logic.step(
        status, pose, False, t + logic.offboard_timeout_s + 0.1
    )
    assert logic.phase is Phase.ABORTED
    assert result.flight_command == CMD_STOP_STREAM
    assert logic.step(status, pose, False, t + 20.0).flight_command is None


def test_prearm_command_sent_exactly_once():
    logic, status, pose, t = start_logic()
    commands = []
    for index in range(29):
        result = logic.step(status, pose, False, t + index * 0.05)
        if result.flight_command is not None:
            commands.append(result.flight_command)
    assert commands == [CMD_PREARM_STREAM]
    assert logic.phase is Phase.PREARM


# ---------------------------------------------------------------------------
# 进度 / flags / 返航稳停
# ---------------------------------------------------------------------------
def test_waypoint_index_progress_and_return_home():
    logic, status, pose, t = start_logic()
    assert logic.current_waypoint_index == 0
    t = to_patrol(logic, status, pose, t)
    assert logic.current_waypoint_index == 0
    t = complete_patrol(logic, status, pose, t)
    assert logic.phase is Phase.RETURN_HOME
    assert logic.current_waypoint_index == logic.total_waypoints == 10


def test_return_home_target_is_latched_origin():
    logic, status, pose, t = start_logic()
    t = to_patrol(logic, status, pose, t)
    t = complete_patrol(logic, status, pose, t)
    set_pose_to_field(logic, pose, (1.0, 2.0))
    result = logic.step(status, pose, False, t)
    assert logic.phase is Phase.RETURN_HOME
    assert result.setpoint == pytest.approx(ORIGIN)


def test_home_dwell_sec_before_landing():
    logic, status, pose, t = start_logic()
    t = to_patrol(logic, status, pose, t)
    t = complete_patrol(logic, status, pose, t)
    pose.x, pose.y = logic.field_to_odom(*HOME)

    logic.step(status, pose, False, t)  # 开始返航点稳停
    result = logic.step(status, pose, False, t + logic.home_dwell_sec - 0.1)
    assert logic.phase is Phase.RETURN_HOME
    assert result.flight_command is None
    result = logic.step(status, pose, False, t + logic.home_dwell_sec + 0.01)
    assert logic.phase is Phase.LANDING
    assert result.flight_command == CMD_LAND


def test_flags_bitmask():
    logic = new_logic()
    result = logic.step(
        make_status(
            ev_healthy=True, armed=True, manual_override_latched=True
        ),
        make_pose(*ORIGIN),
        False,
        0.0,
    )
    assert result.flags == 1 | 2 | 16
    assert result.mission_state == STATE_IDLE


def test_active_mission_id_lifecycle():
    logic = new_logic()
    assert logic.active_mission_id == 0
    logic, status, pose, t = start_logic()
    assert logic.active_mission_id == 1
    logic.phase = Phase.DONE
    assert logic.active_mission_id == 0
    logic.phase = Phase.ABORTED
    assert logic.active_mission_id == 1


# ---------------------------------------------------------------------------
# 全流程
# ---------------------------------------------------------------------------
def test_full_mission_sequence():
    logic = new_logic()
    status = make_status()
    pose = make_pose(*ORIGIN)
    t = 0.0

    # IDLE -> READY
    result = logic.step(status, pose, False, t)
    assert result.mission_state == STATE_READY

    # READY -> PREARM
    ok, reason = logic.start(status, pose, t)
    assert ok, reason
    assert logic.phase is Phase.PREARM
    assert logic.active_mission_id == 1

    # PREARM -> WAIT_OFFBOARD
    result = logic.step(status, pose, False, t)
    assert result.flight_command == CMD_PREARM_STREAM
    t += logic.prearm_sec
    result = logic.step(status, pose, False, t)
    assert result.flight_command == CMD_SET_OFFBOARD

    # WAIT_OFFBOARD -> ARMING
    status.in_offboard = True
    t += 0.05
    result = logic.step(status, pose, False, t)
    assert result.flight_command == CMD_ARM

    # ARMING -> TAKEOFF
    status.armed = True
    t += 0.05
    result = logic.step(status, pose, False, t)
    assert logic.phase is Phase.TAKEOFF
    status.landed = False
    status.airborne = True

    # TAKEOFF -> PATROL
    status.current_height = logic.takeoff_alt_m
    t += 0.1
    logic.step(status, pose, False, t)
    t += logic.alt_hold_s + 0.01
    result = logic.step(status, pose, False, t)
    assert logic.phase is Phase.PATROL
    assert result.mission_state == STATE_PATROL

    # 10 个蛇形航点
    for index, field_point in enumerate(logic.patrol_waypoints_field):
        set_pose_to_field(logic, pose, field_point)
        logic.step(status, pose, False, t)
        assert logic.current_waypoint_index == index
        t += logic.waypoint_dwell_sec + 0.01
        result = logic.step(status, pose, False, t)
    assert logic.phase is Phase.RETURN_HOME
    assert result.mission_state == STATE_RETURN_HOME

    # RETURN_HOME -> LANDING
    pose.x, pose.y = logic.field_to_odom(*HOME)
    logic.step(status, pose, False, t)
    t += logic.home_dwell_sec + 0.01
    result = logic.step(status, pose, False, t)
    assert logic.phase is Phase.LANDING
    assert result.flight_command == CMD_LAND

    # LANDING -> DISARMING
    status.landed = True
    status.airborne = False
    status.current_height = 0.05
    logic.step(status, pose, False, t + 0.1)
    result = logic.step(
        status, pose, False, t + 0.1 + logic.land_confirm_s + 0.01
    )
    assert logic.phase is Phase.DISARMING
    assert result.flight_command == CMD_DISARM

    # DISARMING -> DONE
    status.armed = False
    result = logic.step(status, pose, False, t + 2.0)
    assert logic.phase is Phase.DONE
    assert result.mission_state == STATE_DONE
    assert result.active_mission_id == 0
    assert result.total_waypoints == 10
    assert result.current_waypoint_index == 10


# ---------------------------------------------------------------------------
# 参数校验
# ---------------------------------------------------------------------------
@pytest.mark.parametrize(
    "kwargs",
    [
        {"takeoff_alt_m": 0.0},
        {"wp_tol_m": 0.0},
        {"waypoint_timeout_s": 0.0},
        {"health_loss_timeout_s": 0.0},
        {"land_confirm_s": -1.0},
        {"x_min_m": 4.0, "x_max_m": 1.0},
        {"y_rows_m": ()},
        {"fence_x_min_m": 2.0, "fence_x_max_m": 1.0},
    ],
)
def test_invalid_parameters_rejected(kwargs):
    with pytest.raises(ValueError):
        new_logic(**kwargs)
