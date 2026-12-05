# -*- coding: utf-8 -*-
"""px4_offboard 安全门控 / 人工接管熔断 / 预热设定点的纯逻辑单测。

不依赖 ROS、串口、pymavlink，可在任意 Python 3.10+ 上直接运行：
    python3 test/test_flight_control_logic.py
"""

import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

from px4_offboard import flight_guard as fg  # noqa: E402

NAN = float("nan")


def command(guard, cmd, **kw):
    args = dict(communication_ok=True, ev_healthy=True, armed=False,
                landed=False, airborne=False, target_altitude_m=NAN)
    args.update(kw)
    return guard.handle_command(cmd, **args)


def prearm(guard, altitude=1.8):
    return command(guard, fg.CMD_PREARM_STREAM, target_altitude_m=altitude)


def healthy_estimator():
    return {
        "attitude_ok": True,
        "vel_horiz_ok": True,
        "vel_vert_ok": True,
        "pos_horiz_rel_ok": True,
        "pos_horiz_abs_ok": False,
        "pos_vert_rel_ok": True,
        "pos_vert_abs_ok": False,
    }


# ---------------------------------------------------------------------------
# 安全底线 / 命令门控
# ---------------------------------------------------------------------------


def test_uplink_disabled_rejects_every_command():
    guard = fg.FlightGuard(enable_uplink=False)
    for cmd in (fg.CMD_PREARM_STREAM, fg.CMD_SET_OFFBOARD, fg.CMD_ARM,
                fg.CMD_LAND, fg.CMD_DISARM, fg.CMD_STOP_STREAM,
                fg.CMD_RESET_OVERRIDE):
        decision = command(guard, cmd, landed=True)
        assert not decision.accepted, cmd
        assert "enable_uplink" in decision.reason
    assert not guard.streaming
    assert not guard.should_send_setpoint()


def test_unknown_and_none_commands_are_rejected():
    guard = fg.FlightGuard(enable_uplink=True)
    assert not command(guard, fg.CMD_NONE).accepted
    assert not command(guard, 99).accepted
    assert not command(guard, "bad").accepted


def test_prearm_starts_zero_stream_and_updates_altitude():
    guard = fg.FlightGuard(enable_uplink=True)
    decision = prearm(guard, 1.8)
    assert decision.accepted and decision.action == fg.ACTION_START_STREAM
    assert decision.target_altitude_m == 1.8
    assert guard.streaming and guard.allow_prearm_zero
    assert guard.should_send_setpoint()

    plan = fg.plan_setpoint(
        streaming=guard.should_send_setpoint(), cmd_vel=None,
        cmd_vel_age_s=None, cmd_vel_timeout_s=0.3,
        zero_when_missing=guard.allow_prearm_zero,
        target_altitude_m=guard.target_altitude_m,
        current_height_m=NAN, height_valid=False,
        altitude_mode="position_z")
    assert plan is not None and plan.source == "prearm_zero"
    assert (plan.vx, plan.vy, plan.vz, plan.yaw_rate) == (0.0, 0.0, 0.0, 0.0)
    assert plan.use_position_z and plan.altitude_m == 1.8


def test_prearm_falls_back_to_current_height():
    guard = fg.FlightGuard(enable_uplink=True)
    decision = prearm(guard, NAN)
    assert decision.accepted and decision.target_altitude_m is None

    plan = fg.plan_setpoint(
        streaming=guard.streaming, zero_when_missing=True,
        target_altitude_m=guard.target_altitude_m,
        current_height_m=0.42, height_valid=True,
        altitude_mode="position_z")
    assert plan is not None
    assert plan.use_position_z and abs(plan.altitude_m - 0.42) < 1e-9


def test_prearm_nan_does_not_clear_existing_target():
    guard = fg.FlightGuard(enable_uplink=True)
    prearm(guard, 1.8)
    decision = prearm(guard, NAN)
    assert decision.accepted and decision.target_altitude_m is None
    assert guard.target_altitude_m == 1.8


def test_setpoint_uses_fresh_cmd_vel_then_stops_when_stale():
    plan = fg.plan_setpoint(
        streaming=True, cmd_vel=(0.2, -0.1, 0.0, 0.05),
        cmd_vel_age_s=0.1, cmd_vel_timeout_s=0.3,
        zero_when_missing=False, altitude_mode="position_z",
        target_altitude_m=2.0)
    assert plan is not None and plan.source == "cmd_vel"
    assert (plan.vx, plan.vy, plan.vz, plan.yaw_rate) == (0.2, -0.1, 0.0, 0.05)

    assert fg.plan_setpoint(
        streaming=True, cmd_vel=(0.2, -0.1, 0.0, 0.05),
        cmd_vel_age_s=0.5, cmd_vel_timeout_s=0.3,
        zero_when_missing=False) is None


def test_note_cmd_vel_disables_prearm_zero():
    guard = fg.FlightGuard(enable_uplink=True)
    prearm(guard)
    assert guard.allow_prearm_zero
    guard.note_cmd_vel()
    assert not guard.allow_prearm_zero
    assert fg.plan_setpoint(
        streaming=guard.streaming, cmd_vel=None, cmd_vel_age_s=None,
        zero_when_missing=guard.allow_prearm_zero) is None


def test_position_z_needs_target_or_fresh_height():
    plan = fg.plan_setpoint(
        streaming=True, zero_when_missing=True, target_altitude_m=NAN,
        current_height_m=NAN, height_valid=False, altitude_mode="position_z")
    assert plan is not None and not plan.use_position_z
    assert math.isnan(plan.altitude_m)

    plan = fg.plan_setpoint(
        streaming=True, zero_when_missing=True, target_altitude_m=2.5,
        current_height_m=1.0, height_valid=True, altitude_mode="off")
    assert not plan.use_position_z


def test_set_offboard_gates():
    guard = fg.FlightGuard(enable_uplink=True)
    # 还没推设定点
    assert not command(guard, fg.CMD_SET_OFFBOARD).accepted
    prearm(guard)
    # 通信不健康
    assert not command(guard, fg.CMD_SET_OFFBOARD,
                       communication_ok=False).accepted
    decision = command(guard, fg.CMD_SET_OFFBOARD)
    assert decision.accepted and decision.action == fg.ACTION_DO_SET_MODE
    assert (decision.main_mode, decision.sub_mode) == (6, 0)


def test_arm_gates():
    guard = fg.FlightGuard(enable_uplink=True)
    prearm(guard)
    assert not command(guard, fg.CMD_ARM, ev_healthy=False).accepted
    assert not command(guard, fg.CMD_ARM,
                       communication_ok=False).accepted
    decision = command(guard, fg.CMD_ARM)
    assert decision.accepted and decision.action == fg.ACTION_ARM_DISARM
    assert decision.arm is True


def test_land_marks_active_exit_and_stops_stream():
    guard = fg.FlightGuard(enable_uplink=True)
    prearm(guard)
    guard.observe_flight_state(in_offboard=True, main_mode=6, armed=True)

    decision = command(guard, fg.CMD_LAND, armed=True)
    assert decision.accepted
    assert decision.action == fg.ACTION_DO_SET_MODE
    assert (decision.main_mode, decision.sub_mode) == (4, 6)
    assert decision.mark_active_exit
    assert not guard.streaming and guard.active_exit

    event = guard.observe_flight_state(in_offboard=False, main_mode=4,
                                       armed=True)
    assert not event.latched, "本节点主动 LAND 不得被判成人工接管"


def test_stop_stream_stops_setpoint_but_keeps_ev_path():
    guard = fg.FlightGuard(enable_uplink=True)
    prearm(guard)
    guard.observe_flight_state(in_offboard=True, main_mode=6, armed=True)

    decision = command(guard, fg.CMD_STOP_STREAM)
    assert decision.accepted and decision.action == fg.ACTION_STOP_STREAM
    assert not guard.streaming and guard.active_exit
    assert not guard.should_send_setpoint()

    # ★ 人工/主动停流绝不影响 EV ODOMETRY(331)
    assert fg.should_send_ev_odometry(
        enable_uplink=True, want_pose=True, pose_fresh=True)

    event = guard.observe_flight_state(in_offboard=False, main_mode=3,
                                       armed=True)
    assert not event.latched


def test_disarm_only_on_ground():
    guard = fg.FlightGuard(enable_uplink=True)
    prearm(guard)
    assert not command(guard, fg.CMD_DISARM,
                       landed=False, airborne=False).accepted
    assert not command(guard, fg.CMD_DISARM,
                       landed=True, airborne=True).accepted
    decision = command(guard, fg.CMD_DISARM, landed=True, airborne=False)
    assert decision.accepted and decision.arm is False
    assert not guard.streaming and guard.active_exit


# ---------------------------------------------------------------------------
# 人工接管永久熔断
# ---------------------------------------------------------------------------


def test_manual_override_latches_and_never_retakes():
    guard = fg.FlightGuard(enable_uplink=True)
    prearm(guard)
    guard.observe_flight_state(in_offboard=True, main_mode=6, armed=True)

    event = guard.observe_flight_state(in_offboard=False, main_mode=3,
                                       armed=True)
    assert event.latched and event.stopped_stream
    assert guard.manual_override_latched
    assert not guard.streaming
    assert not guard.should_send_setpoint()

    # 反抢全部拒绝
    assert not command(guard, fg.CMD_SET_OFFBOARD).accepted
    assert not command(guard, fg.CMD_ARM, ev_healthy=True).accepted
    assert not command(guard, fg.CMD_PREARM_STREAM).accepted

    # 但停流/降落/落地 disarm 仍必须可用
    assert command(guard, fg.CMD_STOP_STREAM).accepted
    assert command(guard, fg.CMD_LAND).accepted
    assert command(guard, fg.CMD_DISARM, landed=True,
                   airborne=False).accepted

    # EV 继续
    assert fg.should_send_ev_odometry(
        enable_uplink=True, want_pose=True, pose_fresh=True)


def test_manual_override_is_sticky_across_heartbeats():
    guard = fg.FlightGuard(enable_uplink=True)
    prearm(guard)
    guard.observe_flight_state(in_offboard=True, main_mode=6, armed=True)
    guard.observe_flight_state(in_offboard=False, main_mode=2, armed=True)
    for _ in range(5):
        guard.observe_flight_state(in_offboard=False, main_mode=6, armed=False)
        guard.observe_flight_state(in_offboard=True, main_mode=6, armed=False)
    assert guard.manual_override_latched


def test_reset_override_requires_disarmed_and_reenables_flow():
    guard = fg.FlightGuard(enable_uplink=True)
    prearm(guard)
    guard.observe_flight_state(in_offboard=True, main_mode=6, armed=True)
    guard.observe_flight_state(in_offboard=False, main_mode=3, armed=True)
    assert guard.manual_override_latched

    assert not command(guard, fg.CMD_RESET_OVERRIDE, armed=True).accepted
    assert guard.manual_override_latched

    assert command(guard, fg.CMD_RESET_OVERRIDE, armed=False).accepted
    assert not guard.manual_override_latched
    assert not guard.streaming and not guard.active_exit

    # 复位后必须重新 PREARM，不能直接反抢
    assert not command(guard, fg.CMD_SET_OFFBOARD).accepted
    assert prearm(guard).accepted
    assert command(guard, fg.CMD_SET_OFFBOARD).accepted


def test_heartbeat_before_any_offboard_never_latches():
    guard = fg.FlightGuard(enable_uplink=True)
    prearm(guard)
    event = guard.observe_flight_state(in_offboard=False, main_mode=3,
                                       armed=True)
    assert not event.latched
    assert not guard.manual_override_latched


def test_offboard_heartbeat_alone_does_not_latch():
    guard = fg.FlightGuard(enable_uplink=True)
    prearm(guard)
    for _ in range(3):
        event = guard.observe_flight_state(in_offboard=True, main_mode=6,
                                           armed=True)
        assert not event.latched
    assert not guard.manual_override_latched


# ---------------------------------------------------------------------------
# EV 健康 / ACK 过滤
# ---------------------------------------------------------------------------


def test_ev_health_requires_fresh_estimator_and_horizontal_tests():
    est = healthy_estimator()
    assert fg.evaluate_ev_health(est, 0.1, 0.5)
    assert not fg.evaluate_ev_health(None, 0.1, 0.5)
    assert not fg.evaluate_ev_health(est, 0.6, 0.5)

    for key in ("attitude_ok", "vel_horiz_ok"):
        broken = dict(est)
        broken[key] = False
        assert not fg.evaluate_ev_health(broken, 0.1, 0.5), key

    broken = dict(est)
    broken["pos_horiz_rel_ok"] = False
    broken["pos_horiz_abs_ok"] = False
    assert not fg.evaluate_ev_health(broken, 0.1, 0.5)

    assert fg.evaluate_ev_health(est, 0.1, 0.5, pose_age_s=0.1,
                                 pose_timeout_s=0.3, require_pose=True)
    assert not fg.evaluate_ev_health(est, 0.1, 0.5, pose_age_s=0.4,
                                     pose_timeout_s=0.3, require_pose=True)
    assert not fg.evaluate_ev_health(est, 0.1, 0.5, pose_age_s=None,
                                     require_pose=True)


def test_ev_keepalive_is_independent_of_uplink_state():
    assert not fg.should_send_ev_odometry(
        enable_uplink=False, want_pose=True, pose_fresh=True)
    assert not fg.should_send_ev_odometry(
        enable_uplink=True, want_pose=False, pose_fresh=True)
    assert not fg.should_send_ev_odometry(
        enable_uplink=True, want_pose=True, pose_fresh=False)
    assert fg.should_send_ev_odometry(
        enable_uplink=True, want_pose=True, pose_fresh=True)


def test_plan_position_setpoint_target_prearm_and_stale():
    # 未开流直接停发
    assert fg.plan_position_setpoint(
        streaming=False, target_pose=(1.0, 2.0), target_pose_age_s=0.05,
        target_altitude_m=1.2) is None

    # 新鲜目标点 + 目标高度
    plan = fg.plan_position_setpoint(
        streaming=True, target_pose=(0.6, -0.2), target_pose_age_s=0.1,
        target_pose_timeout_s=1.0, target_altitude_m=1.2)
    assert plan is not None
    assert plan.x == 0.6 and plan.y == -0.2 and plan.altitude_m == 1.2
    assert plan.source == "target_pose"

    # PREARM 尚无目标点时用当前新鲜位姿锁原地
    pre = fg.plan_position_setpoint(
        streaming=True, target_pose=None, target_pose_age_s=None,
        zero_when_missing=True, current_pose=(0.1, 0.2),
        current_pose_fresh=True, target_altitude_m=1.2)
    assert pre is not None and pre.source == "prearm_hold"
    assert pre.x == 0.1 and pre.y == 0.2 and pre.altitude_m == 1.2

    # 目标过期且非 PREARM 必须停发
    assert fg.plan_position_setpoint(
        streaming=True, target_pose=(0.6, -0.2), target_pose_age_s=1.5,
        target_pose_timeout_s=1.0, zero_when_missing=False,
        target_altitude_m=1.2) is None

    # 非有限目标或无任何有效高度必须停发
    assert fg.plan_position_setpoint(
        streaming=True, target_pose=(fg.NAN, 0.0), target_pose_age_s=0.05,
        target_altitude_m=1.2) is None
    assert fg.plan_position_setpoint(
        streaming=True, target_pose=(0.0, 0.0), target_pose_age_s=0.05,
        target_altitude_m=fg.NAN, current_height_m=fg.NAN,
        height_valid=False) is None

    # 无目标高度时退回新鲜当前高度
    fb = fg.plan_position_setpoint(
        streaming=True, target_pose=(0.0, 0.0), target_pose_age_s=0.05,
        target_altitude_m=fg.NAN, current_height_m=1.15, height_valid=True)
    assert fb is not None and fb.altitude_m == 1.15


def test_ack_filter_ignores_routine_512():
    assert not fg.should_record_ack(512)
    assert fg.should_record_ack(176)
    assert fg.should_record_ack(400)


# ---------------------------------------------------------------------------

if __name__ == "__main__":
    fns = [(k, v) for k, v in sorted(globals().items())
           if k.startswith("test_") and callable(v)]
    fails = 0
    for name, fn in fns:
        try:
            fn()
            print(f"  PASS  {name}")
        except Exception as exc:  # noqa: BLE001
            print(f"  FAIL  {name}: {exc}")
            fails += 1
    print(f"\n{len(fns) - fails}/{len(fns)} 通过")
    sys.exit(1 if fails else 0)
