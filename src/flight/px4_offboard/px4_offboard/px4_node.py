# -*- coding: utf-8 -*-
"""px4_node.py —— 树莓派 ↔ PX4 的 MAVLink 桥。

v4（T-003）在原有只读遥测基础上增加**自动控制通道**：

* `/flight/command`（`uav_interfaces/msg/FlightCommand`）驱动预热设定点、
  切 Offboard、解锁、AUTO_LAND、落地 disarm、停流与人工熔断复位；
* 纯逻辑安全门控在 `flight_guard.py`，本文件只负责 ROS/串口/MAVLink 粘合；
* **人工接管永久熔断**：进入过 Offboard 后飞控自行脱离（非本节点主动
  LAND/STOP/DISARM）立即停发设定点并拒绝反抢，但 EV `ODOMETRY(331)` 继续；
* `enable_uplink=false` 仍是默认安全底线：只读遥测，拒绝一切控制命令。

为什么用 MAVLink 而不是 uXRCE-DDS
--------------------------------
实测（v3.0.0 那套 DDS 方案）飞控固定向外灌 27 条话题、约 35 KB/s，
而 CH340 这条线在 115200 只有 11.5 KB/s、460800 直接 0 数据 —— 线路被撑爆。
MAVLink 只发几条基础消息，其余按需点名，实测 **6.5 KB/s 就拿到 25 Hz 位置**。

★ MAVLink 没有 `OffboardControlMode`
------------------------------------
DDS 路线上要另发 `OffboardControlMode` 当心跳。MAVLink 路线上**设定点流本身就是心跳**：
`SET_POSITION_TARGET_LOCAL_NED` 以 ≥2 Hz 持续发，PX4 才认为外部控制在线；
停发超过 `COM_OF_LOSS_T`（默认 1 s）就退出 offboard。

线程模型
--------
rclpy 的默认定时器不适合「阻塞读串口」，所以串口读写放在一个独立线程里，
共享状态用锁保护；ROS 侧只用定时器发 `/flight/status`。ROS 回调**只缓存
命令意图**，真正的串口写全部在 IO 线程里做（避免两个线程交错写串口）。
"""

from __future__ import annotations

import math
import os
import sys
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy

from std_msgs.msg import Header
from uav_interfaces.msg import FlightCommand, FlightStatus

from . import mavlink_codec as mc
from . import flight_guard as fg
from . import frames


# 需要定时点名的消息：msgid -> 参数名后缀
POLL_TARGETS = {
    mc.MSG_LOCAL_POSITION_NED: "local_position_ned_hz",
    mc.MSG_ATTITUDE: "attitude_hz",
    mc.MSG_EXTENDED_SYS_STATE: "extended_sys_state_hz",
    mc.MSG_ESTIMATOR_STATUS: "estimator_status_hz",
}


class Px4Node(Node):

    def __init__(self):
        super().__init__("px4_node")

        # ---------------- 参数 ----------------
        self.declare_parameter("serial_device", "/dev/flight_controller")
        self.declare_parameter("baud", 115200)
        self.declare_parameter("heartbeat_hz", 2.0)
        self.declare_parameter("local_position_ned_hz", 25.0)
        self.declare_parameter("attitude_hz", 10.0)
        self.declare_parameter("extended_sys_state_hz", 2.0)
        self.declare_parameter("estimator_status_hz", 2.0)
        self.declare_parameter("status_publish_hz", 10.0)
        self.declare_parameter("stale_timeout_ms", 500.0)
        self.declare_parameter("reconnect_interval_ms", 2000)
        self.declare_parameter("print_status", True)

        # ---------------- 第二阶段：上行（默认关闭）----------------
        # ★ 默认关闭是安全设计。打开后本节点会真的往飞控写东西：
        #   ① VISION_POSITION_ESTIMATE → 进 EKF2，会把位置原点重锚到我们发的坐标上；
        #   ② SET_POSITION_TARGET_LOCAL_NED → 就是 offboard 的设定点流本身（没有额外心跳消息）。
        #   地面验证时务必拆桨，且先只开①、确认 cs_ev_pos 翻 true 之后再加②。
        self.declare_parameter("enable_uplink", False)
        self.declare_parameter("send_vision_position", True)
        self.declare_parameter("send_setpoint", True)
        self.declare_parameter("vision_position_estimate_hz", 30.0)
        self.declare_parameter("setpoint_hz", 10.0)
        self.declare_parameter("pose_topic", "/map/current_pose")
        self.declare_parameter("cmd_vel_topic", "/pid/cmd_vel")
        self.declare_parameter("target_pose_topic", "/pid/target_pose")
        self.declare_parameter("command_topic", "/flight/command")
        self.declare_parameter("pose_timeout_ms", 300.0)
        self.declare_parameter("cmd_vel_timeout_ms", 300.0)
        self.declare_parameter("target_pose_timeout_ms", 1000.0)
        # "velocity" = 速度控制（/pid/cmd_vel）；
        # "position" = PX4 原生 100 Hz 位置控制（/pid/target_pose，mask=0x09F8）
        self.declare_parameter("control_mode", "velocity")
        # "odometry" = ODOMETRY(331)（推荐）；"vpe" = VISION_POSITION_ESTIMATE(102)
        self.declare_parameter("ev_msg_type", "odometry")
        # True 时串口打开后发一次 SET_MESSAGE_INTERVAL(511)，让飞控按频率发流，
        # 并停止高频 REQUEST_MESSAGE(512) 轮询（详见 _configure_message_intervals）。
        self.declare_parameter("use_message_interval", False)
        # 有限值 = ENU 弧度，锁死该航向（同时忽略 yaw_rate）；NaN = 保持原 yaw_rate 行为。
        self.declare_parameter("hold_yaw_rad", float("nan"))

        # ---------------- 垂直通道归谁管（G 题必须拍死的架构选择）----------------
        # "off"        : 保持现状 —— 三个轴都用速度。`/pid/cmd_vel` 目前**只给
        #                vx/vy/yaw_rate，linear.z 从不赋值（恒 0）**，所以等于
        #                「垂直速度目标永远是 0」，飞机不会有意识地升降。
        # "position_z" : **高度交给 PX4 自己的定高环**。我们只发一个目标高度：
        #                Z 用位置设定点、XY 仍用速度，mask = 0x05E3。
        # 为什么默认 off：这是飞行行为的选择，不该混在一次「修 bug」里悄悄改掉。
        # 选 position_z 的理由见 README「垂直通道」一节：飞控有 100 Hz 的测距融合，
        # 我们这条链路只有 25 Hz + 20 ms 延迟，闭环放在飞控上更稳。
        self.declare_parameter("altitude_mode", "off")
        self.declare_parameter("target_altitude_m", float("nan"))

        p = self.get_parameter
        self._dev = p("serial_device").value
        self._baud = int(p("baud").value)
        self._status_hz = float(p("status_publish_hz").value)
        self._stale_s = float(p("stale_timeout_ms").value) / 1000.0
        self._reconnect_s = float(p("reconnect_interval_ms").value) / 1000.0
        self._verbose = bool(p("print_status").value)

        self._poll_interval = {}
        for msgid, name in POLL_TARGETS.items():
            hz = float(p(name).value)
            if hz > 0.0:
                self._poll_interval[msgid] = 1.0 / hz
        self._heartbeat_interval = (1.0 / float(p("heartbeat_hz").value)
                                    if float(p("heartbeat_hz").value) > 0 else 0.0)

        self._enable_uplink = bool(p("enable_uplink").value)
        self._want_pose = bool(p("send_vision_position").value)
        self._want_sp = bool(p("send_setpoint").value)
        self._vpe_interval = (1.0 / float(p("vision_position_estimate_hz").value)
                              if float(p("vision_position_estimate_hz").value) > 0 else 0.0)
        self._sp_interval = (1.0 / float(p("setpoint_hz").value)
                             if float(p("setpoint_hz").value) > 0 else 0.0)
        self._pose_timeout_s = float(p("pose_timeout_ms").value) / 1000.0
        self._cmd_vel_timeout_s = float(p("cmd_vel_timeout_ms").value) / 1000.0
        self._target_pose_timeout_s = float(p("target_pose_timeout_ms").value) / 1000.0
        self._control_mode = str(p("control_mode").value).strip().lower()
        if self._control_mode not in ("velocity", "position"):
            self.get_logger().warning(
                f"control_mode='{self._control_mode}' 不认识，退回 'velocity'（只认 velocity / position）")
            self._control_mode = "velocity"

        self._ev_msg_type = str(p("ev_msg_type").value).strip().lower()
        if self._ev_msg_type not in ("odometry", "vpe"):
            self.get_logger().warning(
                f"ev_msg_type='{self._ev_msg_type}' 不认识，退回 'odometry'（只认 odometry / vpe）")
            self._ev_msg_type = "odometry"
        self._use_message_interval = bool(p("use_message_interval").value)
        self._hold_yaw_rad = float(p("hold_yaw_rad").value)
        if math.isinf(self._hold_yaw_rad):
            self.get_logger().warning("hold_yaw_rad 不能是 Inf，按 NaN（不锁航向）处理")
            self._hold_yaw_rad = float("nan")

        self._alt_mode = str(p("altitude_mode").value).strip().lower()
        if self._alt_mode not in ("off", "position_z"):
            self.get_logger().warning(
                f"altitude_mode='{self._alt_mode}' 不认识，退回 'off'（只认 off / position_z）")
            self._alt_mode = "off"
        # 目标高度由「参数回调」写、串口线程读 —— 不跨线程调 get_parameter
        self._target_alt = float(p("target_altitude_m").value)
        self._warned_no_altitude = False
        self.add_on_set_parameters_callback(self._on_param_update)

        # ---------------- 状态 ----------------
        self._lock = threading.Lock()
        self._hb = None
        self._hb_t = 0.0
        self._lpn = None
        self._lpn_t = 0.0
        self._att = None
        self._att_t = 0.0
        self._ext = None
        self._ext_t = 0.0
        self._est = None
        self._est_t = 0.0
        self._serial_ok = False
        self._bytes_in = 0
        self._bytes_out = 0
        self._acks = 0
        self._texts = []
        # 上行缓存（由 ROS 回调写入，串口线程读走）
        # (px, py, pz, qw, qx, qy, qz, usec) —— map(ENU/FLU) 原始值 + 扫描时间戳
        self._pose = None
        self._pose_t = 0.0
        self._sp = None              # (vx, vy, vz, yaw_rate)        —— map(ENU) 世界系速度
        self._sp_t = 0.0
        self._target_pose = None     # (x, y)                        —— map(ENU) 目标位置
        self._target_pose_t = 0.0
        self._vpe_sent = 0
        self._odom_sent = 0
        self._ev_reset_counter = 0
        self._sp_sent = 0
        self._sp_pos_z = 0
        self._sp_prearm = 0
        self._yaw_hold_sent = 0
        self._next_vpe = 0.0
        self._next_sp = 0.0

        # 安全门控 / 人工接管熔断 / 预热设定点（纯 Python，可单测）
        self._guard = fg.FlightGuard(self._enable_uplink, self._target_alt)
        # ROS 回调只入队命令意图；串口线程统一写，避免多线程交错写串口
        self._pending_cmds = []
        self._last_ack_cmd = 0
        self._last_ack_result = 0

        # ---------------- ROS 接口 ----------------
        self._status_pub = self.create_publisher(FlightStatus, "/flight/status", 10)
        # 命令话题**始终订阅**：即使 enable_uplink=false 也要明确告警并拒绝，
        # 而不是让上层误以为命令已经生效。
        self.create_subscription(
            FlightCommand, str(p("command_topic").value),
            self._on_flight_command, 10)

        # 阶段二会用到的订阅（现在先建好但不发上行，便于观察数据是否到位）
        qos = QoSProfile(depth=10)
        qos.reliability = ReliabilityPolicy.BEST_EFFORT
        qos.durability = DurabilityPolicy.VOLATILE
        qos.history = HistoryPolicy.KEEP_LAST

        if self._enable_uplink:
            from geometry_msgs.msg import PoseStamped, TwistStamped
            self.create_subscription(
                PoseStamped, str(p("pose_topic").value), self._on_pose, 10)
            self.create_subscription(
                TwistStamped, str(p("cmd_vel_topic").value), self._on_cmd_vel, 10)
            self.create_subscription(
                PoseStamped, str(p("target_pose_topic").value), self._on_target_pose, 10)
            ev_name = "ODOMETRY(331)" if self._ev_msg_type == "odometry" \
                else "VISION_POSITION_ESTIMATE(102)"
            self.get_logger().warn(
                f"★ 上行已启用（enable_uplink=true, control_mode={self._control_mode}）：本节点会向飞控发送"
                f"{' ' + ev_name if self._want_pose else ''}"
                f"{' SET_POSITION_TARGET_LOCAL_NED' if self._want_sp else ''}"
                "，并接受 /flight/command。地面验证请拆桨；视觉位姿会把 EKF2 "
                "位置原点重锚到它上面。")
        else:
            self.get_logger().info(
                "上行未启用（enable_uplink=false）：本节点只读，"
                "/flight/command 一律拒绝、不发任何控制量。")

        self._thread = threading.Thread(target=self._io_loop, daemon=True)
        self._thread.start()

        self.create_timer(1.0 / max(self._status_hz, 1.0), self._publish_status)
        downlink_desc = ("SET_MESSAGE_INTERVAL(511)" if self._use_message_interval
                         else f"点名 {sorted(self._poll_interval)}")
        self.get_logger().info(
            f"px4_node 启动（{'上行已启用' if self._enable_uplink else '只读模式'}）："
            f"{self._dev} @ {self._baud}，{downlink_desc}，状态 {self._status_hz:.0f} Hz")

    # ------------------------------------------------------------------
    # 串口线程
    # ------------------------------------------------------------------

    def _io_loop(self):
        try:
            import serial  # pyserial
        except ImportError:
            self.get_logger().error("缺少 pyserial：sudo apt install python3-serial")
            return

        enc = mc.MavlinkEncoder()
        parser = mc.MavlinkParser()
        # use_message_interval=True 时飞控自己按频率发流，512 点名全部停掉。
        poll_interval = {} if self._use_message_interval else self._poll_interval
        next_due = {mid: 0.0 for mid in poll_interval}
        next_hb = 0.0
        next_interval_check = 0.0
        ser = None
        just_opened = False
        warned = False
        read_errors = 0

        while rclpy.ok():
            # ---- 连接（掉线自动重连）----
            if ser is None:
                try:
                    ser = serial.Serial(self._dev, self._baud, timeout=0.01,
                                        write_timeout=0.2)
                    time.sleep(0.05)
                    with self._lock:
                        self._serial_ok = True
                        # 掉线期间积压的命令可能已经过期，重新连上时直接丢弃
                        self._pending_cmds.clear()
                    self.get_logger().info(f"串口已打开：{self._dev} @ {self._baud}")
                    warned = False
                    just_opened = True
                except Exception as exc:  # noqa: BLE001
                    if not warned:
                        self.get_logger().warn(
                            f"打不开 {self._dev}（{exc}），{self._reconnect_s:.0f} 秒后重试。"
                            f" 常见原因：micro-xrce-agent 还占着它 / 设备名不对 / 不在 dialout 组")
                        warned = True
                    time.sleep(self._reconnect_s)
                    continue

            now = time.monotonic()

            # ---- 发送：心跳 + 定时点名（或打开串口后一次性配置流频率）----
            try:
                if self._heartbeat_interval > 0.0 and now >= next_hb:
                    self._write(ser, enc.heartbeat())
                    next_hb = now + self._heartbeat_interval
                if just_opened:
                    if self._use_message_interval:
                        self._configure_message_intervals(ser, enc)
                        next_interval_check = now + 2.0
                    just_opened = False
                elif self._use_message_interval and now >= next_interval_check:
                    self._check_and_repair_intervals(ser, enc, now)
                    next_interval_check = now + 2.0
                # 先发命令（切模式/解锁/降落），再发本拍设定点
                self._drain_pending_commands(ser, enc)
                for msgid, interval in poll_interval.items():
                    if now >= next_due[msgid]:
                        self._write(ser, enc.request_message(msgid))
                        # 防止一次循环里补发一堆：若落后超过 3 个周期就重新对齐
                        next_due[msgid] = now + interval if next_due[msgid] + 3 * interval < now \
                            else next_due[msgid] + interval
            except Exception as exc:  # noqa: BLE001
                # 写失败才是真掉线
                self.get_logger().warn(f"串口写失败，重连：{exc}")
                try:
                    ser.close()
                except Exception:  # noqa: BLE001
                    pass
                ser = None
                with self._lock:
                    self._serial_ok = False
                    self._pending_cmds.clear()
                time.sleep(self._reconnect_s)
                continue

            # ---- 接收 ----
            # ★ pyserial 在「select 说可读但 read 返回 0 字节」时抛
            # SerialException("device reports readiness to read but returned no data ...")。
            # 这在 CH340 + Linux 上偶发，**不是掉线**；早期版本一见异常就 close/reopen，
            # 结果每秒重连几十次、每次丢帧，状态永远判不新鲜。现在按瞬时错误处理：
            # 少量连续出现只睡一下继续读，连续 25 次以上才认定真掉线。
            try:
                # 有缓冲字节立即全读，无字节只等 1 字节（timeout=10ms），避免
                # `read(4096)` 每次白睡满 10ms 把 TIMESYNC RTT 顶过 PX4 10ms 门限。
                chunk = ser.read(ser.in_waiting or 1)
                read_errors = 0
            except Exception as exc:  # noqa: BLE001
                read_errors += 1
                msg = str(exc)
                transient = ("returned no data" in msg) or ("device disconnected" in msg)
                if transient and read_errors < 25:
                    if read_errors == 1:
                        self.get_logger().debug(f"串口空读（瞬时，忽略）：{exc}")
                    time.sleep(0.004)
                    continue
                self.get_logger().warn(
                    f"串口连续读失败 {read_errors} 次，重连：{exc}")
                try:
                    ser.close()
                except Exception:  # noqa: BLE001
                    pass
                ser = None
                read_errors = 0
                with self._lock:
                    self._serial_ok = False
                    self._pending_cmds.clear()
                time.sleep(0.2)
                continue

            if chunk:
                with self._lock:
                    self._bytes_in += len(chunk)
                for msgid, payload, crc_ok in parser.feed(chunk):
                    if crc_ok is False:
                        continue
                    if msgid == mc.MSG_TIMESYNC:
                        ts = mc.decode_timesync(payload)
                        if ts["tc1"] == 0:
                            try:
                                now_ns = int(self.get_clock().now().nanoseconds)
                                self._write(ser, enc.timesync(now_ns, ts["ts1"]))
                            except Exception:  # noqa: BLE001
                                pass
                        continue
                    self._dispatch(msgid, payload)

            # ---- 上行（只在 enable_uplink 时执行）----
            if self._enable_uplink:
                try:
                    self._uplink_tick(ser, enc, now)
                except Exception as exc:  # noqa: BLE001
                    self.get_logger().warn(f"上行发送失败（已跳过本拍）：{exc}")

        if ser is not None:
            try:
                ser.close()
            except Exception:  # noqa: BLE001
                pass

    def _write(self, ser, data: bytes):
        ser.write(data)
        with self._lock:
            self._bytes_out += len(data)

    def _drain_pending_commands(self, ser, enc):
        """把 ROS 回调排队的命令意图编码成 MAVLink 并在 IO 线程写出。"""
        with self._lock:
            pending, self._pending_cmds = self._pending_cmds, []
        for item in pending:
            kind = item[0]
            if kind == "mode":
                self._write(ser, enc.do_set_mode(int(item[1]), int(item[2])))
            elif kind == "arm":
                self._write(ser, enc.arm_disarm(bool(item[1])))
            else:
                self.get_logger().warn(f"未知待发命令 {item!r}，已丢弃")

    def _configure_message_intervals(self, ser, enc, only_msgids=None):
        """发送 SET_MESSAGE_INTERVAL(511)，让飞控按固定频率推送所需流。

        115200 只有约 11.5 KB/s，必须把 HIGHRES_IMU 关掉；否则 EXTVISION 模式
        默认的 unlimited 高频 IMU 会把线撑爆。TIMESYNC 固定 10 Hz（100000 us），
        周期必须与 PX4 的 `configure_stream_local("TIMESYNC", 10.0f)` 一致或更慢。
        ★ 每条 511 间隔 30 ms，防止 6 条连发打满飞控 4 槽命令队列导致丢包。
        """
        plan = []
        for msgid, interval_s in self._poll_interval.items():
            if interval_s > 0.0:
                if only_msgids is None or msgid in only_msgids:
                    plan.append((msgid, int(round(interval_s * 1_000_000.0))))
        if only_msgids is None or mc.MSG_LOCAL_POSITION_NED in only_msgids:
            plan.append((mc.MSG_TIMESYNC, 100000))      # 10 Hz
            plan.append((mc.MSG_HIGHRES_IMU, -1))       # 关闭，防撑爆 115200

        if not plan:
            return
        for idx, (msgid, interval_us) in enumerate(plan):
            if idx > 0:
                time.sleep(0.03)
            self._write(ser, enc.set_message_interval(msgid, interval_us))
        tag = "补发" if only_msgids is not None else "已配置"
        self.get_logger().info(
            f"SET_MESSAGE_INTERVAL(511) {tag}："
            + ", ".join(
                "{}={}".format(mc.msg_name(mid), "off" if ius < 0 else "{}us".format(ius))
                for mid, ius in plan)
            + ("；已停止 512 高频轮询" if only_msgids is None else ""))

    def _check_and_repair_intervals(self, ser, enc, now: float):
        """若飞控心跳在线但某路 511 流长期未到（冷启动丢包或飞控重启），自动补发。"""
        with self._lock:
            if not self._hb_fresh_locked(now):
                return
            ts_map = {
                mc.MSG_LOCAL_POSITION_NED: self._lpn_t,
                mc.MSG_ATTITUDE: self._att_t,
                mc.MSG_EXTENDED_SYS_STATE: self._ext_t,
                mc.MSG_ESTIMATOR_STATUS: self._est_t,
            }
        missing = set()
        for msgid, interval_s in self._poll_interval.items():
            if interval_s <= 0.0 or msgid not in ts_map:
                continue
            last_t = ts_map[msgid]
            max_age = max(2.0, 4.0 * interval_s)
            if last_t <= 0.0 or (now - last_t) > max_age:
                missing.add(msgid)
        if missing:
            self.get_logger().warning(
                "检测到 511 下行流缺失，自动重配："
                + ", ".join(mc.msg_name(m) for m in sorted(missing)))
            self._configure_message_intervals(ser, enc, only_msgids=missing)

    # ------------------------------------------------------------------
    # 上行发送
    # ------------------------------------------------------------------

    def _uplink_tick(self, ser, enc, now: float):
        """按频率把缓存里的 ROS 数据翻成 MAVLink 发出去。

        三条铁律：
        ① **数据过期就停发**，绝不发旧值、更不发 0 —— 让飞控自己进 failsafe
           比喂它一个错的位姿安全得多。唯一例外是 PREARM 预热期：此时
           `/pid/cmd_vel` 还没发布，按任务单要求发零速度建立 ≥2 Hz 设定点流。
        ② 坐标换算只在这里做一次（`frames` 四法则），上游全是 ROS 的 ENU/FLU。
        ③ **EV `ODOMETRY(331)` 与设定点流完全解耦**：人工接管熔断后只停
           设定点，EV 继续发（板载磁力计已关闭，飞手 Position 稳姿仍依赖它）。
        """
        with self._lock:
            pose, pose_t = self._pose, self._pose_t
            sp, sp_t = self._sp, self._sp_t
            target_pose, target_pose_t = self._target_pose, self._target_pose_t
            lpn, lpn_t = self._lpn, self._lpn_t
            streaming = self._guard.should_send_setpoint()
            allow_prearm_zero = self._guard.allow_prearm_zero
            target_alt = self._target_alt

        # EV ODOMETRY(331) 发送与人工熔断/设定点流完全解耦：
        # 即使 guard 已熔断、streaming=false，只要 EV 数据新鲜就继续保活。
        pose_fresh = (pose is not None
                      and (now - pose_t) <= self._pose_timeout_s)
        ev_enabled = fg.should_send_ev_odometry(
            enable_uplink=self._enable_uplink,
            want_pose=self._want_pose,
            pose_fresh=pose_fresh)
        if ev_enabled and self._vpe_interval > 0.0 and now >= self._next_vpe:
            px, py, pz, qw, qx, qy, qz, usec = pose
            x, y, z = frames.map_position_to_px4((px, py, pz))
            q_px4 = frames.map_attitude_to_px4(
                frames.quaternion_normalized((qw, qx, qy, qz)))
            if self._ev_msg_type == "odometry":
                # ODOMETRY 带 reset_counter/quality，协方差默认 NaN：
                # 飞控侧 EKF2_EV_NOISE_MD=0 时会退回 EKF2_EVP_NOISE 下限。
                self._write(ser, enc.odometry(
                    usec, x, y, z, q=q_px4,
                    reset_counter=self._ev_reset_counter, quality=100))
                self._odom_sent += 1
            else:
                roll, pitch, yaw = frames.quaternion_to_euler(q_px4)
                self._write(ser, enc.vision_position_estimate(
                    usec, x, y, z, roll, pitch, yaw))
                self._vpe_sent += 1
            self._next_vpe = now + self._vpe_interval

        height_valid = bool(lpn is not None
                            and (now - lpn_t) <= self._stale_s)
        current_height_m = float(lpn["height"]) if lpn is not None else fg.NAN

        if self._control_mode == "position":
            pos_plan = fg.plan_position_setpoint(
                streaming=streaming,
                target_pose=target_pose,
                target_pose_age_s=((now - target_pose_t)
                                   if target_pose is not None else None),
                target_pose_timeout_s=self._target_pose_timeout_s,
                zero_when_missing=allow_prearm_zero,
                current_pose=(pose[0], pose[1]) if pose is not None else None,
                current_pose_fresh=pose_fresh,
                target_altitude_m=target_alt,
                current_height_m=current_height_m,
                height_valid=height_valid)
            if (self._want_sp and self._sp_interval > 0.0
                    and pos_plan is not None and now >= self._next_sp):
                xn, ye, zd = frames.map_position_to_px4(
                    (pos_plan.x, pos_plan.y, pos_plan.altitude_m))
                t_ms = int(now * 1000.0) & 0xFFFFFFFF
                hold_yaw_rad = self._hold_yaw_rad
                hold_yaw = math.isfinite(hold_yaw_rad)
                if hold_yaw:
                    type_mask = mc.POSITION_XYZ_YAW_MASK
                    yaw_cmd = frames.map_yaw_to_px4(hold_yaw_rad)
                    self._yaw_hold_sent += 1
                else:
                    type_mask = mc.POSITION_XYZ_YAW_RATE_MASK
                    yaw_cmd = 0.0
                self._write(ser, enc.set_position_target_local_ned(
                    t_ms, x=xn, y=ye, z=zd, yaw=yaw_cmd, yaw_rate=0.0,
                    type_mask=type_mask))
                self._sp_pos_z += 1
                if pos_plan.source == "prearm_hold":
                    self._sp_prearm += 1
                self._next_sp = now + self._sp_interval
            return

        plan = fg.plan_setpoint(
            streaming=streaming,
            cmd_vel=sp,
            cmd_vel_age_s=(now - sp_t) if sp is not None else None,
            cmd_vel_timeout_s=self._cmd_vel_timeout_s,
            zero_when_missing=allow_prearm_zero,
            target_altitude_m=target_alt,
            current_height_m=current_height_m,
            height_valid=height_valid,
            altitude_mode=self._alt_mode)

        if (self._want_sp and self._sp_interval > 0.0
                and plan is not None and now >= self._next_sp):
            vn, ve, vd = frames.map_velocity_to_px4(
                (plan.vx, plan.vy, plan.vz))
            yr = frames.map_yaw_rate_to_px4(plan.yaw_rate)
            t_ms = int(now * 1000.0) & 0xFFFFFFFF

            # hold_yaw_rad 是 ENU 弧度；有限值才锁航向，NaN 时完全保持原行为。
            hold_yaw_rad = self._hold_yaw_rad
            hold_yaw = math.isfinite(hold_yaw_rad)
            yaw_px4 = frames.map_yaw_to_px4(hold_yaw_rad) if hold_yaw else 0.0

            if plan.use_position_z:
                # 高度位置交给飞控定高环；XY 仍是速度。
                # NED 里 z 向下为正 ⇒ 目标高度 1.8 m 要发 -1.8。
                if hold_yaw:
                    # 固定 yaw 角生效、yaw_rate 忽略：mask = 0x09E3
                    type_mask = mc.VELOCITY_XY_POSITION_Z_YAW_MASK
                    yaw_cmd, yaw_rate_cmd = yaw_px4, 0.0
                    self._yaw_hold_sent += 1
                else:
                    # 偏航角速度由我们给，偏航角忽略：mask = 0x05E3
                    type_mask = mc.VELOCITY_XY_POSITION_Z_MASK
                    yaw_cmd, yaw_rate_cmd = 0.0, yr
                self._write(ser, enc.set_position_target_local_ned(
                    t_ms, z=-plan.altitude_m, vx=vn, vy=ve, vz=0.0,
                    yaw=yaw_cmd, yaw_rate=yaw_rate_cmd,
                    type_mask=type_mask))
                self._sp_pos_z += 1
            else:
                if (self._alt_mode == "position_z"
                        and not self._warned_no_altitude):
                    self.get_logger().warning(
                        "altitude_mode=position_z 但既没有有限目标高度、"
                        "也没有新鲜当前高度，暂时按纯速度模式发（不会升降）")
                    self._warned_no_altitude = True
                # 只控速度：位置/加速度全部忽略。
                # ★ 必须用命名好的组合常量，不要手写位或 —— 曾经手写成
                #   1<<0|1<<2|1<<3|1<<4 = 29，真实含义是 X/Z 位置 + VX/VY 速度被忽略，
                #   等于「不理会前后左右指令，却把 Y 位置拉到 0」。见 mavlink_codec 注释。
                if hold_yaw:
                    # 固定 yaw 角生效、yaw_rate 忽略：mask = 0x09C7
                    type_mask = mc.VELOCITY_YAW_MASK
                    yaw_cmd, yaw_rate_cmd = yaw_px4, 0.0
                    self._yaw_hold_sent += 1
                else:
                    # 只控速度与偏航角速度：mask = 0x05C7
                    type_mask = mc.VELOCITY_YAW_RATE_MASK
                    yaw_cmd, yaw_rate_cmd = 0.0, yr
                self._write(ser, enc.set_position_target_local_ned(
                    t_ms, vx=vn, vy=ve, vz=vd,
                    yaw=yaw_cmd, yaw_rate=yaw_rate_cmd,
                    type_mask=type_mask))
                self._sp_sent += 1
            if plan.source == "prearm_zero":
                self._sp_prearm += 1
            self._next_sp = now + self._sp_interval

    def _dispatch(self, msgid: int, payload: bytes):
        now = time.monotonic()
        with self._lock:
            if msgid == mc.MSG_HEARTBEAT:
                hb = mc.decode_heartbeat(payload)
                self._hb = hb
                self._hb_t = now
                event = self._guard.observe_flight_state(
                    in_offboard=(hb["main_mode"] == 6),
                    main_mode=hb["main_mode"], armed=hb["armed"])
                if event.latched:
                    # 熔断瞬间把还没写出的反抢命令一并丢掉
                    self._pending_cmds.clear()
                    self.get_logger().error(
                        "★ 人工接管：进入过 Offboard 后飞控自行脱离"
                        f"（main_mode={hb['main_mode']} {hb['mode_name']}），"
                        "永久熔断：停止 SET_POSITION_TARGET_LOCAL_NED、"
                        "拒绝 SET_OFFBOARD/ARM；EV ODOMETRY(331) 继续发送。")
            elif msgid == mc.MSG_LOCAL_POSITION_NED:
                self._lpn = mc.decode_local_position_ned(payload)
                self._lpn_t = now
            elif msgid == mc.MSG_ATTITUDE:
                self._att = mc.decode_attitude(payload)
                self._att_t = now
            elif msgid == mc.MSG_EXTENDED_SYS_STATE:
                self._ext = mc.decode_extended_sys_state(payload)
                self._ext_t = now
            elif msgid == mc.MSG_ESTIMATOR_STATUS:
                self._est = mc.decode_estimator_status(payload)
                self._est_t = now
            elif msgid == mc.MSG_COMMAND_ACK:
                ack = mc.decode_command_ack(payload)
                self._acks += 1
                # 512 是例行点名，25 Hz 位置 + 10 Hz 姿态会刷屏；只记录
                # 真正的控制命令回执，供 FlightStatus.last_ack_* 使用。
                if fg.should_record_ack(ack["command"]):
                    self._last_ack_cmd = ack["command"]
                    self._last_ack_result = ack["result"]
                routine = (ack["command"] == 512 and ack["result"] == 0)
                if self._verbose and not routine:
                    self.get_logger().info(
                        f"ACK cmd={ack['command']} {ack['result_name']}")
            elif msgid == mc.MSG_STATUSTEXT:
                txt = mc.decode_statustext(payload)
                if txt["text"]:
                    self._texts.append(txt["text"])
                    del self._texts[:-5]
                    self.get_logger().warn(f"[飞控] {txt['text']}")

    # ------------------------------------------------------------------
    # 上行：ROS 回调（只缓存，不发串口 —— 串口只在 _io_loop 里写）
    # ------------------------------------------------------------------

    def _on_pose(self, msg):
        q = msg.pose.orientation
        # ★ 用扫描/定位时刻，而不是发布时刻。MAV_2_MODE=8 的 TIMESYNC 会把这个
        #   epoch 微秒换算成飞控时基，EKF 才能正确扣除视觉链路延迟。
        stamp = msg.header.stamp
        usec = int(stamp.sec) * 1_000_000 + int(stamp.nanosec) // 1000
        if usec <= 0:
            usec = int(self.get_clock().now().nanoseconds // 1000)
        with self._lock:
            self._pose = (float(msg.pose.position.x), float(msg.pose.position.y),
                          float(msg.pose.position.z),
                          float(q.w), float(q.x), float(q.y), float(q.z),
                          usec)
            self._pose_t = time.monotonic()

    def _on_cmd_vel(self, msg):
        t = msg.twist
        with self._lock:
            self._sp = (float(t.linear.x), float(t.linear.y), float(t.linear.z),
                        float(t.angular.z))
            self._sp_t = time.monotonic()
            # 已经有真实速度指令，不再需要 PREARM 零速度兜底
            if self._control_mode == "velocity":
                self._guard.note_cmd_vel()

    def _on_target_pose(self, msg):
        p = msg.pose.position
        with self._lock:
            self._target_pose = (float(p.x), float(p.y))
            self._target_pose_t = time.monotonic()
            if self._control_mode == "position":
                self._guard.note_cmd_vel()

    def _on_flight_command(self, msg):
        """`/flight/command`：只做门控与排队，不直接写串口。

        ★ 所有门控在 `flight_guard` 里，且必须在同一把锁下读取最新飞控状态，
        避免“看到旧状态放行”的竞态。
        """
        command = int(msg.command)
        if not self._enable_uplink:
            self.get_logger().warning(
                f"收到 /flight/command {fg.COMMAND_NAMES.get(command, command)}，"
                "但 enable_uplink=false：拒绝下发串口（安全底线）")
            return

        now = time.monotonic()
        with self._lock:
            hb = self._hb
            ext = self._ext
            communication_ok = self._communication_ok_locked(now)
            ev_healthy = self._ev_healthy_locked(now)
            armed = bool(hb and hb["armed"])
            landed = bool(ext and ext["landed"])
            airborne = bool(ext and ext["airborne"])
            decision = self._guard.handle_command(
                command,
                communication_ok=communication_ok,
                ev_healthy=ev_healthy,
                armed=armed,
                landed=landed,
                airborne=airborne,
                target_altitude_m=float(msg.target_altitude_m))
            if decision.target_altitude_m is not None:
                self._target_alt = decision.target_altitude_m
            if decision.accepted:
                if decision.action == fg.ACTION_DO_SET_MODE:
                    self._pending_cmds.append(
                        ("mode", decision.main_mode, decision.sub_mode))
                elif decision.action == fg.ACTION_ARM_DISARM:
                    self._pending_cmds.append(("arm", decision.arm))
            latched = self._guard.manual_override_latched
            streaming = self._guard.streaming

        name = fg.COMMAND_NAMES.get(command, f"CMD_{command}")
        seq = int(msg.seq)
        if not decision.accepted:
            self.get_logger().warning(
                f"/flight/command {name} seq={seq} 被拒绝：{decision.reason}")
            return
        extra = f"，目标高度={decision.target_altitude_m:.2f} m" \
            if decision.target_altitude_m is not None else ""
        self.get_logger().info(
            f"/flight/command {name} seq={seq} 已接受：{decision.reason}"
            f"{extra}（streaming={streaming}, latched={latched}）")

    # ------------------------------------------------------------------
    # 状态判定（调用方必须持有 self._lock）
    # ------------------------------------------------------------------

    def _hb_fresh_locked(self, now: float) -> bool:
        # ★ 心跳是 2 Hz 点名的，周期 500 ms，若还用 500 ms 判新鲜会长期在边界
        #   抖动（正好差几毫秒就判死）。给它 3 个周期的宽限。
        hb_tol = max(self._stale_s, 3.0 * self._heartbeat_interval) \
            if self._heartbeat_interval > 0 else self._stale_s
        hb_age = (now - self._hb_t) if self._hb_t else float("inf")
        return hb_age < hb_tol

    def _communication_ok_locked(self, now: float) -> bool:
        lpn_age = (now - self._lpn_t) if self._lpn_t else float("inf")
        return bool(self._serial_ok and self._hb_fresh_locked(now)
                    and lpn_age < self._stale_s)

    def _ev_healthy_locked(self, now: float) -> bool:
        estimator_age = (now - self._est_t) if self._est_t else float("inf")
        pose_age = (now - self._pose_t) if self._pose_t else None
        return fg.evaluate_ev_health(
            self._est, estimator_age, self._stale_s,
            pose_age_s=pose_age, pose_timeout_s=self._pose_timeout_s,
            require_pose=bool(self._enable_uplink and self._want_pose))

    # ------------------------------------------------------------------
    # 发布
    # ------------------------------------------------------------------

    def _publish_status(self):
        now = time.monotonic()
        with self._lock:
            hb = self._hb
            ext = self._ext
            lpn = self._lpn
            lpn_age = (now - self._lpn_t) if self._lpn_t else 1e9
            est = self._est
            est_age = (now - self._est_t) if self._est_t else 1e9
            hb_fresh = self._hb_fresh_locked(now)
            communication_ok = self._communication_ok_locked(now)
            ev_healthy = self._ev_healthy_locked(now)
            manual_override = self._guard.manual_override_latched
            last_ack_cmd = self._last_ack_cmd
            last_ack_result = self._last_ack_result

        msg = FlightStatus()
        msg.header = Header()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "px4"

        msg.communication_ok = bool(communication_ok)
        msg.ev_healthy = bool(ev_healthy)
        msg.manual_override_latched = bool(manual_override)
        msg.last_ack_cmd = int(last_ack_cmd)
        msg.last_ack_result = int(last_ack_result)

        if hb is not None:
            msg.armed = bool(hb["armed"])
            msg.in_offboard = bool(hb_fresh and hb["main_mode"] == 6)
            msg.main_mode = int(hb["main_mode"])
            msg.sub_mode = int(hb["sub_mode"])
            msg.mode_name = str(hb["mode_name"])
            msg.failsafe = hb["system_status"] in (5, 6, 8)   # CRITICAL/EMERGENCY/TERMINATION
        else:
            msg.armed = False
            msg.in_offboard = False
            msg.main_mode = 0
            msg.sub_mode = 0
            msg.mode_name = ""
            msg.failsafe = True

        if ext is not None:
            msg.landed = bool(ext["landed"])
            msg.airborne = bool(ext["airborne"])
        else:
            msg.landed = False
            msg.airborne = False

        if est is not None and est_age < self._stale_s:
            msg.pos_horiz_accuracy = float(est.get("pos_horiz_accuracy", 0.0))
        else:
            msg.pos_horiz_accuracy = 0.0

        if lpn is not None:
            msg.current_height = float(lpn["height"])
            msg.vertical_velocity = float(lpn["up_velocity"])
            msg.height_valid = bool(lpn_age < self._stale_s)
            msg.height_age_ms = int(min(lpn_age, 60.0) * 1000.0)
        else:
            msg.current_height = 0.0
            msg.vertical_velocity = 0.0
            msg.height_valid = False
            msg.height_age_ms = 60000

        self._status_pub.publish(msg)

    # ------------------------------------------------------------------

    def _on_param_update(self, params):
        """`ros2 param set ... target_altitude_m 1.8` 之后立刻生效。

        串口线程按 10 Hz 读 `self._target_alt`，所以这里只做「搬运」，
        不在这里做任何飞行逻辑判断。
        """
        from rcl_interfaces.msg import SetParametersResult

        for prm in params:
            if prm.name == "target_altitude_m":
                self._target_alt = float(prm.value)
                self.get_logger().info(f"目标高度改为 {self._target_alt:.2f} m")
            elif prm.name == "altitude_mode":
                mode = str(prm.value).strip().lower()
                if mode not in ("off", "position_z"):
                    return SetParametersResult(
                        successful=False,
                        reason="altitude_mode 只接受 'off' 或 'position_z'")
                self._alt_mode = mode
                self.get_logger().info(f"垂直通道模式改为 {mode}")
            elif prm.name == "hold_yaw_rad":
                val = float(prm.value)
                if math.isinf(val):
                    return SetParametersResult(
                        successful=False, reason="hold_yaw_rad 只能是有限值或 NaN")
                self._hold_yaw_rad = val
                self.get_logger().info(
                    "固定航向 " + ("已关闭（NaN）" if math.isnan(val)
                                 else f"改为 {val:.4f} rad(ENU)"))
            elif prm.name == "ev_msg_type":
                val = str(prm.value).strip().lower()
                if val not in ("odometry", "vpe"):
                    return SetParametersResult(
                        successful=False, reason="ev_msg_type 只接受 'odometry' 或 'vpe'")
                self._ev_msg_type = val
                self.get_logger().info(f"EV 消息类型改为 {val}")
            elif prm.name == "use_message_interval":
                # 需要在串口重连时重新发 SET_MESSAGE_INTERVAL；运行中改会让流断掉。
                return SetParametersResult(
                    successful=False,
                    reason="use_message_interval 只能在启动时设置（需重启节点）")
        return SetParametersResult(successful=True)

    def snapshot(self) -> dict:
        """给调试/日志用的一份快照（不含锁外引用）。"""
        now = time.monotonic()
        with self._lock:
            return {
                "serial_ok": self._serial_ok,
                "bytes_in": self._bytes_in,
                "bytes_out": self._bytes_out,
                "acks": self._acks,
                "heartbeat_age_s": (now - self._hb_t) if self._hb_t else None,
                "lpn_age_s": (now - self._lpn_t) if self._lpn_t else None,
                "hb": dict(self._hb) if self._hb else None,
                "lpn": dict(self._lpn) if self._lpn else None,
                "altitude_mode": self._alt_mode,
                "ev_msg_type": self._ev_msg_type,
                "hold_yaw_rad": self._hold_yaw_rad,
                "vpe_sent": self._vpe_sent,
                "odom_sent": self._odom_sent,
                "sp_sent": self._sp_sent,
                "sp_pos_z": self._sp_pos_z,
                "sp_prearm": self._sp_prearm,
                "yaw_hold_sent": self._yaw_hold_sent,
                "streaming": self._guard.streaming,
                "manual_override_latched": self._guard.manual_override_latched,
                "active_exit": self._guard.active_exit,
                "pending_cmds": len(self._pending_cmds),
                "last_ack_cmd": self._last_ack_cmd,
                "last_ack_result": self._last_ack_result,
            }


def _acquire_single_instance_lock(dev: str):
    """同一个串口只允许一个 px4_node 打开。

    ★ 为什么必须做这个：现场踩过两次同类事故（v3.0.0 时两个 MicroXRCEAgent、
    v3.1.0 时两个 px4_node）。两个进程同时读同一个 tty，字节流被劈成两半、
    写方向又互相交错，现象是「串口能打开、ACK 偶尔能收到、但状态永远不新鲜」，
    极难从日志看出根因。用 flock 在进程启动时就把它挡掉。

    返回 (fd, path)；fd 为 None 表示拿不到锁（已在别处运行）。
    """
    try:
        import fcntl
    except ImportError:
        return None, None            # 非 Linux，跳过（Windows 侧只跑单元测试）

    slug = dev.strip("/").replace("/", "_") or "default"
    path = f"/tmp/px4_offboard_{slug}.lock"
    fd = os.open(path, os.O_CREAT | os.O_RDWR, 0o644)
    try:
        fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except OSError:
        os.close(fd)
        return None, path
    os.truncate(fd, 0)
    os.write(fd, str(os.getpid()).encode())
    return fd, path


def _peek_serial_device(argv, default="/dev/flight_controller"):
    """从命令行里猜出本进程将要打开哪个串口 —— 只为给单实例锁起个对的名字。

    ★ 为什么不能只看 `--dev`：真正决定打开哪个口的是 ROS 参数 `serial_device`，
    `--dev` 只是本节点早期留下的旧式写法。如果一个人用 `-p serial_device:=/dev/ttyUSB0`
    启动、另一个人用 `--dev /dev/ttyUSB0`，旧实现会给它们算出**两个不同的锁名**，
    于是双开照旧发生。这里按 rclpy 的优先级（ROS 参数 > `--dev` > 默认）统一。
    """
    dev = default
    saw_ros_args = False
    for i, a in enumerate(argv):
        if a == "--ros-args":
            saw_ros_args = True
            continue
        if a in ("-p", "--param") and i + 1 < len(argv):
            name, sep, val = argv[i + 1].partition(":=")
            if sep and name.strip() == "serial_device" and val.strip():
                dev = val.strip()
            continue
        if a.startswith("--param="):
            name, sep, val = a[len("--param="):].partition(":=")
            if sep and name.strip() == "serial_device" and val.strip():
                dev = val.strip()
            continue
        if not saw_ros_args and a in ("--dev", "-d") and i + 1 < len(argv):
            dev = argv[i + 1]
    return dev


def main(args=None):
    rclpy.init(args=args)

    # ★ 顺序很关键：**先拿锁，再建节点**。建节点就会打开串口并起线程，
    # 所以「拿不到锁」必须在构造之前返回 —— 曾经的写法是先 `Px4Node()` 再判锁，
    # 抢锁失败的那个进程仍然会短暂占用串口，双开只被缩小而没有消除。
    dev = _peek_serial_device(sys.argv)
    lock_fd, lock_path = _acquire_single_instance_lock(dev)
    if lock_path is not None and lock_fd is None:
        print(f"[px4_node] 致命：已有一个 px4_node 在占用 {dev}（锁文件 {lock_path}）。",
              file=sys.stderr)
        print("[px4_node] 两个进程同时读同一串口会让字节流劈半、现象极难排查 —— 本进程退出。",
              file=sys.stderr)
        print("[px4_node] 清理：pkill -x px4_node（不要用 pkill -f，它会杀掉自己那条 shell）",
              file=sys.stderr)
        rclpy.try_shutdown()
        return

    node = Px4Node()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
        if lock_fd is not None:
            try:
                os.close(lock_fd)
            except Exception:  # noqa: BLE001
                pass


if __name__ == "__main__":
    main()
