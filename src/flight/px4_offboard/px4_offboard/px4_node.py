# -*- coding: utf-8 -*-
"""px4_node.py —— 树莓派 ↔ PX4 的 MAVLink 桥（第一阶段：只读）。

这一版**只做下行**：定时点名拉几条约定的消息，把它们整理成
`/flight/status`（`uav_interfaces/msg/FlightStatus`）发布出去。
**不发任何控制量**，所以可以放心在飞机通电、装桨的状态下跑。

为什么用 MAVLink 而不是 uXRCE-DDS
--------------------------------
实测（v3.0.0 那套 DDS 方案）飞控固定向外灌 27 条话题、约 35 KB/s，
而 CH340 这条线在 115200 只有 11.5 KB/s、460800 直接 0 数据 —— 线路被撑爆。
MAVLink 只发几条基础消息，其余按需点名，实测 **6.5 KB/s 就拿到 25 Hz 位置**。

★ MAVLink 没有 `OffboardControlMode`
------------------------------------
DDS 路线上要另发 `OffboardControlMode` 当心跳。MAVLink 路线上**设定点流本身就是心跳**：
`SET_POSITION_TARGET_LOCAL_NED` 以 ≥2 Hz 持续发，PX4 才认为外部控制在线；
停发超过 `COM_OF_LOSS_T`（默认 1 s）就退出 offboard。第二阶段写上行时记住这点。

线程模型
--------
rclpy 的默认定时器不适合「阻塞读串口」，所以串口读写放在一个独立线程里，
共享状态用锁保护；ROS 侧只用定时器发 `/flight/status`。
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
from uav_interfaces.msg import FlightStatus

from . import mavlink_codec as mc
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
        self.declare_parameter("pose_timeout_ms", 300.0)
        self.declare_parameter("cmd_vel_timeout_ms", 300.0)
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
        self._vpe_sent = 0
        self._odom_sent = 0
        self._ev_reset_counter = 0
        self._sp_sent = 0
        self._sp_pos_z = 0
        self._yaw_hold_sent = 0
        self._next_vpe = 0.0
        self._next_sp = 0.0

        # ---------------- ROS 接口 ----------------
        self._status_pub = self.create_publisher(FlightStatus, "/flight/status", 10)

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
            ev_name = "ODOMETRY(331)" if self._ev_msg_type == "odometry" \
                else "VISION_POSITION_ESTIMATE(102)"
            self.get_logger().warn(
                "★ 上行已启用（enable_uplink=true）：本节点会向飞控发送"
                f"{' ' + ev_name if self._want_pose else ''}"
                f"{' SET_POSITION_TARGET_LOCAL_NED' if self._want_sp else ''}"
                "。地面验证请拆桨；视觉位姿会把 EKF2 位置原点重锚到它上面。")
        else:
            self.get_logger().info(
                "上行未启用（enable_uplink=false）：本节点只读，不发任何控制量。")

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
                    just_opened = False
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

    def _configure_message_intervals(self, ser, enc):
        """串口打开后发一次 SET_MESSAGE_INTERVAL(511)，让飞控自己按频率发流。

        115200 只有约 11.5 KB/s，必须把 HIGHRES_IMU 关掉；否则 EXTVISION 模式
        默认的 unlimited 高频 IMU 会把线撑爆。TIMESYNC 固定 10 Hz（100000 us），
        周期必须与 PX4 的 `configure_stream_local("TIMESYNC", 10.0f)` 一致或更慢。
        """
        plan = []
        for msgid, interval_s in self._poll_interval.items():
            if interval_s > 0.0:
                plan.append((msgid, int(round(interval_s * 1_000_000.0))))
        plan.append((mc.MSG_TIMESYNC, 100000))      # 10 Hz
        plan.append((mc.MSG_HIGHRES_IMU, -1))       # 关闭，防撑爆 115200

        for msgid, interval_us in plan:
            self._write(ser, enc.set_message_interval(msgid, interval_us))
        self.get_logger().info(
            "SET_MESSAGE_INTERVAL(511) 已配置："
            + ", ".join(
                "{}={}".format(mc.msg_name(mid), "off" if ius < 0 else "{}us".format(ius))
                for mid, ius in plan)
            + "；已停止 512 高频轮询")

    # ------------------------------------------------------------------
    # 上行发送
    # ------------------------------------------------------------------

    def _uplink_tick(self, ser, enc, now: float):
        """按频率把缓存里的 ROS 数据翻成 MAVLink 发出去。

        两条铁律：
        ① **数据过期就停发**，绝不发旧值、更不发 0 —— 让飞控自己进 failsafe
           比喂它一个错的位姿安全得多。
        ② 坐标换算只在这里做一次（`frames` 四法则），上游全是 ROS 的 ENU/FLU。
        """
        with self._lock:
            pose, pose_t = self._pose, self._pose_t
            sp, sp_t = self._sp, self._sp_t

        if self._want_pose and self._vpe_interval > 0.0 and pose is not None:
            if (now - pose_t) <= self._pose_timeout_s and now >= self._next_vpe:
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

        if self._want_sp and self._sp_interval > 0.0 and sp is not None:
            if (now - sp_t) <= self._cmd_vel_timeout_s and now >= self._next_sp:
                vx, vy, vz, yaw_rate = sp
                vn, ve, vd = frames.map_velocity_to_px4((vx, vy, vz))
                yr = frames.map_yaw_rate_to_px4(yaw_rate)
                t_ms = int(now * 1000.0) & 0xFFFFFFFF

                # 目标高度由参数回调写、这里只读（`ros2 param set` 立刻生效）
                alt = self._target_alt
                use_position_z = (self._alt_mode == "position_z") and not math.isnan(alt)

                # hold_yaw_rad 是 ENU 弧度；有限值才锁航向，NaN 时完全保持原行为。
                hold_yaw_rad = self._hold_yaw_rad
                hold_yaw = math.isfinite(hold_yaw_rad)
                yaw_px4 = frames.map_yaw_to_px4(hold_yaw_rad) if hold_yaw else 0.0

                if use_position_z:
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
                        t_ms, z=-alt, vx=vn, vy=ve, vz=0.0,
                        yaw=yaw_cmd, yaw_rate=yaw_rate_cmd, type_mask=type_mask))
                    self._sp_pos_z += 1
                else:
                    if self._alt_mode == "position_z" and not self._warned_no_altitude:
                        self.get_logger().warning(
                            "altitude_mode=position_z 但 target_altitude_m 还是 NaN，"
                            "暂时按纯速度模式发（不会升降）")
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
                        yaw=yaw_cmd, yaw_rate=yaw_rate_cmd, type_mask=type_mask))
                    self._sp_sent += 1
                self._next_sp = now + self._sp_interval

    def _dispatch(self, msgid: int, payload: bytes):
        now = time.monotonic()
        with self._lock:
            if msgid == mc.MSG_HEARTBEAT:
                self._hb = mc.decode_heartbeat(payload)
                self._hb_t = now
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
                # ★ 每次点名（REQUEST_MESSAGE=512）飞控都会回一条 ACK，
                # 25 Hz 位置 + 10 Hz 姿态就是每秒 40+ 条，全打出来会把日志淹掉。
                # 规则：512 的 ACCEPTED 不打；其它命令与非 ACCEPTED 一律打。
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

    # ------------------------------------------------------------------
    # 发布
    # ------------------------------------------------------------------

    def _publish_status(self):
        now = time.monotonic()
        with self._lock:
            hb, hb_age = self._hb, now - self._hb_t if self._hb_t else 1e9
            lpn, lpn_age = self._lpn, now - self._lpn_t if self._lpn_t else 1e9
            ext = self._ext
            serial_ok = self._serial_ok

        msg = FlightStatus()
        msg.header = Header()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "px4"

        # ★ 心跳是 2 Hz 点名的，周期 500 ms，若还用 500 ms 判新鲜会长期在边界抖动
        #   （正好差几毫秒就判死）。给它 3 个周期的宽限。
        hb_tol = max(self._stale_s, 3.0 * self._heartbeat_interval) \
            if self._heartbeat_interval > 0 else self._stale_s
        hb_fresh = hb_age < hb_tol
        lpn_fresh = lpn_age < self._stale_s
        msg.communication_ok = bool(serial_ok and hb_fresh and lpn_fresh)

        if hb is not None:
            msg.armed = hb["armed"]
            msg.current_mode = hb["main_mode"]
            msg.failsafe = hb["system_status"] in (5, 6, 8)   # CRITICAL/EMERGENCY/TERMINATION
        else:
            msg.armed = False
            msg.current_mode = 0
            msg.failsafe = True

        if ext is not None:
            msg.landed = ext["landed"]
            msg.airborne = ext["airborne"]
        else:
            msg.landed = False
            msg.airborne = False

        if lpn is not None:
            msg.current_height = float(lpn["height"])
            msg.vertical_velocity = float(lpn["up_velocity"])
            msg.height_valid = lpn_fresh
            msg.height_age_ms = int(min(lpn_age, 60.0) * 1000.0)
        else:
            msg.height_valid = False
            msg.height_age_ms = 60000

        # 本项目还没有「飞控回执」这一套，先按最保守的值填
        msg.protocol_version = FlightStatus.PROTOCOL_V2
        msg.action_result = FlightStatus.ACTION_NONE
        msg.action_accepted = False
        msg.action_completed = False
        msg.land_accepted = False
        msg.land_completed = False
        msg.height_reached = False
        msg.error_code = 0
        msg.active_session_id = 0
        msg.active_action_id = 0
        msg.command_age_ms = 0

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
                "yaw_hold_sent": self._yaw_hold_sent,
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
