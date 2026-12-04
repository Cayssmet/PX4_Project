# px4_offboard —— 树莓派 ↔ PX4 的 MAVLink 桥（v4 / T-003）

这个包负责树莓派与 PX4 1.17 之间唯一的 MAVLink 通道：**下行遥测** +
**上行 EV 位姿/设定点** + **`/flight/command` 自动控制**。不含任何 uXRCE-DDS
代码（那条路线在 v3.0.0 因 115200 带宽被撑爆而放弃）。

## 1. 模块

| 模块 | 依赖 | 作用 |
|---|---|---|
| `mavlink_codec.py` | 标准库 | MAVLink v1/v2 组帧/解析、`DO_SET_MODE(176)`、`COMPONENT_ARM_DISARM(400)`、`ODOMETRY(331)` |
| `frames.py` | 标准库 | ENU/FLU ↔ NED/FRD 唯一换算处 |
| `flight_guard.py` | 标准库 | 安全门控、PREARM 预热设定点、人工接管永久熔断（**无 rclpy**） |
| `px4_node.py` | rclpy + pyserial | 串口线程、ROS 话题、状态发布、命令排队 |

`mavlink_codec` / `frames` / `flight_guard` 都不 import ROS，可在任意机器上
直接跑单测；坐标换算与门控是最容易炸机的两处，必须脱离现场可验证。

## 2. 话题

| 方向 | 话题 | 类型 |
|---|---|---|
| 发布 | `/flight/status` | `uav_interfaces/msg/FlightStatus` |
| 订阅 | `/flight/command` | `uav_interfaces/msg/FlightCommand` |
| 订阅（仅 `enable_uplink=true`） | `/map/current_pose` | `geometry_msgs/msg/PoseStamped` |
| 订阅（仅 `enable_uplink=true`） | `/pid/cmd_vel` | `geometry_msgs/msg/TwistStamped` |

## 3. 命令与安全门控

`FlightCommand.command`：

| 命令 | 允许条件 | 动作 |
|---|---|---|
| `CMD_PREARM_STREAM` | `enable_uplink=true`、未熔断 | 开始推设定点；`/pid/cmd_vel` 未发布时用零速度 `(0,0,0,0)` 预热；有限 `target_altitude_m` 同步更新目标高度 |
| `CMD_SET_OFFBOARD` | `communication_ok && !latched && 正在推设定点` | `DO_SET_MODE(6, 0)` |
| `CMD_ARM` | `communication_ok && ev_healthy && !latched` | `ARM_DISARM(True)` |
| `CMD_LAND` | `enable_uplink=true` | `DO_SET_MODE(4, 6)`（AUTO_LAND），标记本节点主动退出 |
| `CMD_DISARM` | `landed && !airborne` | `ARM_DISARM(False)` |
| `CMD_STOP_STREAM` | 始终 | 停发 `SET_POSITION_TARGET_LOCAL_NED`，**EV `ODOMETRY(331)` 继续** |
| `CMD_RESET_OVERRIDE` | `!armed` | 清除人工熔断（必须重新 PREARM，不能直接反抢） |

- **`enable_uplink` 默认 `false`**：收到任何命令都只告警、拒绝下发串口。
- **`arm_disarm()` 只接受 bool，param2 恒 0**：代码层面禁止 `21196` 空中强上锁。
- 命令回调只入队；串口写全部在 IO 线程完成，避免多线程交错写。

## 4. 人工接管永久熔断（最高优先级）

一旦 `in_offboard=True`，随后飞控心跳出现 `main_mode != 6`，且不是本节点主动
`CMD_LAND` / `CMD_STOP_STREAM` / `CMD_DISARM`：

1. 立即置 `manual_override_latched=true`，停发所有设定点并清空待发命令；
2. 永久拒绝 `CMD_SET_OFFBOARD` / `CMD_ARM` / `CMD_PREARM_STREAM`，绝不反抢；
3. **EV `ODOMETRY(331)` 照常发送**（板载磁力计已关闭，飞手切 Position 仍需要 EV）；
4. 只有落地 `disarm` 后 `CMD_RESET_OVERRIDE` 才能复位。

`FlightStatus.manual_override_latched` 会随 `/flight/status` 上报，任务状态机
必须据此进入 `ABORTED`。

## 5. 关键参数（`config/px4_offboard.yaml`）

| 参数 | 默认 | 说明 |
|---|---|---|
| `enable_uplink` | `false` | 总安全闸；改 true 才会发 EV/设定点/命令 |
| `command_topic` | `/flight/command` | 自动控制入口 |
| `ev_msg_type` | `odometry` | 推荐 `ODOMETRY(331)`；`vpe` 仅兼容旧链路 |
| `use_message_interval` | `false` | true 时发 `SET_MESSAGE_INTERVAL(511)`，停 512 轮询 |
| `altitude_mode` | `position_z` | XY 速度 + Z 位置（mask `0x09E3`）+ 固定 yaw |
| `target_altitude_m` | `NaN` | 初始目标高度；NaN 时 PREARM 用当前高度 |
| `hold_yaw_rad` | `NaN` | 有限值锁固定航向，NaN 保持 yaw_rate 行为 |
| `setpoint_hz` | `10.0` | 必须 ≥2 Hz，否则 PX4 `COM_OF_LOSS_T` 会退出 Offboard |

## 6. 自检

不需要 ROS：

```bash
python3 test/test_mavlink_codec.py        # 含 pymavlink 逐字节对照
python3 test/test_frames.py               # 坐标/姿态不变式
python3 test/test_flight_control_logic.py # 门控/熔断/EV 保活/预热
```

装了 pytest 也可以 `colcon test --packages-select px4_offboard`。

## 7. 运行

```bash
sudo systemctl stop micro-xrce-agent         # 串口只能有一个读者
ros2 launch px4_offboard px4_offboard.launch.py
ros2 topic echo /flight/status
```

**地面测试一律拆桨**。开 `enable_uplink=true` 前先确认 `cs_ev_pos/cs_ev_yaw`
为 true、`eph` 正常；EV 位姿会把 EKF2 位置原点重锚到它上面。
