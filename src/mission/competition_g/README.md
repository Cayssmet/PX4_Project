# competition_g v0.3.0 —— G 题任务层

> **v0.3.0 新增 G 题基本部分（选项 1）自主巡逻 `basic_mission_node`**：
> 车端 `mission_id=1` 或 `/mission/start=true` 一键启动 → 起飞 1.8 m →
> 5 行蛇形覆盖 4.8 m × 4.0 m 巡防区（10 个航点，27.2 m）→ 返航
> H(0.35, 0.35) m 稳停 2 s → 降落 → 落地安全确认后上锁；同时按 1 Hz 发布
> `/field/current_pose` 供 `pos_link` 上报小车。一键启动：
>
> ```bash
> ros2 launch competition_g basic_mission.launch.py enable_uplink:=true
> ```
>
> 参数见 `config/basic_mission.yaml`，单测见 `test/test_basic_mission_logic.py`。
> 原有 `offboard_test_node`（hover / line / box）完整保留，互不影响。

本包同时交付 **`offboard_test_node`**：按渐进式步骤自动完成
`起飞 → 悬停/航点 → 降落 → 上锁`，用于在正式任务层（选项 1/2/5）之前
先验证整条链路：

```text
lslidar -> cartographer -> map_coordinate_node -> position_pid_controller
        -> px4_offboard(MAVLink) -> PX4
```

任务层只发 `/flight/command` 与 `/pid/target_pose`，不直接产生控制量；
水平速度由 `position_pid_controller` 闭环，高度走 `altitude_mode=position_z`，
航向由 `hold_yaw_rad` 全程锁死。

## 三种验证模式

| 模式 | 轨迹 | 用途 |
|---|---|---|
| `hover`（CarCommand 3） | 原点起飞 1.2 m → 悬停 10 s → 降落 | 验证起飞、定高、降落链路 |
| `line` | 原点稳停 3 s → 前进 0.6 m → 原点 | 验证水平 PID 与航点切换 |
| `box`（CarCommand 4） | 原点 → (0.8,0) → (0.8,0.8) → (0,0.8) → 原点 | 验证双向水平跟踪 |

所有航点都是**相对启动瞬间锁存的起飞点**偏移。

## 安全设计

1. **启动硬门控**：仅当
   `communication_ok && ev_healthy && height_valid && landed && !armed &&
   !manual_override_latched && pose_valid` 全真才允许启动；否则打印缺失项并拒绝。
2. **PREARM 只发一次** `CMD_PREARM_STREAM(target_altitude_m=takeoff_alt_m)`，
   避免反复重置 `px4_offboard` 的接管观察沿。
3. **启动序列**：PREARM 1.5 s → `CMD_SET_OFFBOARD` → 等 `in_offboard`（5 s）
   → `CMD_ARM` → 等 `armed`（5 s）→ 爬升到 `takeoff_alt_m ± 0.15 m` 并稳定
   1 s → 航点。
4. **人工接管永久熔断**：PREARM 之后的任意运行态，`manual_override_latched=true`
   或 TAKEOFF/WAYPOINT 期间 `in_offboard=false`，立即 `ABORTED`，从此不再输出
   任何 `/flight/command`，绝不反抢。
5. **空中异常安全降落**：电子围栏（默认 2.0 m）、单阶段超时（起飞 15 s /
   每个航点 20 s）、`communication_ok` 或 `ev_healthy` 连续丢失 >1.0 s，
   立即 `CMD_LAND`；<1 s 的抖动不会误触。节点自身还会在 `/flight/status`
   或位姿话题超过 0.5 s 未更新时按链路失效处理，避免用僵死的旧快照继续飞。
6. **落地才上锁**：只有 `landed && !airborne` 连续 1.0 s 后才发 `CMD_DISARM`。
7. 默认 `auto_start=false`、launch 默认 `enable_uplink=false`，双重防误飞。

## 构建

```bash
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select competition_g
source ~/ros2_ws/install/setup.bash
```

## 拆桨地面测试（必须先做）

1. **拆桨**，飞机放平，飞控、雷达、树莓派上电；确认 `/dev/flight_controller`
   与雷达 udev 名可用。
2. 终端 A 启动全链路（默认不上行，只验证话题与时序）：

   ```bash
   ros2 launch competition_g offboard_test.launch.py
   ```

   检查 t=8 s 后 `offboard_test_node` 已上线、日志模式与起飞点正确。
3. 终端 B 观察状态（不启动）：

   ```bash
   ros2 topic echo /mission/status
   ros2 topic echo /flight/status
   ros2 topic echo /pid/cmd_vel
   ```

4. 终端 C 手动触发一次，验证状态机与命令输出：

   ```bash
   ros2 topic pub --once /offboard_test/start std_msgs/msg/Bool "{data: true}"
   ```

   默认 `enable_uplink=false` 时 `px4_offboard` 会拒绝命令，状态机应在
   5 s 后 `ABORTED` 并输出 `CMD_STOP_STREAM`——这是预期的安全行为。
5. 地面验证上行时，重新启动并显式打开：

   ```bash
   ros2 launch competition_g offboard_test.launch.py \
       enable_uplink:=true test_mode:=hover auto_start:=false
   ```

   再次触发 `/offboard_test/start`。拆桨状态下电机会转动，务必确认机体
   固定、周围无人，并随时准备遥控器接管（接管后节点永久熔断）。
6. 逐项确认：`/flight/command` 的 `CMD_PREARM_STREAM` 只出现一次、
   `CMD_ARM` 在 `in_offboard` 后、`CMD_DISARM` 仅在落地确认后。
7. 若需要自动倒计时，才使用 `auto_start:=true`；首次实飞不要开启。

## 实飞步骤

1. 场地清空，GPS/EV 定位正常，遥控器握在飞手手中，确认 `COM_RC_OVERRIDE=3`。
2. 选择**开阔、无风**时段，先 `hover`，再 `line`，最后 `box`，不要跳级。
3. 启动：

   ```bash
   ros2 launch competition_g offboard_test.launch.py \
       enable_uplink:=true test_mode:=hover takeoff_alt_m:=1.2 \
       auto_start:=false hold_yaw_rad:=0.0
   ```

4. 确认 `/flight/status` 中 `communication_ok=true`、`ev_healthy=true`、
   `height_valid=true`、`landed=true`、`armed=false`、`pose_valid=true`。
5. 人工触发：

   ```bash
   ros2 topic pub --once /offboard_test/start std_msgs/msg/Bool "{data: true}"
   ```

6. 观察起飞、悬停、`CMD_LAND`、落地、`CMD_DISARM` 全流程。
7. 任何异常立即用遥控器接管；节点检测到 `manual_override_latched` 后会永久
   熔断，不会反抢。降落后重启节点并 `CMD_RESET_OVERRIDE` 才能再次测试。
8. 小车触发时，`CarCommand.mission_id=3` 映射 `hover`，`4` 映射 `box`；
   其它 id 会被忽略。

## 话题

| 方向 | 话题 | 类型 |
|---|---|---|
| 订阅 | `/flight/status` | `uav_interfaces/FlightStatus` |
| 订阅 | `/map/current_pose` | `geometry_msgs/PoseStamped` |
| 订阅 | `/map/current_pose_valid` | `std_msgs/Bool` |
| 订阅 | `/pid/target_reached` | `std_msgs/Bool` |
| 订阅 | `/offboard_test/start` | `std_msgs/Bool` |
| 订阅 | `/car/mission_cmd` | `uav_interfaces/CarCommand` |
| 发布 | `/flight/command` | `uav_interfaces/FlightCommand` |
| 发布 | `/pid/target_pose` | `geometry_msgs/PoseStamped`（`odom`） |
| 发布 | `/pid/visual_mode` | `std_msgs/Bool`（恒 `false`） |
| 发布 | `/mission/status` | `uav_interfaces/MissionStatus` |

参数全部在 `config/offboard_test.yaml`，含注释。关键项：
`test_mode`、`takeoff_alt_m`、`hover_sec`、`line_dist_m`、`box_size_m`、
`dwell_sec`、`geofence_radius_m`、`auto_start`、`start_delay_s`、各超时。

## 单测

纯逻辑状态机不依赖 ROS，可在本机运行：

```bash
python3 -m pytest test/test_offboard_test_logic.py -q
python3 -m py_compile competition_g/*.py launch/*.py test/*.py
```

覆盖 33 个用例：门控逐项拒绝、三种模式闭环、起飞点锁存、PREARM 唯一性
（含首拍延迟）、人工接管与 Offboard 掉线熔断、电子围栏、起飞/航点超时、
EV 抖动与持续丢失（含跨航点连续性）、落地确认后才上锁、CarCommand 映射等。
