# pos_link v4 —— 树莓派 ↔ 消防车 12 字节双向链路（WiFi + TCP）

树莓派用自带 WiFi 开热点当 AP，小车 **ESP32-P4 主控 + ESP32-C6 WiFi 模组**作 STA
连上来（192.168.50.1:5000）。链路使用 **12 字节定长帧**，双向复用同一套帧头、
CRC 与帧尾，只靠第 3 字节 `TYPE` 区分消息。

```
        树莓派 5（ROS 2 Jazzy）                        小车
  /field/current_pose ─┐
  /pos_link/target    ─┼─► pos_link_bridge ──TCP:5000──► ESP32-C6（纯透传）
  /mission/fire_target ─┤         ▲                         │ UART
  /mission/status     ─┘         │                         ▼
                          /car/mission_cmd ◄──0x10──── ESP32-P4（解析/执行）
```

> **安全铁律**：本协议**没有**急停（E-stop）或立即降落（LAND）指令。
> 所有紧急接管严格走遥控器硬链路，任何软件/小车侧指令都不得替代它。

## v4 帧格式

```text
[0..1] AA 55 | [2] TYPE | [3] seq | [4..5] p1 (i16 LE) | [6..7] p2 (i16 LE)
             | [8..9] CRC16-CCITT-FALSE(LE, 覆盖 [0..7]) | [10..11] 0D 0A
```

| 方向 | TYPE | 名称 | p1 | p2 | 频率 / 触发 |
|---|---|---|---|---|---|
| 派 → 车 | `0x01` | `UAV_POS` | `x_cm` | `y_cm` | 1 Hz |
| 派 → 车 | `0x02` | `FIRE_POS` | `fire_x_cm` | `fire_y_cm` | 投放后 5 次 × 200 ms |
| 派 → 车 | `0x03` | `UAV_STATE` | `state_code` (0..10) | `(flags << 8) \| mission_id` | 变化即发 + 1 Hz 保活 |
| 车 → 派 | `0x10` | `MISSION_START` | `mission_id` (1..5) | `magic = 0x5A5A` | 按键连发 2~3 次，派侧窗口去重 |

`UAV_STATE.state_code`：`0=IDLE`、`1=READY`、`2=TAKEOFF`、`3=PATROL`、
`4=FIRE_APPROACH`、`5=FIRE_DESCEND_HOLD`、`6=FIRE_DROP`、`7=RETURN_HOME`、
`8=LANDING`、`9=DONE`、`10=ABORTED`。`flags` 采用 `MissionStatus.msg` 的位掩码
（EV 就绪/已解锁/发现火源/已投放/人工接管）。

`MISSION_START` 的 `mission_id`：`1` 基本、`2` 发挥、`3` 调试 A、`4` 调试 B、
`5` 调试 C。派侧按 `(seq, mission_id)` 在 `dedup_window_s`（默认 3 s）内去重，
一次按键只发布一条 `CarCommand`。

## 快速开始

```bash
# 1. 编（树莓派工作区 ~/ros2_ws）
cd ~/ros2_ws
colcon build --packages-select uav_interfaces pos_link --symlink-install
source install/setup.bash

# 2. 起桥接节点（默认加载 config/pos_link.yaml）
ros2 launch pos_link pos_link.launch.py

# 3. 没有真定位/任务节点时，手敲假输入（另开终端）
#    无人机位置：米
ros2 topic pub -r 1 /field/current_pose geometry_msgs/msg/PoseStamped \
  "{header: {frame_id: map}, pose: {position: {x: 1.2, y: 0.8}}}"
#    火源位置：米（触发 5 连发）
ros2 topic pub --once /mission/fire_target geometry_msgs/msg/PointStamped \
  "{header: {frame_id: map}, point: {x: 3.0, y: 2.0}}"
#    旧接口：默认厘米
ros2 topic pub -r 1 /pos_link/target geometry_msgs/msg/PointStamped \
  "{header: {frame_id: map}, point: {x: 120.0, y: 80.0}}"

# 4. 没有真小车时，用假小车看双向帧
python3 tools/pos_link_sim.py --host 127.0.0.1
python3 tools/pos_link_sim.py --host 127.0.0.1 --start 1   # 模拟按键选项 1
```

## ROS 话题对照表

| 参数 | 默认话题 | 消息类型 | 单位 | 作用 |
|---|---|---|---|---|
| `uav_pose_topic` | `/field/current_pose` | `geometry_msgs/PoseStamped` | m | 无人机实时位置 → `0x01` |
| `input_topic` | `/pos_link/target` | `geometry_msgs/PointStamped` | `legacy_input_unit`（默认 cm） | 旧手敲接口 → `0x01` |
| `fire_target_topic` | `/mission/fire_target` | `geometry_msgs/PointStamped` | m | 火源坐标 → `0x02` ×5 |
| `mission_status_topic` | `/mission/status` | `uav_interfaces/MissionStatus` | — | 任务状态 → `0x03` |
| `car_command_topic` | `/car/mission_cmd` | `uav_interfaces/CarCommand` | — | 上行 `0x10` 发布目标 |

`uav_pose_topic` 与 `input_topic` 写同一个缓存，后到者生效；正式飞行用前者，
后者只用于地面手敲联调。

## 场地校验

默认 `enforce_field_bounds: true`，场地 `x∈[0,480] cm`、`y∈[0,400] cm`：

- 超出边界但在 `clamp_margin_cm`（默认 30 cm）内 → **夹紧**到边界后发送；
- 超出容差 → **整帧拒绝**并打告警，保留上一次有效值；
- `NaN`/`Inf`、未知单位 → 拒绝。

## ESP32-P4 + ESP32-C6 透明兼容

- **C6 只是串口/WiFi 透传桥**：不解析 12B 帧，也不改变字节序或分帧；TCP 字节流
  原样送到 P4，所以本包的帧格式对 C6 完全透明。
- **P4 是唯一解析方**：按同一套 `AA 55 / TYPE / seq / p1 / p2 / CRC / 0D 0A`
  解析；`0x01` 兼容旧固件，`0x02`/`0x03` 为 v4 新增。
- 树莓派始终是 TCP 服务端（固定 `192.168.50.1:5000`），小车主动连接；
  任一端重启后小车自动重连，树莓派按连接维护独立的读线程与 `send_lock`。
- 上行只接受 `0x10`，其他类型/非法魔数/越界任务号在解析层直接丢弃。

## 参数（`config/pos_link.yaml`）

| 参数 | 默认 | 说明 |
|---|---|---|
| `listen_port` | `5000` | TCP 监听端口，须与 C6 透传侧一致 |
| `send_period_ms` | `1000` | `0x01`/`0x03` 周期，最小 50 ms |
| `hold_last_on_stale` | `true` | 坐标过期后继续发最后值 |
| `stale_warn_s` | `5.0` | 多久没新坐标算过期 |
| `legacy_input_unit` | `"cm"` | 旧接口单位，`m` 或 `cm` |
| `enforce_field_bounds` | `true` | 是否启用场地边界校验 |
| `field_x_min_cm` / `field_x_max_cm` | `0` / `480` | 场地 X 范围 |
| `field_y_min_cm` / `field_y_max_cm` | `0` / `400` | 场地 Y 范围 |
| `clamp_margin_cm` | `30` | 边界外夹紧容差 |
| `dedup_window_s` | `3.0` | 上行 `(seq, mission_id)` 去重窗口 |
| `fire_burst_count` | `5` | `0x02` 连发次数 |
| `fire_burst_interval_ms` | `200` | `0x02` 连发间隔 |
| `send_idle_state_heartbeat` | `true` | 未收到状态也发 `(0,0,0)` 1 Hz 保活 |

YAML 顶层键必须是 **`pos_link_bridge`**（代码里定死的节点名），写错会静默用默认值。

## 测试

```bash
cd src/comm/pos_link
python3 -m pytest test -q      # 不需要 ROS、不需要硬件
```

`test_frame.py` 覆盖 CRC/参考帧/四类帧/非法魔数/流式误同步修复；
`test_bridge_logic.py` 覆盖单位换算、边界夹紧、上行去重、火源连发与本地 TCP
回环双向收发。`tools/pos_link_sim.py` 是独立的第二份实现，能单独运行。

> 端口 5000 只能有一个 owner。旧进程残留会报
> `端口 5000 绑定失败（是不是已经有一个 bridge 在跑？）`；
> 换端口验证：`ros2 run pos_link bridge --ros-args -p listen_port:=5100`，
> 假小车用 `--port 5100`。
