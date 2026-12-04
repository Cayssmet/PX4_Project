# uav_interfaces v2.0.0（v4）

`uav_interfaces` 是 2023 电赛 G 题 v4 架构的公共 ROS 2 接口包，面向
Ubuntu 24.04 + ROS 2 Jazzy。它**只生成消息类型，不运行任何节点**。

v2.0.0 按 `docs/v4_总体方案与软件框架.md` 做了**清空重写**：

- 删除全部旧 D 题 / 凌霄 V1/V2 遗留 `.msg` 与 `srv/`；
- 只保留 6 个 v4 消息：`FlightStatus`、`FlightCommand`、`CarCommand`、
  `MissionStatus`、`VisionState`、`VisionCommand`；
- 不再生成任何服务，旧 `Waypoint`、`WaypointList`、`FlightDirective`、
  `CarStatus`、`MissionSync`、`UavStatus`、`GcsStatus`、`SetWaypointList`
  均已不存在。

## 1. 消息清单

| 消息 | 发布方 → 订阅方 | 用途 |
| :--- | :--- | :--- |
| `FlightStatus` | `px4_offboard` → 任务/地面站 | 飞控通信、模式、Offboard、EV 健康、高度与人工熔断 |
| `FlightCommand` | `competition_g` → `px4_offboard` | 预热设定点 / 切 Offboard / 解锁 / 降落 / 停流 / 复位熔断 |
| `CarCommand` | `pos_link` → 任务状态机 | 小车选题启动（`mission_id` 1..5 + `seq`） |
| `MissionStatus` | `competition_g` → 地面站/记录 | v4 任务状态（`STATE_*`）与标志位（`FLAG_*`） |
| `VisionState` | `k230_bridge` → 任务状态机 | K230 在线/发现/确认/对准/投放与机体偏移 |
| `VisionCommand` | 任务/`k230_bridge` → K230 | 视觉模式、高度、场地坐标、投放授权 |

### 关键约定

- **`FlightStatus.manual_override_latched` 是安全状态**：一旦为 `true`，
  `px4_offboard` 不再接受 `CMD_SET_OFFBOARD` / `CMD_ARM`，必须落地 disarm 后
  由 `CMD_RESET_OVERRIDE` 清除。任务状态机收到后必须进入 `STATE_ABORTED`。
- **`FlightCommand.target_altitude_m` 用 `NaN` 表示“不修改目标高度”**；有限值
  才会更新 `px4_offboard` 的目标高度。
- **`MissionStatus.STATE_*` 与 `UAV_STATE.state_code` 一一对应**（0..10），
  `FLAG_*` 是位掩码（`FLAG_EV_READY=1`、`FLAG_ARMED=2`、`FLAG_FIRE_FOUND=4`、
  `FLAG_DROPPED=8`、`FLAG_MANUAL_OVERRIDE=16`）。
- `VisionState.off_x_m / off_y_m` 为机体 FLU（前正、左正），`height_m` 向上为正。
- 本包不定义 `geometry_msgs` 之外的控制话题；`/pid/cmd_vel` 仍是
  `geometry_msgs/msg/TwistStamped`。

## 2. 目录结构

```text
uav_interfaces/
├── CMakeLists.txt
├── package.xml
├── README.md
├── msg/
│   ├── FlightStatus.msg
│   ├── FlightCommand.msg
│   ├── CarCommand.msg
│   ├── MissionStatus.msg
│   ├── VisionState.msg
│   └── VisionCommand.msg
└── test/
    └── test_generated_interfaces.cpp
```

没有 `srv/`、`src/`、`launch/`、`config/`。

## 3. 构建与测试

```bash
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select uav_interfaces
source install/setup.bash
colcon test --packages-select uav_interfaces
colcon test-result --verbose
```

确认类型已生成：

```bash
ros2 interface package uav_interfaces
ros2 interface show uav_interfaces/msg/FlightStatus
ros2 interface show uav_interfaces/msg/FlightCommand
```

## 4. 下游使用

`package.xml`：

```xml
<depend>uav_interfaces</depend>
```

C++：

```cpp
#include "uav_interfaces/msg/flight_status.hpp"

uav_interfaces::msg::FlightStatus status;
status.in_offboard = true;
status.main_mode = 6U;
```

Python：

```python
from uav_interfaces.msg import FlightStatus, FlightCommand, MissionStatus

msg = FlightCommand()
msg.command = FlightCommand.CMD_PREARM_STREAM
msg.target_altitude_m = 1.8
```

## 5. 迁移提示

`flight_data_recorder`、`pos_link`、`k230_bridge`、`competition_g` 等下游包
仍可能引用旧消息名；它们会由后续任务单（`T-004` 起）统一适配，**本包不再提供
旧类型兼容层**。修改任何 `.msg` 后都必须把文件路径同步加入
`rosidl_generate_interfaces(...)`，并重新构建所有依赖包。
