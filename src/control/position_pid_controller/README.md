# position_pid_controller v2.0.0

v4 统一水平 PID（D1）：**地图航点模式**与 **K230 视觉模式**共用唯一输出
`/pid/cmd_vel`，不再按 D 题阶段切换限速，也不再做任何偏航控制。

- 高度：由 `px4_offboard` 的 `altitude_mode=position_z` 交给 PX4 定高环；
- 航向：由 `px4_offboard` 的 `hold_yaw_rad` 全程锁死；
- 本节点：`linear.z = 0.0`、`angular.z = 0.0` 恒成立。

## 控制结构

```text
地图模式：/pid/target_pose - /map/current_pose -> x/y PID -> 平面限速
视觉模式：/k230/fire_state(off_x/off_y, 机体系) -> 前后/左右 PID
          -> body_command_to_map(current_yaw) -> 平面限速
          -> apply_planar_accel_limit(上一拍输出, 本拍目标)
          -> /pid/cmd_vel (map, ENU)
```

### 平面加速度斜坡

2D 雷达对机体急加速引起的倾角很敏感：机架前倾会让扫描面一起倾斜，地面特征
可能被误配成水平位移。因此本版对**实际发布**的速度做矢量斜坡限幅：

```text
dv      = |target - prev|
max_dv  = max_xy_accel * dt
若 dv > max_dv：按 dv 比例缩放到 max_dv 后叠加到 prev
```

起停、直行和转弯都走同一逻辑，不会出现某一轴单独突跳。

## ROS 2 接口

输入（均 reliable QoS 10）：

| 话题 | 类型 | 说明 |
|---|---|---|
| `/map/current_pose` | `geometry_msgs/PoseStamped` | 校验 `frame_id == map_frame`、有限 x/y 与四元数 |
| `/map/current_pose_valid` | `std_msgs/Bool` | 定位有效标志 |
| `/pid/target_pose` | `geometry_msgs/PoseStamped` | 只取 x/y；frame 必须匹配；四元数可有可无、yaw 一律忽略 |
| `/pid/visual_mode` | `std_msgs/Bool` | 默认 `false`；切换时清空 PID 与上一拍速度 |
| `/k230/fire_state` | `uav_interfaces/VisionState` | 仅 `online && found` 且 `off_x_m/off_y_m` 有限时有效；按本机接收时间计时 |

输出：

| 话题 | 类型 | 说明 |
|---|---|---|
| `/pid/cmd_vel` | `geometry_msgs/TwistStamped` | `frame_id=map_frame`，z 与 angular 全 0 |
| `/pid/control_valid` | `std_msgs/Bool` | 当前输出是否可用 |
| `/pid/target_reached` | `std_msgs/Bool` | 进入迟滞保持区（视觉模式为对准） |
| `/pid/visual_control_active` | `std_msgs/Bool` | 是否正在用合法视觉数据闭环 |

## 失效与安全

以下任一情况都会**立即**输出 `(0, 0)`、`control_valid=false`、
`target_reached=false`，并清空加速度斜坡的上一拍速度：

- 尚未收到或超时未收到 `/map/current_pose` / `/map/current_pose_valid`；
- `pose_valid=false`、frame 不匹配、x/y 或四元数非有限；
- 控制周期计时异常；
- 视觉模式请求为 true，但 VisionState 缺失 / `online=false` /
  `found=false` / 偏差非有限 / 超过 `vision_timeout_ms`。

视觉失效时**绝不回退**到旧地图航点；只有任务层显式把 `/pid/visual_mode`
改回 `false` 才恢复地图模式。进入位置保持（holding）时走同一加速度斜坡
平缓刹停。

## 参数

完整注释见 `config/position_pid_params.yaml`。默认值按实飞已验证的
0.40 m/s 上限收紧：

| 组 | 关键参数 |
|---|---|
| 地图 PID | `x_kp/y_kp=0.55`、`x_kd/y_kd=0.12`、`*_output_limit=0.50` |
| 平面限幅 | `max_xy_speed=0.35`、`max_xy_accel=0.35`、`min_xy_speed=0.0` |
| 迟滞 | `position_enter_tolerance=0.08`、`position_exit_tolerance=0.12` |
| 视觉 PID | `vision_forward/left_kp=0.70`、`kd=0.05`、轴限幅 0.30 |
| 视觉限幅 | `vision_max_xy_speed=0.20`、`vision_enter/exit=0.05/0.08` |
| 超时 | `pose_timeout_ms=500`、`valid_timeout_ms=500`、`vision_timeout_ms=500` |
| 坐标系 | `map_frame="odom"`、`control_rate_hz=20.0` |

## 构建与测试

```bash
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select uav_interfaces position_pid_controller
source ~/ros2_ws/install/setup.bash
colcon test --packages-select position_pid_controller
```

本机（无 ROS）可单独跑纯数学测试源码，但 gtest 需要 ROS 环境。首飞前
务必拆桨确认：

1. 目标在 map +x 时 `linear.x > 0`，+y 时 `linear.y > 0`；
2. 视觉 `off_x_m > 0` 时机体向前，`off_y_m > 0` 时向左；
3. 任意情况下 `linear.z == 0`、`angular.z == 0`；
4. 拔掉定位或 VisionState 后，一个超时周期内速度归零且 `control_valid=false`；
5. 速度从 0 到上限需要约 `max_xy_speed / max_xy_accel` 秒，不是瞬时跳变。
