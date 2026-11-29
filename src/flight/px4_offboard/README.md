# px4_offboard —— 树莓派 ↔ PX4 的 MAVLink 桥

这个包负责一件事：**让树莓派和 PX4 飞控说话**。

它不含任何 uXRCE-DDS 代码 —— 那条路线在 v3.0.0 阶段实测过，
飞控固定向外灌 27 条话题、约 35 KB/s，而 CH340 这条线在 115200 只有
11.5 KB/s、460800 直接收不到数据，线路被撑爆。所以改走 MAVLink。

## 三个模块

| 模块 | 依赖 | 作用 |
|---|---|---|
| `mavlink_codec.py` | **纯标准库** | MAVLink v1 组帧/解析（只实现用到的十几条消息） |
| `frames.py` | **纯标准库** | ENU/FLU ↔ NED/FRD 的坐标与姿态换算 |
| `px4_node.py` | rclpy + pyserial | 节点：定时点名拉状态 → 发 `/flight/status` |

前两个不 import ROS，可以脱离一切环境单独测试 —— 这是故意的，
因为坐标换算是这类项目炸机原因第一名，必须能在任何机器上随时验。

## 为什么不用 pymavlink

树莓派上没有 `pip3`，PyPI 也不一定连得上。而这里只需要十几条消息，
手工组帧的字节已经用 `pymavlink` 生成的参考帧**逐字节核对过**
（见 `test/test_mavlink_codec.py` 里三个 `GOLDEN_*` 常量）。
少一个依赖，就少一类「昨天还能跑今天跑不起来」。

## 现在能做什么（第一阶段：只读）

`px4_node` **只读**，不发任何控制量，可以放心在装桨、通电的飞机上跑。

```bash
# 1) 先让出串口（DDS 时代的服务会占着它）
sudo systemctl stop micro-xrce-agent

# 2) 起节点
ros2 launch px4_offboard px4_offboard.launch.py

# 3) 另开一个终端看结果
ros2 topic echo /flight/status
```

看到 `communication_ok: true`、`armed` / `current_mode` / `current_height`
跟着飞机状态变，就说明链路通了。

## 关键设计（写上行之前务必读）

### 1. MAVLink 上没有 `OffboardControlMode`

DDS 路线上要另发 `OffboardControlMode` 当心跳。**MAVLink 路线上设定点流本身就是心跳**：
`SET_POSITION_TARGET_LOCAL_NED` 以 **≥2 Hz** 持续发，PX4 才认为外部控制在线；
停发超过 `COM_OF_LOSS_T`（默认 1 s）就退出 offboard。

### 2. 流频率用 `REQUEST_MESSAGE(512)` 点名，不要用 `SET_MESSAGE_INTERVAL(244)`

实测：`244` 在 PX4 1.17 上回 `UNSUPPORTED`（命令似乎没进 mavlink 接收机那个分支），
而 `512` 回 `ACCEPTED` 且**每次都能拉出一条**。所以频率完全由我们自己控：

| 消息 | 频率 | 说明 |
|---|---|---|
| `LOCAL_POSITION_NED`(32) | 25 Hz | 位置/速度，`z` 向下为正，**高度 = -z** |
| `ATTITUDE`(30) | 10 Hz | 姿态 |
| `EXTENDED_SYS_STATE`(245) | 2 Hz | `landed_state`（落地/空中） |
| `ESTIMATOR_STATUS`(230) | 2 Hz | 位置估计质量 |

实测这条组合的总流量 **6.5 KB/s**（下行 4.2 + 上行 2.4），115200 用了 57%。

### 3. 两个反复踩过的协议坑

* **v2 帧头是 10 字节**（带签名再 +13）。写成 12 会让载荷整体错位 2 字节，
  表现是「所有参数都读成 0」。
* **PX4 把整数参数的位模式当 float 传**。`PARAM_VALUE` 要按 `param_type` 还原，
  否则 `SYS_AUTOSTART=4001` 读出来是 `0.0000`。

### 4. 坐标系四条法则

```
世界系位置/速度： (x, y, z)_ENU -> (y, x, -z)_NED     ← 换 x/y + z 取反
世界系姿态：     q_ned_frd = NED_ENU_Q ⊗ q_enu_flu ⊗ AIRCRAFT_BASELINK_Q
机体系矢量：     (x, y, z)_FLU -> (x, -y, -z)_FRD     ← 不换位，只 y/z 取反
偏航：           yaw_ned = π/2 - yaw_enu
```

⚠ 第 1 条和第 3 条**法则不一样**。把世界系的「换 x/y」套到机体速度上，
前后左右会整体转 90°。`test_frames.py::test_body_vector_world_consistency`
就是专门盯这条不变式的。

⚠ 偏航是**反射**不是常量偏移（两边 z 轴正方向相反），所以不存在能对全部
航向成立的常数 offset。全工程只允许 `frames.py` 这一处做换算。

### 5. `POSITION_TARGET_TYPEMASK` 是「一个字段一位」，写错不会报错

`SET_POSITION_TARGET_LOCAL_NED` 用 16 位掩码告诉我们**哪些字段不要**。它**不是**
几组连续位，逐位含义（已用 `pymavlink` 20.common 对照钉死）：

| 位 | 0 | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 | 9 | 10 | 11 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 值 | 1 | 2 | 4 | 8 | 16 | 32 | 64 | 128 | 256 | 512 | 1024 | 2048 |
| 含义 | X | Y | Z | VX | VY | VZ | AX | AY | AZ | **FORCE_SET** | YAW | YAW_RATE |

⚠ **bit9 是 `FORCE_SET`（把加速度当推力解释），不是「忽略推力」**。

`mavlink_codec.py` 里现成的三个组合常量：

| 常量 | 值 | 含义 | 用在 |
|---|---|---|---|
| `VELOCITY_YAW_RATE_MASK` | **0x05C7** | 位置/加速度/偏航角忽略，速度三轴 + 偏航角速度生效 | 纯速度 offboard（默认） |
| `VELOCITY_XY_POSITION_Z_MASK` | **0x05E3** | X/Y 位置忽略、**Z 位置生效**；VX/VY 生效、VZ 忽略；加速度与偏航角忽略 | 高度交给飞控定高环 |
| `VELOCITY_YAW_MASK` | 0x0DC7 | 用偏航角而不是偏航角速度时 | 一般不用 |

🔴 **真实事故（v3.1.0 ~ v3.3.2）**：这六个常量曾被写成「名字 + 连续的 `1<<0..1<<5`」，
于是「只控速度」算出来是 `1|4|8|16 = 29 = 0b11101`，真实含义是
**`X_IGNORE | Z_IGNORE | VX_IGNORE | VY_IGNORE`**：

- 水平速度指令被整个丢掉（VX/VY ignored）→ 前后左右指令完全无效
- `Y_IGNORE` 没置位 → 飞控把 **Y = 0** 当成控制目标 → 拼命往 Y=0 飞
- 加速度三轴没忽略 → 等于给了一个 0 加速度目标

打开 `enable_uplink`+`send_setpoint` 之后，行为会是「不理会左右前后、却死命
横着甩」——起飞即偏航/翻转，而**编译、运行、日志都不会报任何错**。
现在 `test_mavlink_codec.py::test_position_target_typemask_values` 与
`test_velocity_mask_is_not_the_old_buggy_value` 两条测试把数值钉死，
并额外断言「速度三轴必须生效、位置与加速度三轴必须忽略」。

### 6. 垂直通道归谁管：`altitude_mode`

`/pid/cmd_vel` 目前**只给 vx / vy / yaw_rate，`linear.z` 从不赋值（恒 0）**，
所以纯速度模式下等于「垂直速度目标永远 0」——飞机没有有意升降的能力。
G 题需要起飞到 18 dm、火源上降到 10 dm、再爬回、最后降落，必须先把这件事拍死：

| 方案 | 谁闭高度环 | mask | 优点 | 缺点 |
|---|---|---|---|---|
| **`off`**（默认，现状） | 树莓派（但 PID 没写 z） | 0x05C7 | 行为不变、最保守 | 无法升降 |
| **`position_z`**（推荐） | **PX4 定高环** | 0x05E3 | 飞控有 100 Hz 测距融合，链路只要给「目标高度」；延迟不敏感 | Z 精度受 EKF2 高度基准影响 |
| 树莓派自写高度 P 环 | 树莓派 | 0x05C7 | 全控制在一处 | 只有 25 Hz 位置 + 20 ms 延迟做外环，容易振荡 |

选 `position_z` 的根据：PX4 的 `mavlink_receiver.cpp::handle_message_set_position_target_local_ned`
是**逐轴**把 ignore 位翻成 NaN 的，所以「Z 用位置、XY 用速度」是合法混用。

```bash
ros2 param set /px4_node altitude_mode position_z
ros2 param set /px4_node target_altitude_m 1.8      # 立刻生效，不用重启
```

⚠ 打开前确认 `LOCAL_POSITION_NED.z_valid == true`（测距/气压高度健康），
否则 PX4 会拒绝这个 Z 目标。`altitude_mode` 默认 `off` 是刻意的：
这是飞行行为的选择，不应该混在一次改 bug 里悄悄生效。

## 自检

不需要 ROS、不需要 pytest：

```bash
python3 test/test_mavlink_codec.py     # 20 项：含 3 个与 pymavlink 逐字节一致的参考帧 + 掩码数值钉子
python3 test/test_frames.py            # 16 项：含 2 万组随机位姿的不变式
```

装了 pytest 也可以 `colcon test --packages-select px4_offboard`。

## 串口设备名

飞控是 CH340（`1a86:7523`），**没有唯一序列号**，只能靠插在哪个 USB 口区分。
`K230` 之后也要走 CH340，两个设备抢同一套 VID/PID —— 详见
`docs/通信协议设计_v1.md` §9「两个 CH340 的坑」。

```bash
ls -l /dev/flight_controller        # udev 固定名
udevadm info -q property -n /dev/ttyUSB0 | grep -E 'ID_PATH|ID_SERIAL'
```

## 下一步

第二阶段（尚未实现）才做上行：

1. `/map/current_pose` → `VISION_POSITION_ESTIMATE(102)` 30–50 Hz
2. `/pid/cmd_vel` → `SET_POSITION_TARGET_LOCAL_NED(84)` 10–20 Hz
3. `/flight/command` → `COMMAND_LONG(76)`（解锁 / 切模式 / 起降）
4. 先只读跑通验收，再一条条开上行
