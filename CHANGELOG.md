# 版本变更记录

## v3.3.3 - 修掉一个「静默致命」的上行掩码错误

`px4_offboard` 3.1.0 → **3.2.0**。这一轮是别人读代码报上来的三个问题 + 我自己复核后
确认的两处，**其中第一个是真正的致命错误，而且它不会以任何形式报错**。

### 🔴 `POSITION_TARGET_TYPEMASK` 六个常量整体写错（v3.1.0 起潜伏）

`mavlink_codec.py` 里被写成「名字 + 连续的 `1<<0..1<<5`」，而 MAVLink 的真实定义是
**一个字段一位**（X=1 Y=2 Z=4 VX=8 VY=16 VZ=32 AX=64 AY=128 AZ=256 FORCE_SET=512
YAW=1024 YAW_RATE=2048，其中 bit9 是 `FORCE_SET` 而不是「忽略推力」）。

于是「只控速度」算出来的 mask 是 `1|4|8|16 = 29 = 0b11101`，真实含义变成
`X_IGNORE | Z_IGNORE | VX_IGNORE | VY_IGNORE`：

- 水平速度指令被整个丢掉 → 前后左右指令完全无效
- `Y_IGNORE` 没置位 → 飞控把 **Y = 0** 当控制目标 → 死命往 Y=0 飞
- 加速度三轴没忽略 → 等于给了一个 0 加速度目标

一旦打开 `enable_uplink` + `send_setpoint`，行为是「不理会左右前后、却横着甩」，
起飞即偏航/翻转。**编译、运行、日志都不会报任何错**。当时 `enable_uplink` 默认 false，
只因为还没开第二阶段才没炸。

修法：按位定义重写为 12 个单轴常量 + 3 个打包常量 + 3 个语义化组合，其中
`VELOCITY_YAW_RATE_MASK = 0x05C7`、`VELOCITY_XY_POSITION_Z_MASK = 0x05E3`
（两个值均与 `pymavlink` 20.common 的常量按位或结果逐位一致）。
`px4_node.py` 改为只用命名常量，**不再手写位或**。

新增两条回归钉子：`test_position_target_typemask_values`（钉死 12 个单轴值与两个组合值，
并断言「速度三轴必须生效、位置与加速度三轴必须忽略、FORCE_SET 不能置位」）、
`test_velocity_mask_is_not_the_old_buggy_value`（点名挡住 29 这个历史错值）。
测试数 18 → 20，全绿。

### 🟠 `tools/px4_param_set.py` 写 INT32 参数会写错值

两个错叠在一起：① 写 `ptype == 6` 时直接 `float(value)`，没做位模式换算
（PX4 把整数参数的位模式当 float 传，写要 `unpack('<f', pack('<i', int(v)))`）；
② `mavutil.mavlink_connection("COM9")` 在 Windows 上会把 COM9 当**日志文件**打开并抛
`PermissionError`。现在按 `param_type` 自动换算 8 种整数类型，串口走 `mavserial()`。
（日常改参仍推荐 `tools/px4_param.py`，它一直是正确的。）本次一并入库。

### 🟡 `px4_node` 单实例锁的两个漏洞

① 抢锁失败的分支里**仍然先构造了 `Px4Node()`**，而构造函数就会打开串口并起线程 ——
双开只是被缩小、没有消除。现在改成「先拿锁 → 拿不到就直接退出」，根本不构造节点。
② 锁文件的名字只从旧式 `--dev` 参数取，而真正决定打开哪个口的是 ROS 参数
`serial_device`。两个人分别用 `-p serial_device:=X` 和 `--dev X` 时会算出**两个不同的
锁名**，双开照旧。新增 `_peek_serial_device()`，按 rclpy 的优先级（ROS 参数 > `--dev`
> 默认）统一，6 组 argv 用例已覆盖。

### 🟡 垂直通道：先把架构选择摆出来，代码只加开关

`/pid/cmd_vel` 只给 `vx/vy/yaw_rate`，`linear.z` 从不赋值（恒 0）⇒ 纯速度模式下
垂直速度目标永远是 0，飞机没有有意升降的能力。G 题要起飞 18 dm、火源上降 10 dm、
再爬回、最后降落，这件事必须先拍死。

`px4_node` 新增 `altitude_mode`（默认 **`off`** = 行为完全不变）与
`target_altitude_m`（默认 NaN），`position_z` 档把高度交给 PX4 自己的定高环
（mask `0x05E3`：Z 用位置、XY 用速度）。依据是 PX4
`mavlink_receiver.cpp::handle_message_set_position_target_local_ned` 逐轴把 ignore 位
翻成 NaN，混合合法。默认关是刻意的：这是飞行行为的选择，不该混在一次改 bug 里生效。
`target_altitude_m` 由参数回调搬运、串口线程只读，`ros2 param set` 立刻生效。

### 🟡 飞行前检查加了 `COM_RC_OVERRIDE` bit1

`tools/px4_preflight.py` 现在常读 `COM_RC_OVERRIDE`，缺 bit1（= 不是 3）时告警：
出厂默认值 1 只开「自动模式打杆夺回」，**offboard 模式那一位是关的**，
进了 offboard 推摇杆完全没反应，只有拨模式开关有用。

### 文档

`src/flight/px4_offboard/README.md` 新增两节：§5 掩码逐位表 + 这次事故的完整教训、
§6 垂直通道三个方案的对照表与 `altitude_mode` 用法。

## v3.3.2 - 工具与文档收口

本轮**没有改 `src/` 里任何一行代码**（`pos_link` 仍 v1.2.0、`px4_offboard` 仍 v3.1.0）。
做的是把 11 月 29 日调参期间散落在本机、一直没入库的脚本收进来，
补上树莓派侧一直只在 `/tmp` 里滚的运维脚本，并修掉两处会误导人的地方。

### 新增入库的 12 个脚本

飞控标定与实测（解决「起飞单向漂移 / 罗盘被拒收」那次用到的）：

- `tools/px4_accel_cal.py` / `tools/px4_accel_cal_nsh.py` —— 触发加速度计六面标定。
  后者走 nsh 控制台回显进度，**因为这台飞控的 USB MAVLink 口是 Onboard 模式，
  `STATUSTEXT` 根本发不到地面站**（实测 169 秒 6 万条报文里 0 条 STATUSTEXT）。
- `tools/px4_gyrocal_test.py` —— 陀螺仪标定「到底跑没跑」的**数值判据**：标定前后读
  `CAL_GYRO*_XOFF/YOFF/ZOFF` 比数值，不依赖任何日志。
- `tools/px4_motor_mag_test.py` —— 拆桨电机磁干扰量化（`ACTUATOR_TEST` 驱动四电机，
  同时看 `SCALED_IMU` 的 \|B\| 与 EKF `mag_ratio`）。这版固件不认
  `MAV_CMD_DO_MOTOR_TEST(209)`，必须走 commander 的 `ACTUATOR_TEST`。
- `tools/px4_status_text_watch.py` / `tools/px4_ftp_pull.py`

`.ulg` 离线分析（全部基于 `pyulog`，不占串口）：

- `tools/ulog_dig.py`（盘点 topic 与字段范围）、`tools/ulog_window.py`（统一时间轴时序表）、
  `tools/ulog_zoom.py`（高密度缩放找突变时刻）、`tools/ulog_innov.py`（EKF 创新比与融合状态）、
  `tools/ulog_scan.py`（批量找 Position 起飞/炸机特征）

链路体检：

- `tools/px4_link_quality.py` —— 量频率、帧间隔 p50/p95/max、往返延迟、上下行字节率、坏 CRC。
  **开跑前强制检查串口有没有被别的进程抢占**（`MicroXRCEAgent` 是历史惯犯），
  并提供 `--rtt-only` 干净 RTT 模式。
- `tools/px4_preflight.py` —— 飞行前检查九项（链路 / 解锁 / 姿态水平 / EKF 创新比 / 磁强 /
  传感器发布 / RC 与模式槽位 / **电机输出为零** / 关键参数对照），退出码分级 0/1/2/3。

### 新增 `deploy/scripts/`（树莓派运维三件套）

| 脚本 | 干什么 |
| --- | --- |
| `build_px4_offboard.sh` | 在派上编译 `px4_offboard`，并把 `PYTHONPATH` 那个坑写死在里面 |
| `run_px4_node_readonly.sh` | 只读验证：**先查串口有没有被别人占** → 起节点 → 抓一条 `/flight/status` → 量 10 Hz → 数「串口异常」 |
| `kill_ros_nodes.sh` | 杀残留 `px4_node` 并复查串口释放（模式串写在脚本里，避开 `pkill -f` 自杀） |

配 `deploy/scripts/README.md`：三个脚本的用途、`WS`/`DEV` 环境变量、拷贝命令，
以及两个必踩坑（`colcon` 报 `No module named 'ament_package'` 的真实原因、
`pkill -f` 会杀掉自己所在 ssh 会话）。

### 新增 `tools/README.md`

按「日常必用 / 飞控标定实测 / 日志离线分析 / 已退役留证」四组索引全部 30+ 个脚本，
每个都写「一句话 + 典型用法」；另含依赖装法（`tools/.pylibs`）与三个必踩坑：

1. **串口只能有一个读者** —— 两个进程同时开同一个 tty 时内核把字节分给其中之一，
   症状是「频率 0.1 Hz + 坏 CRC 359 个 + 解析出根本不存在的消息 ID」，
   **看起来完全不像抢串口**，第一嫌疑永远是「还有没有别人在开这个口」。
2. **`pkill -f` 会杀掉你自己**（匹配到正在跑这条命令的 ssh/bash），用 `pkill -x`；
   另 `bash x.sh | head` 会 SIGPIPE 掉脚本，末尾清理不执行、留下僵尸进程占串口。
3. **PX4 两个协议坑**：`INT32` 参数按 float 位模式发（denormal）；`PARAM_SET` 只改 RAM
   不写 flash，必须补 `MAV_CMD_PREFLIGHT_STORAGE(245) param1=1`。

### 修掉两处会误导人的地方

- **`docs/M1_操作手册_派能读飞控.md` 顶部加退役横幅**。那份手册写的是 uXRCE-DDS 路线
  （`SER_TEL3_BAUD=921600`，实测根本不通），而项目从 v3.1.0 起已全面改走 MAVLink。
  照旧文档做会浪费一整晚，且「921600 收不到数据」会被误判成硬件坏了。横幅里给了新旧对照表、
  放弃 DDS 的实测理由（DDS 固定灌 27 条话题 35 KB/s vs 线只有 11.5 KB/s），并指向
  现在该看的 `src/flight/px4_offboard/README.md` 与 `docs/通信协议设计_v1.md` §4。
- **`tools/ulog_scan.py` 去掉硬编码路径**。原来默认 `D:\09_PX4\_logs\*.ulg`，
  且用 `f.split(chr(92))[-1]` 切文件名（Linux 路径下会把整条路径当文件名）。
  改为不给参数时扫 `logs/`、`_logs/`、当前目录，文件名用 `os.path.basename`。

### 本轮实测数字（记在这里，以后对照）

链路体检（单 Agent、`MicroXRCEAgent` 已 `disable --now`）：

| 配置 | 结果 |
| --- | --- |
| 25 Hz 位置 + 10 Hz 姿态 + 2 Hz 状态（60 s） | 位置 **25.00 Hz**、姿态 19.78 Hz（含 Minimal 自带 10 Hz）、**坏 CRC 0**、下行 3055 B/s（26.5%） |
| 50 Hz 位置 + 30 Hz 姿态（30 s，余量测试） | 位置 **49.40 Hz**、姿态 38.68 Hz、**坏 CRC 0**、下行 5744 B/s（49.9%） |
| 干净往返延迟（`--rtt-only`，15 样本） | **p50 20.2 ms、p95 20.4 ms、max 20.4 ms**（抖动仅 0.2 ms） |

结论：115200 足够，生产配置（25 Hz 位置 + 10 Hz 姿态 + 30 Hz 视觉位姿 + 10 Hz 设定点）约用 56%；
不要为了「更快」把线压过 80%，否则又开始掉帧。另：飞控对每次点名都回一个 `COMMAND_ACK`
（50 Hz 测试里占 2503 条 / 约 830 B/s），而 `ATTITUDE` 在 Minimal 模式下本来就自带 10 Hz，
**不必点名**，去掉可白省 10 次/秒。

## v3.3.1 - `pos_link` 迁移进 `~/ros2_ws` + 校验接口预留

在树莓派上实地核对后完成的收口。

### 迁移（树莓派侧，不进 git）

- 核对了 `/home/ljz/px4_ws/src/comm/pos_link`：除 `bridge_node.py` 少两行注释外，
  与仓库 `src/comm/pos_link` **逐字节一致**（`frame.py`、`launch`、`setup.py`、
  `test_frame.py`、`config/pos_link.yaml` 的 sha256 全部相同）。
- 已把仓库版本复制到 **`~/ros2_ws/src/comm/pos_link`**（与仓库同路径），
  `colcon build --packages-select pos_link --symlink-install` → `Finished [2.65s]`，
  产物 `install/pos_link/lib/pos_link/bridge`。
- 环路实测（新构建、端口 5100 避开旧的占用）：`ros2 topic pub` → bridge → TCP →
  假 ESP32，**收到 5 个好帧、0 坏帧、0 次序号跳变**。

### 代码

- `pos_link` **v1.2.0**：`bridge_node.py` 新增 `_validate_target(msg, x, y)` ——
  **预留校验接口，当前实现直接 `return None`（一律放行）**；`_on_target` 里
  统一走它，返回字符串则丢弃并打日志。要加的检查（`frame_id`、场地范围、
  单帧跳变）都写在这一个函数里，不动其它逻辑。
- 场地范围校验**按决定暂不启用**（先确认上游一定喂场地坐标）。
- `README.md`：补「部署位置（2026-11-27 起统一）」表 + 「端口 5000 只能有一个 owner」
  的坑（旧 `px4_ws` 里起过的 bridge 常驻后台会占住端口）+ 「校验（预留接口）」一节。

### 现场发现（记一笔）

树莓派上有一个 **2026-11-25 启动、至今仍在跑的旧 bridge**（PID 4431，
`/home/ljz/px4_ws/install/.../bridge`），一直占着 `0.0.0.0:5000`。
它用的是旧工作区的 install，跟仓库代码等价但**不是** `~/ros2_ws` 的构建产物；
正式联调前应先杀掉，改用 `~/ros2_ws` 的这一份。

## v3.3.0 - 小车通信统一到 `pos_link`（删除 `car_link`）

结论先说：**以后树莓派与消防车之间只有一条链路，就是 `src/comm/pos_link`。**
要给它加字段、加消息类型、甚至改成双向，都在 `pos_link` 上改，不再并行维护第二套协议。

### 删除

- `src/comm/car_link/`（v0.1.0 骨架：`CMakeLists.txt`、`package.xml`、`README.md`、`config/`、`launch/`）
- `tools/car_link_sim.py`（假消防车 TCP Client，9000 端口那套）

那套设计是 9000 端口 + `AA 55 | VER | TYPE | LEN | PAYLOAD | CRC16` 变长帧，**从未实现**，
只有文档；留着只会让队友照错文档写。它的字段想法没有丢，压缩保存到
`docs/通信协议设计_v1.md` §3 末尾「附：候选扩展字段（未实现）」。

### 改写

- `docs/通信协议设计_v1.md` **§3 整节按实际实现重写**：标题改为「链路 B：树莓派 ↔ 消防车（`pos_link`）」，
  内容换成 12 字节定长帧的逐字节表 + 两条参考帧 + 参数表 + 「怎么扩展（加字段/加消息/双向）」四步规则；
  §4 故障表、§6 三条链路一览（端口 `9000` → `5000`）、§7 的 Q4（端口）、§8 落地顺序一并更正。
  同时**诚实标注一处缺口**：`bridge_node.py` 目前只夹 int16，**没有** `[0,480]×[0,400]` 场地范围校验。
- `src/comm/pos_link/package.xml` 描述：去掉「与 `car_link` 是两条独立链路」，改为「全系统唯一一条车链路」。
- `src/comm/pos_link/README.md`：把「和 `car_link` 的关系」对照表换成「这是唯一一条树莓派 → 小车链路」+
  「怎么扩展」四步（三处同步：`frame.py` / 固件 `main.c` / 协议文档；加类型不换帧头）。
- `src/README.md`：ASCII 图与包表里的 `car_link` 全换成 `pos_link`，删掉「`car_link` 的最小可用前身」措辞。
- `src/bringup/uav_bringup/package.xml`：`exec_depend` 由 `car_link` 改为 `pos_link`。
- `src/bringup/uav_bringup/launch/competition_g.launch.py`：删掉注释里的 `car_link = Node(...)` 占位，
  换成一句说明（`pos_link` 要独占热点与 5000 端口，单独 `ros2 launch pos_link pos_link.launch.py` 起更清楚）。
- `src/mission/competition_g/README.md`：`/mission/fire_report` 的去向由 `car_link` 改为 `pos_link`。
- `docs/赛题G_空地协同消防_解读与差距分析.md`：差距表「每秒 1 次坐标上报」标为 ✅ 已跑通；
  资产替换表 `car_serial_bridge → pos_link`；链路图与最小可交付顺序同步。

### 一并纳入的上板修复（v3.2.1 之后、此前未打 tag 的三个提交）

- `fe53c13`：`pos_link/package.xml` 非法 XML；`rclpy` 命名冲突
- `32669c3`：固定 ESP32-S3 目标；补 ESP-IDF 产物忽略规则
- `1e0339e`：v3.2.0 本体（补打 tag `v3.2.0`）

### 未做（留给后续版本）

- `pos_link` 的场地范围校验（越界应丢弃并告警，而不是夹到 int16）
- `PointStamped.header.frame_id` 校验
- `hold_last_on_stale` 默认值（现在 `true`，坐标过期后仍发最后一帧）
- `tcp_connect()` 的 `connect()` 超时
- ESP32 固件 `WIFI_EVENT_STA_DISCONNECTED` 回调里 `vTaskDelay(1000)` 应改为「回调只置标志 + 独立任务重连」
- `src/comm/pos_link` 尚未同步到树莓派 `~/ros2_ws/src/comm/pos_link` 并 `colcon build`

## v3.2.1 - pos_link 方向反转：树莓派 → ESP32-S3 坐标下发

项目要的是**树莓派把坐标发给 ESP32**（树莓派算、ESP32 执行），v3.2.0 归档时写反了
（ESP32 发、树莓派收）。本版把整条链路的方向、角色、文档和固件一起改正。

协议本身**一个字节都没改**：仍是 12 字节定长帧、CRC-16/CCITT-FALSE、
两条参考帧照旧。改的只是「谁发谁收」和传输角色。

### 变更

- **传输角色**：树莓派仍是 TCP **服务端**（`0.0.0.0:5000`），ESP32 仍是主动连上来的
  **客户端**——这点不变，因为 ESP32 的 IP 是 DHCP 分的，树莓派事先不知道它。
  变的是连接建立后**由树莓派往里推帧**，ESP32 只收。
- **`src/comm/pos_link`**（v1.0.0 → **v1.1.0**）
  - `bridge_node.py` 重写：`wifi_bridge` → `pos_link_bridge`；不再监听解析，改为
    **订阅** `input_topic`（默认 `/pos_link/target`，`geometry_msgs/PointStamped`）
    → 按 `send_period_ms` 重采样 → `build_frame()` → `sendall()` 给所有已连接客户端。
  - **坐标来源做成接口**：只订阅一个话题，换源不用改代码。另有
    `hold_last_on_stale`（坐标过期是否继续发最后值，默认 `true`）与
    `stale_warn_s`；坐标超 int16 自动夹值并告警，NaN/Inf 丢弃。
  - `frame.py` 新增 `FrameReader`（增量帧解析，逐字节重同步），给假 ESP32 和
    单元测试共用；`build_frame()`/`parse_frame()` 行为与字节输出完全不变。
  - `test/test_frame.py` 扩到 20 个用例：新增拆包、逐字节喂、背靠背帧、
    垃圾前缀、坏 CRC 后自愈、`0xAA` 跨块等 `FrameReader` 场景。
  - `launch`/`config` 参数改为 `listen_port`、`input_topic`、`send_period_ms`。
- **`firmware/esp32_pos_tx` → `firmware/esp32_pos_rx`**（`project(esp32_pos_rx)`，
  TAG `pos_rx`）：改为接收端——`tcp_connect()` 后逐字节找 `AA 55` 收满 12 字节，
  校验帧头/帧尾/类型/CRC，通过则回调 `on_position(seq, x, y)`（**留给执行机构的钩子**）。
  3 s 接收超时只告警不收线；TCP 断开 1 s 后重连。WiFi 底层（扫描锁 BSSID、
  失联 5 次解锁、`WIFI_AUTH_WPA_PSK` 门槛、`WIFI_PS_NONE`）原样保留。
- **`tools/pos_link_sim.py`**：从「假 ESP32 发包」改为「假 ESP32 收包」——
  连上来收帧、校验、统计好帧/坏帧/序号跳变、断线自动重连。
- **`docs/protocols/D_UAV_ESP32_POS_LINK_v1.0.md`** 重写：方向、角色、时序、
  异常处理表、双端对账表全部按树莓派 → ESP32 更正；新增「坐标源断了怎么办」。
  原 v3.2.0 里 ESP32 → 树莓派 的 1.000 Hz 实测数据**不再适用于本方向**，
  文档里明确标注待上板复核，不拿旧数据充数。
- `deploy/systemd/pos-link.service`：`Description` 与 `ExecStart` 增加
  `input_topic:=/pos_link/target`；注释说明它不产生坐标。

### 迁移

```bash
colcon build --packages-select pos_link
# 树莓派上（坐标源自己也起了之后）
ros2 launch pos_link pos_link.launch.py
# 板上：重新烧 firmware/esp32_pos_rx（旧 esp32_pos_tx 是反方向，必须换）
```

## v3.2.0 - ESP32-S3 坐标链路跑通：树莓派开热点，12 字节定长帧 1 Hz

树莓派用**自带 WiFi 模块开热点当 AP**，ESP32-S3 作 STA 连上来，以 1 Hz 推 12 字节
定长坐标帧，树莓派侧发布成 `/esp32/position`。真机实测 **1.000 Hz、无丢帧**，
桥接进程重启后 ESP32 自动重连。

这条链路解决的是「树莓派怎么和自家的 ESP32 无线说话」这个最底层的问题：
不开热点就得依赖手机热点或路由器，场地里没有；用 DDS 直连又过不了 WiFi 的发现关。
先用最小的 12 字节定长帧把热点、DHCP、重连这些坑趟平，再往上叠 `car_link` 的多字段协议。

### 新增

- **`src/comm/pos_link`**（ament_python）
  - `frame.py` —— 12 字节定长帧的编解码与 CRC-16/CCITT-FALSE（纯标准库，不依赖 ROS）。
  - `bridge_node.py` —— TCP Server（`0.0.0.0:5000`）→ `/esp32/position`
    （`geometry_msgs/PointStamped`）。每客户端一线程、`SO_REUSEADDR`、
    用帧头 `AA 55` 重同步、坏帧退 1 字节重找、序号跳变记账、1 s 看门狗（3 s 无帧告警）。
  - `test/test_frame.py` —— CRC 标准向量（`"123456789" == 0x29B1`）+ 两帧参考字节
    + 往返编解码 + 坏帧头/坏帧尾/坏 CRC/未知类型/长度错误 + int16 边界，**不需要 ROS**。
  - `launch/pos_link.launch.py`、`config/pos_link.yaml`、`README.md`。
- **`firmware/esp32_pos_tx`**（ESP-IDF v5.5.3，目标 `esp32s3`）
  - 扫描一次锁定 AP 的 BSSID 与信道（省掉每次开机的全信道扫描）；
    **连失 5 次自动解锁重新扫描** —— 否则热点换了信道就永远连不上。
  - `WIFI_PS_NONE`（1 Hz 的数据量下省电没有意义，但省电模式会拉长重传超时）。
  - 断线等 1 s 重连，**不在 WiFi 事件回调里死循环**。
- **`docs/protocols/D_UAV_ESP32_POS_LINK_v1.0.md`** —— 拓扑、帧格式、时序、
  异常处理、**双端对账表**、实测数据。
- **`deploy/systemd/pos-link.service`** —— 开机自启，`StartLimitIntervalSec=0`
  （否则端口冲突重启 5 次就被钉死在 failed）。
- **`tools/pos_link_sim.py`** —— 假 ESP32，按 1 Hz 发包；不 import `pos_link.frame`，
  没 `colcon build` 也能跑。

### 踩过的坑（供以后查）

- **`WIFI_REASON_NO_AP_FOUND_IN_AUTHMODE_THRESHOLD`（211）**，连续 11 次，全程没有
  一次 `init -> auth`。根因不在信号、不在信道、不在密码：NetworkManager 生成的 AP
  同时通告 WPA(v1) 和 WPA2，ESP32 把该热点归为 `WPA_PSK`（扫描结果 `auth=2`、
  `pair=5`(TKIP+CCMP)、`group=3`(TKIP)），而固件门槛是 `WPA2_PSK`。
  诊断的关键一步是**把扫描结果打印出来**，而不是继续猜。
- **`WIFI_AUTH_OPEN` 不能当"关掉门槛"用**：密码 ≥8 位时 ESP-IDF 会静默把 OPEN 门槛
  提升成 WPA2，日志里能看到 `authmode threshold changes from OPEN to WPA2`。
  真要放宽，写 `WIFI_AUTH_WPA_PSK`。
- **开热点不需要 `hostapd`**：NetworkManager 1.46 + `dnsmasq-base` 就够。
  计划里原本是 hostapd + dnsmasq + 三个自建 systemd 单元，实测发现 NM 已经管着 wlan0，
  装了 hostapd 反而有被误启动抢网卡的风险 —— 全部砍掉，换成一条 `nmcli` profile。
- **Windows 上 `ping` 不通但 SSH 通**：代理软件的 TUN 虚拟网卡会拦 ICMP，
  判断连通性要用 `Test-NetConnection <ip> -Port 22`。
- **切 AP 后树莓派没有外网**：默认路由被热点接管。这不影响本链路（ROS 2 本地通信走
  loopback），但**会丢掉 NTP**，长时间跑日志时间会漂，rosbag 时间对齐要注意。

### 参数与端口

| 项 | 值 |
|---|---|
| SSID / 密码 | `PiLink` / `raspberry123`（WPA2-PSK，2.4 GHz 信道 6） |
| 树莓派 AP | `192.168.50.1/24`，DHCP 池 `192.168.50.10–254` |
| TCP 端口 | `5000` |
| 帧 | 12 字节定长，`AA 55 / 01 / seq / x(int16) / y(int16) / CRC16 / 0D 0A` |
| 频率 | 1 Hz |

> 与 `car_link` 的 9000 端口、`AA 55` **变长**帧是两条独立链路，协议不通用，别混。

## v3.1.0 - 飞控链路改走 MAVLink：`px4_offboard` 换成 Python，只读节点可运行

uXRCE-DDS 那条路走到头了。实测飞控固定向外灌 27 条话题、约 **35 KB/s**，
而 CH340 这条线在 115200 上物理上限只有 **11.5 KB/s**，460800 更是**一条数据都收不到**
（换波特率不解决，因为发送量由固件决定、我们改不了）。
改 MAVLink 后按需点名，**6.5 KB/s 就拿到 25 Hz 位置**，115200 只用了 57%。

### 传输层的三个硬结论（都是真机实测）

- **`SET_MESSAGE_INTERVAL(244)` 在 PX4 1.17 上回 `UNSUPPORTED`**（命令似乎没进 mavlink
  接收机那个分支；源码里该分支失败只会返回 `FAILED`，不可能是 `UNSUPPORTED`）。
  而 **`REQUEST_MESSAGE(512)` 回 `ACCEPTED` 且每次都能拉出一条** ⇒ 用「定时点名」
  代替「设置流频率」，频率完全由我们自己控。
- **实测点名频率**：`LOCAL_POSITION_NED` 目标 25 Hz → 实到 **24.60 Hz**；
  `ESTIMATOR_STATUS` 2.00、`EXTENDED_SYS_STATE` 2.07、`HEARTBEAT` 2.13。
  总流量 **下行 4236 B/s + 上行 2383 B/s**。
- ★ **MAVLink 路线上没有 `OffboardControlMode`**：设定点流本身就是心跳。
  `SET_POSITION_TARGET_LOCAL_NED` 以 ≥2 Hz 持续发才算 offboard 存活，
  停发超过 `COM_OF_LOSS_T`（默认 1 s）就退出。写上行时别去找 `OffboardControlMode`。

### `px4_offboard` 从 ament_cmake 改为 ament_python

理由：这台机器**没有 C++ 工具链**（`g++`/`cmake` 全无），那 12 个 gtest 从来没跑过；
而 Python 版的两套测试是**实跑通过**的。而且一份实现比两份好 —— C++ 换算库和
Python 节点各存一份数学，迟早漂移。

- **`mavlink_codec.py`** —— 零依赖 MAVLink v1 编解码（只用标准库）。
  树莓派上没有 `pip3`、PyPI 也不一定连得上，而这里只需要十几条消息，
  手工组帧的字节已用 pymavlink 参考帧**逐字节核对**。
- **`frames.py`** —— ENU/FLU ↔ NED/FRD 换算，纯标准库、不依赖 ROS。
- **`px4_node.py`** —— **只读**节点：定时点名 32/30/245/230 → 整理成 `/flight/status`。
  **不发任何控制量**，可以在装桨、通电的飞机上放心跑。串口读写放独立线程，
  掉线自动重连。
- **`config/px4_offboard.yaml`** + **`launch/px4_offboard.launch.py`** —— 串口设备名与
  波特率都是参数；`baud` **必须等于飞控 `SER_TEL3_BAUD`**，不一致时一个字节都收不到且不报错。
- **C++ 骨架移入 `archive/legacy_v2_cpp_frame_transforms/`**（含 `frame_transforms.*`、
  `qos_profiles.hpp`、12 组 gtest、原 `CMakeLists.txt`），附 README 说明为什么归档
  以及怎么取回。**没有删任何东西**。

### 测试（本机实跑，不依赖 ROS）

```
test/test_mavlink_codec.py    18/18 通过
test/test_frames.py           16/16 通过
```

`test_mavlink_codec.py` 里有三个 **GOLDEN 参考帧**（pymavlink 生成、已被 PX4 接受，
分别是 `HEARTBEAT`、`COMMAND_LONG(244)`、`PARAM_REQUEST_READ`），组帧必须逐字节相等。
还包括：v2 帧头 10 字节、坏 CRC 丢弃后仍能继续解析、3 字节分片、垃圾前缀重同步、
`PARAM_VALUE` 整数还原（`SYS_AUTOSTART` 4001）。

`test_frames.py` 里最关键的是 `test_body_vector_world_consistency`：
把机体速度先转 FRD 再按姿态转到世界，必须等于「先按地图姿态转到世界再按世界法则转换」。
**两条法则若不是同源，这条必挂** —— 这是「前后左右整体转 90°」那类炸机的守门员。

### 顺带记下的两个协议坑

- **v2 帧头是 10 字节**（带签名再 +13）。写成 12 会让载荷整体错位 2 字节，
  表现是「所有参数都读成 0」。
- **PX4 把整数参数的位模式当 float 传**，`PARAM_VALUE` 要按 `param_type` 还原，
  否则 `SYS_AUTOSTART=4001` 读出来是 `0.0000`。

## v3.0.1 - 通信协议落实：高度下发、两个联调工具、双 CH340 的坑

协议 v1 里三个悬而未决的问题已由实测/确认关闭，并补上两个可直接跑的联调工具。

### 协议增补（`docs/通信协议设计_v1.md`）

- **新增链路 A 的 `0x03 CMD_SET_HEIGHT`（Pi → K230，10 Hz）**：K230 把像素偏差换成地面 cm
  要乘以高度，以前飞控不报高度只能用固定值，现在由 Pi 把 EKF 的 `dist_bottom`（优先）或
  `LOCAL_POSITION_NED.z` 推下去。高度失效时发 `valid=0`，K230 退回固定值并置 `HEIGHT_FIXED`。
- **`VISION_STATE.flags` 扩到 bit6**：新增 `HEIGHT_FIXED`(bit5)、`OVER_RATE`(bit6) 两个降级位。
- **K230 接入改成两阶段**：现在 GPIO UART `/dev/ttyAMA0`，之后改 CH340 USB `/dev/k230`；
  设备名必须是 launch 参数，换线不改代码。
- **新增 §9「两个 CH340 的坑」**：飞控与 K230 都是 `1a86:7523` 且都无序列号，只能靠
  `ENV{ID_PATH}` 区分；插反不报错、只会让两个软链互换。附 udev 模板、三条操作纪律与自检办法。
- Q1–Q4 状态改为「已定」，Q3（K230 能否稳 30 Hz）标注为**未实测**，给了实测判据。

### 工具（`tools/`）

- **新增 `tools/k230_rate_probe.py`**：解析 `VISION_STATE` 统计真实帧率、帧间隔中位数/p95/最大与
  首几帧解码，按「平均 ≥20 Hz 且 p95 <80 ms」给结论。顺带能识别「这个口上是 MAVLink 帧」，
  用来判断两条 CH340 有没有插反。
- **新增 `tools/car_link_sim.py`**：假消防车 TCP Client。解码全部下行帧，并**自己按收到的位置点
  独立累加航程**，与 Pi 发的 `MILEAGE` 对比 —— 直接验证赛题要求的「车上显示累计航程」两边一致。
- **`tools/proto_selftest.py` 扩到 33 项**：补 `CMD_SET_HEIGHT`、`MILEAGE`、`MISSION_STATE`
  编解码与 `HEIGHT_FIXED`/`OVER_RATE` 两个标志位，全部通过（CRC 向量仍为 `0x2E0E`）。

### 文档

- `src/perception/k230_bridge/README.md`、`src/comm/car_link/README.md` 由「格式待定」
  改为指向已定稿协议 + 帧表 + 联调命令。

## v3.0.0 - 按 2023 电赛 G 题《空地协同智能消防》重构

**这是一次破坏性结构调整**：旧赛题（D 题 / 凌霄飞控 / 自定义串口 V2）整套工程退出构建，但**没有从 git 历史里删除**。

### 归档（移入 `archive/legacy_2023_uav/`，不再参与 `colcon build`）

- `flight_controller_bridge`（自定义串口 V2 协议 + 凌霄飞控）
- `camera_serial_bridge`（旧树莓派 USB 摄像头串口桥）
- `car_serial_bridge`（旧蓝牙串口小车桥）
- `gcs_serial_bridge`（旧地面站蓝牙链路）
- `waypoint_manager`（旧 D 题任务层）
- `csm` + `ros2_laser_scan_matcher`（已确认死代码，会与 Cartographer 抢 `odom`）
- `zips/` 下 5 个游离压缩包
- `uav_bringup_launch/`：旧的 `full_system.launch.py`、`.orig` 与配套测试

### 重新分组（**包名一律不变**，包内引用零改动）

```
src/
  interfaces/    uav_interfaces
  localization/  LSLIDAR_X_ROS2-20240228 / cartographer_config / map_coordinate_provider
  perception/    k230_bridge        ← 新增骨架
  control/       position_pid_controller
  flight/        px4_offboard
  mission/       competition_g      ← 新增骨架
  comm/          car_link           ← 新增骨架
  recorder/      flight_data_recorder
  bringup/       uav_bringup
```

### 新增

- `src/perception/k230_bridge`（v0.1.0 骨架）：K230 庐山派下视相机桥。红点检测与视觉导航**全部由队友在 K230 上实现**，本包只接结论与状态标志位，树莓派不处理图像。
- `src/mission/competition_g`（v0.1.0 骨架）：G 题任务层。含蛇形航线规划结论（y = 4/12/20/28/36 dm，航程 272 dm）与任务状态机设计。
- `src/comm/car_link`（v0.1.0 骨架）：树莓派开热点作 AP + TCP Server，ESP32-S3 小车作 Client；按赛题要求 1 Hz 上报场地坐标。
- `src/bringup/uav_bringup/launch/competition_g.launch.py`：只拉起真实存在且已实测的节点（雷达 → Cartographer → 坐标 → PID → 记录），飞控/K230/任务/小车四处留注释占位。
- `docs/赛题G_空地协同消防_解读与差距分析.md`：题目逐条解读、评分拆解、航线与时间预算、四个现场风险（安全网对雷达是否透明 / SLAM↔场地坐标标定 / 60° 遮光罩可见性 / 自由落体投放）、新旧资产对照、分工与待确认清单。
- `src/README.md`：新目录结构、全链路图、三条铁律。

### 改动

- `uav_bringup` 升到 v2.0.0：`package.xml` 去掉全部已归档包依赖；`CMakeLists.txt` 移除指向旧 launch 的 pytest。
- `VERSION` → `v3.0.0`；`VERSIONS.md` 增加 `v3.x` 版本线与留痕。

### 保留（一行未改）

`lslidar_driver`、`lslidar_msgs`、`cartographer_config`、`map_coordinate_provider`、`position_pid_controller`、`flight_data_recorder`、`uav_interfaces`、`px4_offboard`。

### 为什么改传输层

实测：uXRCE-DDS 在 115200 下飞控固定上行约 **35 KB/s**，而线路只有 11.5 KB/s，
导致 `vehicle_attitude` 实测 1.2 Hz（应 100+）、`vehicle_local_position` 0.79 Hz（应 50）。
改用 MAVLink 按需轮询后：**`LOCAL_POSITION_NED` 稳定 24.6 Hz，总流量 6.5 KB/s**。
细节见赛题文档第六节。

## v2.0.0 - PX4 迁移脚手架

**旧工程零改动**：`src/` 下原有 14 个包一行未改，只**新增**了一个包和一个脚本。这一版没有任何可执行节点，也没有接进 `full_system.launch.py`，所以对现有系统没有任何运行影响。

- 新增 `src/px4_offboard/`（v2.0.0）：ENU/FLU ↔ NED/FRD 坐标换算库、PX4 专用 QoS 助手（`BEST_EFFORT` + `TRANSIENT_LOCAL`）、以及两者交叉校验的 12 组 gtest。
- ★ 姿态换算采用 **两次显式 Hamilton 四元数积** `NED_ENU_Q ⊗ q ⊗ AIRCRAFT_BASELINK_Q`（与 `px4_ros_com` 逐字一致），**刻意不用闭式**——本项目验证期手工推导闭式曾连续推错三次。
- ★ 新增 `BodyVectorWorldConsistency` 测试：2 万组随机位姿上验证"姿态换算法则"与"机体矢量换算法则"互相自洽，两条法则若非同源会立刻失败。
- 新增 `tools/setup_px4_msgs.sh`：按分支拉取 `px4_msgs`（默认 `release/1.17`，校验 sha `86d8239e…`）。**`px4_msgs` 不入库**，`.gitignore` 已排除 `src/px4_msgs/`。
- 无本地 C++ 编译器，故把 `frame_transforms.cpp` 逐行转写为临时 Python 镜像跑同一套断言：**22 项全部 PASS，最大误差 7.6e-15**（gtest 容差 1e-9）。C++ 编译层面的验证仍需在树莓派上 `colcon test`。
- 本版同样**只增加文件，不修改旧工程**，`git checkout v1.2.0` 可回到"还没碰 PX4"的状态。

## v1.2.0 - 迁移前冻结基线

**本版零代码改动**：`src/` 下没有任何文件被修改，改动全部在文档与工具脚本。目的是留下一个"还没碰 PX4"的可回退点。

- 新增 `docs/PX4伴飞工程计划书.md`（19 节，决策与施工计划）。
- 新增 `docs/PX4树莓派伴飞实战路线.md`（参数/命令/硬件坑查询手册）。
- 新增 `docs/M1_操作手册_派能读飞控.md`（照着敲的 M1 逐步手册）。
- 新增 `docs/PX4学习记录总结_至2026-10-06.md`（早期学习记录并入仓库）。
- 新增 `tools/verify_frames.py`：ENU/FLU → NED/FRD 坐标换算的随机位姿交叉校验脚本。
- 对 `docs/px4_migration_analysis_flight_controller_bridge.md`（仓库原有旧分析）做勘误：纠正 `/fmu/in/vehicle_odometry` 这个不存在的话题、心跳频率口径、串级 PID 的定性，正文前加入更正说明。
- 逐字核实 PX4 v1.17.0 源码后回填：DDS 话题白名单、`EKF2_HGT_REF`、commander 安全参数（`COM_RC_OVERRIDE` 必须改为 3）、`mc_pos_control` / land detector 参数。
- `VERSIONS.md` 增加 `v1.x` / `v2.x` 版本线划分与留痕规则。

## v1.1 - 2026-07-29

- 增加 D 题任务管理流程：起飞悬停、向左横移、向前追逐和视觉辅助阶段。
- PID 支持固定目标控制及视觉相对位移控制。
- 增加全系统 bringup 与开机自启入口。
- 完成树莓派、雷达、Cartographer、PID、串口和飞控联合测试。
- 偏航 PID 初步校准为较温和的 P 控制，保留后续实飞微调空间。
- 将测试报告与 rosbag 统一整理到 `ros2_ws/logs/`。

## v1.0

- 建立雷达驱动、二维建图、地图坐标、航点、PID 和飞控串口控制基础链路。
