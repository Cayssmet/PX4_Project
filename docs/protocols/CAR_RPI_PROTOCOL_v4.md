# 树莓派 ↔ 消防车（ESP32-P4 + ESP32-C6）通信协议 v4（权威规范）

> **状态**：FROZEN v4.0（2026-12-05，树莓派 ↔ ESP32-C6 真机双向 TCP 实测通关）  
> **适用代码**：
> - 树莓派侧：`src/comm/pos_link/`（v2.0.0，86/86 `pytest` 通过）
> - ESP32-C6 透传桥（已实测固件）：`firmware/esp32c6_pos_bridge/`
> - 小车端待对齐工程：`car/c6_bridge/`、`car/p4_car/`（改造清单见 [`car/PROTOCOL_V4_TODO.md`](../../car/PROTOCOL_V4_TODO.md)）
> - ROS 2 消息定义：`uav_interfaces/msg/CarCommand.msg`、`MissionStatus.msg`（已上派实编）
>
> **替代说明**：本文件替代旧版单向协议 [`D_UAV_ESP32_POS_LINK_v1.0.md`](./D_UAV_ESP32_POS_LINK_v1.0.md) 与 `docs/通信协议设计_v1.md` §3。  
> **安全红线**：本协议**严禁定义、发送或解析任何急停（E-stop）或立即降落（LAND）指令**；现场紧急接管一律走飞手遥控器硬链路（`COM_RC_OVERRIDE=3` / Kill 开关）。

---

## 1. 拓扑结构与三端分工

```text
树莓派 5 (Ubuntu 24.04 + ROS 2 Jazzy)
  wlan0 热点 AP: SSID=PiLink, IP=192.168.50.1/24
  pos_link_bridge (TCP Server 0.0.0.0:5000)
        │  ▲  WiFi 2.4 GHz · TCP 长连接（12 字节定长双向二进制帧）
        ▼  │  TCP_NODELAY=1, SO_KEEPALIVE=1
ESP32-C6 (WiFi STA, DHCP 192.168.50.x, TCP Client)
  纯字节透明转发（不解析协议、不补 '\n'、不改字节）
        │  ▲  UART1: C6 TX=GPIO4 / RX=GPIO5 ↔ P4 RX=IO23 / TX=IO16
        ▼  │  115200 8N1, 无流控, 3.3 V TTL, 共地
ESP32-P4 (WT9932P4-TINY 消防车主控)
  解析 12B 二进制帧 · 2.4" LCD 显示坐标/航迹/航程/状态
  按键选任务并上行 0x10 启动 · 收到 0x02 火源后导航灭火返站
```

### 为什么这样分层
1. **树莓派做 AP + TCP Server**：树莓派在 `PiLink` 热点内固定为 `192.168.50.1:5000`，小车重启或烧录固件不会打断树莓派网络；TCP 保证 `FIRE_POS` 和 `MISSION_START` 可靠有序到达，且调试笔记本可同时连 `PiLink` 抓包/联调。
2. **ESP32-C6 坚持纯字节透传**：C6 不认识业务帧类型，不做二进制 ↔ 文本翻译。未来扩展帧类型或字段，**只需修改树莓派 `pos_link` 与 P4 `link.c` 两端**，C6 固件零改动。

---

## 2. 网络与串口参数

### 2.1 WiFi 与 TCP 参数（树莓派 ↔ ESP32-C6）

| 项 | 值 | 说明 |
| :--- | :--- | :--- |
| SSID | `PiLink` | 树莓派 NetworkManager 热点（`wlan0`） |
| 密码 | `raspberry123` | WPA2-PSK；C6 必须显式设 `threshold.authmode = WIFI_AUTH_WPA_PSK` |
| 信道 | 6（默认，现场可换 1/11） | **注意与飞控 2.4 GHz 遥控器接收机天线拉开物理距离**（见 §7.3） |
| 树莓派 IP / 端口 | `192.168.50.1:5000` | `pos_link.yaml` `listen_port: 5000` |
| 传输特性 | TCP 长连接 | 双端开启 `TCP_NODELAY` 与 `SO_KEEPALIVE`；C6 侧 `esp_wifi_set_ps(WIFI_PS_NONE)` |
| 断线重连 | C6 独立任务退避重连 | 禁止在 WiFi 事件回调内调用 `vTaskDelay()` |

### 2.2 板间串口参数（ESP32-C6 ↔ ESP32-P4）

| 项 | 值 | 说明 |
| :--- | :--- | :--- |
| 端口 | `UART1`（两端均为 `UART_NUM_1`） | 115200 bps, 8N1, 无流控 |
| 引脚 | `C6 GPIO4 (TX) → P4 IO23 (RX)`<br>`C6 GPIO5 (RX) ← P4 IO16 (TX)` | 交叉直连，**短粗共地** |
| P4 驱动缓冲 | RX `2048 B` / TX `512 B` | P4 现行代码 TX 缓冲为 `0`，**必须改为 `512`** 才能上行发 `0x10` |
| 链路超时判定 | P4 侧 `LINK_TIMEOUT_MS = 3000` | 树莓派 1 Hz 保活；1.5 s 在 WiFi 重传时易误报断链 |

---

## 3. 12 字节定长帧封装与校验

### 3.1 字节布局（固定 12 字节，全部小端）

| 偏移 | 长度 | 字段 | 类型 | 说明 |
| :---: | :---: | :--- | :--- | :--- |
| `0..1` | 2 B | `HEAD` | 固定 | `0xAA 0x55` |
| `2` | 1 B | `TYPE` | `uint8` | 消息类型（见 §4） |
| `3` | 1 B | `seq` | `uint8` | 序号 `0..255` 循环递增（用于丢帧统计与上行去重） |
| `4..5` | 2 B | `p1` | `int16` LE | 负载 1（低字节在前） |
| `6..7` | 2 B | `p2` | `int16` LE | 负载 2（低字节在前） |
| `8..9` | 2 B | `crc16` | `uint16` LE | **CRC-16/CCITT-FALSE**，覆盖前 8 字节 `[0..7]`（含 `HEAD`） |
| `10..11` | 2 B | `TAIL` | 固定 | `0x0D 0x0A` |

> **与 K230 链路的差异提示**：本链路为 12B 定长帧，CRC 覆盖 **`[0..7]`（含 `0xAA 0x55` 帧头）**；而 K230 链路（`K230_RPI_PROTOCOL_v4.md`）为变长帧，CRC 覆盖 `VER..PAYLOAD`（不含帧头）。两条链路使用相同的 CRC-16/CCITT-FALSE 多项式，但覆盖区间不同，切勿混用解析器。

### 3.2 流解析与防吞帧重同步规则

1. 在字节流中查找帧头 `0xAA 0x55`；若缓冲区无 `0xAA 0x55`，仅保留最后 1 字节（防止 `0xAA` 跨包切分）。
2. 收满 12 字节后依次校验：`frame[10..11] == 0x0D 0x0A` → `TYPE` 在允许集合内 → `crc16(frame[0..7]) == u16_le(frame[8..9])`。
3. **防吞帧铁律**：若上述任一项校验失败，**只移出前 2 字节（假帧头）**，再重新搜索下一个 `0xAA 0x55`；严禁整段丢弃 12 字节（否则紧邻假 `AA 55` 的真帧会被一起吞掉）。

### 3.3 CRC-16/CCITT-FALSE 参考实现

参数：`poly = 0x1021`，`init = 0xFFFF`，无输入/输出反射，无异或输出。标准校验向量：`"123456789"` → `0x29B1`。

```c
// C99（适用于 ESP32-P4 / ESP32-C6）
static uint16_t crc16_ccitt(const uint8_t *data, size_t len) {
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < len; i++) {
        crc ^= (uint16_t)data[i] << 8;
        for (int b = 0; b < 8; b++) {
            crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021)
                                 : (uint16_t)(crc << 1);
        }
    }
    return crc;
}
```

---

## 4. 消息类型与字段定义

### 4.1 帧类型总表（当前冻结 4 类 + 预留扩展位）

| 方向 | `TYPE` | 名称 | `p1` (`int16`) | `p2` (`int16`) | 触发与频率 | 状态 |
| :--- | :---: | :--- | :--- | :--- | :--- | :---: |
| 派 → 车 | `0x01` | `UAV_POS` | `x_cm`（场地 X，cm） | `y_cm`（场地 Y，cm） | 1 Hz | ✅ 已实测 |
| 派 → 车 | `0x02` | `FIRE_POS` | `fire_x_cm`（火源 X，cm） | `fire_y_cm`（火源 Y，cm） | 投放后连发 **5 帧**（间隔 200 ms） | ✅ 已实测 |
| 派 → 车 | `0x03` | `UAV_STATE` | `state_code`（`0..10`） | 低字节 `active_mission_id` \| 高字节 `flags` | 状态跳变即发 + **1 Hz 保活** | ✅ 已实测 |
| 车 → 派 | `0x10` | `MISSION_START` | `mission_id`（`1..5`） | 固定魔数 `0x5A5A` | 按键确认启动时**连发 3 帧相同 `seq`** | ✅ 已实测 |
| 车 → 派 | `0x11` | `CAR_STATE` *(预留)* | `car_state`（见 §8.1） | `last_fire_seq`（或 flags） | 预留扩展，当前版本未启用 | ⏳ 预留 |

> **方向白名单安全机制**：树莓派 `pos_link` 接收线程只允许 `allowed_types = {0x10}`，任何未知类型或非法的急停/降落帧在解析层直接丢弃。

### 4.2 `0x01 UAV_POS` —— 无人机实时场地坐标
- **单位与坐标系**：与赛题及 `car/p4_car/main/nav_map.h` 完全一致——巡防区 `48 dm × 40 dm`，左下角原点 `(0, 0)`，X 向右、Y 向上；传输单位为 **cm**（`x ∈ [0, 480]`，`y ∈ [0, 400]`），P4 收到直接 `/ 10.0f` 转为 `float dm`（精度 0.1 dm = 1 cm）。
- **起飞点偏置**：起降区 H 为左下角 `7 dm × 7 dm` 黑块，中心 `(0.35 m, 0.35 m) = (35 cm, 35 cm)`。树莓派上游负责把 Cartographer `odom` 加上刚体偏置 `(origin_x=0.35 m, origin_y=0.35 m)` 转为场地坐标再送入 `pos_link`。
- **边界保护（树莓派侧 `pos_link`）**：
  - 坐标在 `[0, 480] × [0, 400]` 内 → 原样发送；
  - 超出边界但在容差 `±30 cm` 内 → 夹紧到边界并发送；
  - 超出 `±30 cm` 或 `NaN/Inf` → 整帧拒绝并告警（绝不发送离谱坐标）。
- **累计航程归属**：由 **P4 本地累加**（相邻 `UAV_POS` 位移 > `0.3 dm` 才计入，防悬停噪声堆叠；当车端发出新 `MISSION_START` 或 `UAV_STATE` 跳入 `STATE_TAKEOFF(2)` 时清零）。

### 4.3 `0x02 FIRE_POS` —— 火源场地坐标
- 无人机完成 10 dm 悬停 3 s 并经 K230 投放灭火包后，任务层发布 `/mission/fire_target`（场地坐标，单位 m）。
- `pos_link` 校验边界后立即发第 1 帧，随后每 200 ms 补发 1 帧，共 **5 帧**（防 WiFi 瞬断丢包）。
- **车端去重建议**：P4 收到 `0x02` 后，对与上一帧距离 `< 0.2 dm` 且间隔 `< 3 s` 的重复帧去重，确保只触发 1 次 `nav_approach_and_aim()`。

### 4.4 `0x03 UAV_STATE` —— 无人机状态快照与保活
- 状态跳变时立即发送，并按 **1 Hz** 持续保活（替代旧版 `PING/PONG`；P4 收到任意合法下行帧均刷新 `s_last_rx`）。
- 即使尚未收到 `/mission/status`，树莓派默认以 `(state=0, mission=0, flags=0)` 发送 1 Hz 保活帧（`send_idle_state_heartbeat: true`），确保上电后车端屏幕立刻亮起 `LINK OK`。

**`p1 = state_code` 枚举（严格对齐 `uav_interfaces/msg/MissionStatus.msg`）**：

| 值 | 常量名 | 含义 |
| :---: | :--- | :--- |
| `0` | `STATE_IDLE` | 空闲 / EV 未就绪 |
| `1` | `STATE_READY` | EV 健康，可接收小车一键启动 |
| `2` | `STATE_TAKEOFF` | 自动解锁与起飞中 |
| `3` | `STATE_PATROL` | 蛇形巡逻 / 调试航点执行中 |
| `4` | `STATE_FIRE_APPROACH` | 发现火源，接近 ≤5 dm |
| `5` | `STATE_FIRE_DESCEND_HOLD` | 对准火源，降至 10 dm 稳停 3 s |
| `6` | `STATE_FIRE_DROP` | 下发 `CMD_DROP` 授权投放并上报火源 |
| `7` | `STATE_RETURN_HOME` | 返航回起降点 H |
| `8` | `STATE_LANDING` | 降落与上锁中 |
| `9` | `STATE_DONE` | 任务完成 |
| `10` | `STATE_ABORTED` | 人工接管熔断 / 异常中止 |

**`p2` 拆包规则（注意避免符号扩展！）**：

```c
uint16_t u16 = (uint16_t)p2;                 // 必须先转 uint16_t
uint8_t active_mission_id = u16 & 0xFF;      // 低 8 位：当前运行的任务号（0=无）
uint8_t flags             = (u16 >> 8) & 0xFF; // 高 8 位：状态位掩码
```

**`flags` 位掩码（严格对齐 `MissionStatus.msg`）**：

| 位 | 掩码 | 常量名 | 含义 |
| :---: | :---: | :--- | :--- |
| bit0 | `0x01` | `FLAG_EV_READY` | 雷达 SLAM EV 融合健康 |
| bit1 | `0x02` | `FLAG_ARMED` | 飞控已解锁 |
| bit2 | `0x04` | `FLAG_FIRE_FOUND` | 已确认火源 |
| bit3 | `0x08` | `FLAG_DROPPED` | 灭火包已投放 |
| bit4 | `0x10` | `FLAG_MANUAL_OVERRIDE` | 飞手已接管并触发永久熔断 |
| bit5..7 | — | 保留 | 填 0 |

### 4.5 `0x10 MISSION_START` —— 小车一键启动任务
- `p1 = mission_id`（有效范围 `1..5`），`p2 = 0x5A5A`（固定魔数，防串口/网络乱码误触发起飞）。
- 车端按下确认键时，用**相同 `seq` 连发 3 帧**（间隔 50–100 ms）；树莓派 `CarCommandFilter` 按 `(seq, mission_id)` 在 **3.0 s 窗口内去重**，只发布 1 条 `/car/mission_cmd`。
- 启动确认（ACK）：无需单独 ACK 帧，车端观察下行的 `0x03 UAV_STATE`，当 `active_mission_id == selected_id` 且 `state_code >= 2` 时即表示无人机已响应启动。

**`mission_id` 定义（严格对齐 `uav_interfaces/msg/CarCommand.msg`）**：

| `mission_id` | 名称 | 说明 | 当前实现状态 |
| :---: | :--- | :--- | :--- |
| `1` | 基本部分 | 18 dm 蛇形全覆盖巡逻 + 1 Hz 坐标上报 + 返航降落 H | 待 `T-007` 接入 |
| `2` | 发挥部分 | 18 dm 巡逻 + 火源确认 + 10 dm 悬停 3 s 投放 + 报火源 + 断点续飞 + 返航降落 | 待 `T-007` 接入 |
| `3` | 调试 A（`hover`） | 原地起飞（默认 12 dm）悬停 10 s 垂直降落 | ✅ `offboard_test_node` 已支持 |
| `4` | 调试 B（`box`） | 小方框短航线验证后返航降落 | ✅ `offboard_test_node` 已支持 |
| `5` | 调试 C（视觉投放） | 原地起飞 + K230 视觉对准 + 10 dm 悬停 3 s 投放单项测试 | 待 `T-007` 接入 |
| `6` | *(预留)* 调试直线（`line`） | 如需小车一键触发直线往返验证，见 §8.2 | ⏳ 预留 |

---

## 5. ROS 2 话题与 `pos_link` 映射表

| 方向 | ROS 2 话题 | 消息类型 | 单位 | 映射协议帧 |
| :--- | :--- | :--- | :--- | :--- |
| 订阅 | `/field/current_pose` | `geometry_msgs/PoseStamped` | 米 (`m`) | → `0x01 UAV_POS`（×100 转 cm，1 Hz） |
| 订阅 | `/pos_link/target` *(兼容旧手敲)* | `geometry_msgs/PointStamped` | `cm`（可配） | → `0x01 UAV_POS` |
| 订阅 | `/mission/fire_target` | `geometry_msgs/PointStamped` | 米 (`m`) | → `0x02 FIRE_POS`（×100 转 cm，5 帧 × 200 ms） |
| 订阅 | `/mission/status` | `uav_interfaces/MissionStatus` | 枚举/掩码 | → `0x03 UAV_STATE`（跳变即发 + 1 Hz） |
| 发布 | `/car/mission_cmd` | `uav_interfaces/CarCommand` | 整数 | ← `0x10 MISSION_START`（去重后发布） |

> **当前项目进度提醒（2026-12-05）**：`map_coordinate_provider` 目前仅发布 `/map/current_pose`（odom 系），尚未加上起飞点偏置 `(0.35, 0.35) m` 输出 `/field/current_pose`；在补齐该节点前，实飞联调可用 `/pos_link/target` 手动注入或待 `T-007` 补齐偏置发布。

---

## 6. 实测校验向量（由 `pos_link/frame.py` 生成并往返核验）

任何一端（树莓派 / C6 / P4）实现编解码后，必须逐字节核对以下 8 条正向帧：

```text
# 1. 0x01 UAV_POS  (x=100, y=200, seq=0, 历史 REF_A 兼容向量)
AA 55 01 00 64 00 C8 00 E5 FC 0D 0A

# 2. 0x01 UAV_POS  (x=125, y=85, seq=0)
AA 55 01 00 7D 00 55 00 82 7A 0D 0A

# 3. 0x02 FIRE_POS (x=230, y=310, seq=1)
AA 55 02 01 E6 00 36 01 EB 88 0D 0A

# 4. 0x03 UAV_STATE (state=1 READY, mission=0, flags=0x01 EV_READY, seq=2)
AA 55 03 02 01 00 00 01 6D 59 0D 0A

# 5. 0x03 UAV_STATE (state=6 FIRE_DROP, mission=2, flags=0x0F, seq=3)
AA 55 03 03 06 00 02 0F BD 25 0D 0A

# 6. 0x03 UAV_STATE (state=10 ABORTED, mission=2, flags=0x13 OVERRIDE|ARMED|EV, seq=4)
AA 55 03 04 0A 00 02 13 E6 DE 0D 0A

# 7. 0x10 MISSION_START (mission_id=1, magic=0x5A5A, seq=0)
AA 55 10 00 01 00 5A 5A 60 C3 0D 0A

# 8. 0x10 MISSION_START (mission_id=2, magic=0x5A5A, seq=0)
AA 55 10 00 02 00 5A 5A BC 58 0D 0A
```

**负向必测用例（必须全部拒收）**：
- 坏 CRC：`AA 55 10 00 02 00 5A 5A 00 00 0D 0A` → 拒收，流解析器只丢前 2 字节。
- 错误魔数：`0x10` 且 `p2 != 0x5A5A` → 拒收。
- 越界任务号：`0x10` 且 `p1 = 0` 或 `p1 = 6` → 拒收。
- 假帧头粘包：`AA 55 FF FF` + 合法 12B 帧 → 丢弃前 2 字节假帧头后完整解出后续真帧。

---

## 7. 硬件接线、已踩坑项与 5 分钟免飞联调

### 7.1 硬件供电与共地
1. **C6 独立 3.3 V 稳压**：ESP32-C6 WiFi 发射峰值电流约 **350 mA**，禁止从 P4 板载小 LDO 偷电（底盘电机启动拉低电压会导致 C6 棕断重启），必须用独立 ≥1 A 的 5V→3.3V 模块并加 100 μF 退耦电容。
2. **短粗共地**：P4 与 C6 的 `GND` 直接短粗连接；UART1 交叉接线 `C6 GPIO4 (TX) → P4 IO23 (RX)`、`C6 GPIO5 (RX) ← P4 IO16 (TX)`。

### 7.2 ESP32-C6 改造必避的 4 个坑
1. 必须删除旧 `car/c6_bridge` 中自动补 `\n` 的代码，改为纯字节透传。
2. 必须显式配置 `threshold.authmode = WIFI_AUTH_WPA_PSK`（否则连 NetworkManager 热点 `PiLink` 会因 `reason=211` 认证失败）。
3. 必须关闭 WiFi 省电（`esp_wifi_set_ps(WIFI_PS_NONE)`）并开启 `TCP_NODELAY`、`SO_KEEPALIVE`。
4. 禁止在 WiFi 事件回调中调用 `vTaskDelay()`，重连退避必须放到独立 FreeRTOS 任务。

### 7.3 2.4 GHz WiFi 与遥控器接收机防干扰（重要！）
- 树莓派 `PiLink` 热点工作在 2.4 GHz（默认信道 6），与常见 2.4 GHz 遥控器同频段。
- 实飞发现遥控器偶发短时断联时，优先检查：**遥控器接收机天线远离树莓派板载 WiFi 天线**（建议置于机臂末端或下方，与树莓派保持 ≥10 cm 间距并尽量正交），必要时调整 `PiLink` 信道（1 / 6 / 11）。

### 7.4 5 分钟免飞联调自检

1. 树莓派启动 `pos_link`：
   ```bash
   source /opt/ros/jazzy/setup.bash && source ~/ros2_ws/install/setup.bash
   ros2 launch pos_link pos_link.launch.py
   ```
2. 给 C6 + P4 上电：树莓派打印 `小车已接入 192.168.50.x`，P4 屏幕 1 s 内显示 `LINK OK`。
3. 树莓派发布测试话题验证 3 条下行：
   ```bash
   # 1) 0x01 UAV_POS (125, 85 cm -> 12.5, 8.5 dm)
   ros2 topic pub --once /field/current_pose geometry_msgs/msg/PoseStamped \
     "{header: {frame_id: 'field'}, pose: {position: {x: 1.25, y: 0.85, z: 0.0}}}"

   # 2) 0x03 UAV_STATE (READY, EV_READY)
   ros2 topic pub --once /mission/status uav_interfaces/msg/MissionStatus \
     "{state: 1, active_mission_id: 0, flags: 1}"

   # 3) 0x02 FIRE_POS (230, 310 cm -> 连发 5 帧，P4 仅触发 1 次导航)
   ros2 topic pub --once /mission/fire_target geometry_msgs/msg/PointStamped \
     "{header: {frame_id: 'field'}, point: {x: 2.30, y: 3.10, z: 0.0}}"
   ```
4. 验证上行 `0x10 MISSION_START`：树莓派执行 `ros2 topic echo /car/mission_cmd`，车端按键（或 C6 串口输入 `2` / 按 BOOT 键）连发 3 帧 → 树莓派应**仅输出 1 条** `mission_id: 2`。

---

## 8. 后续演进与预留扩展约定（便于后期修改）

当前 v4.0 已满足电赛 G 题基本部分与发挥部分全部硬指标。后续如按现场需求扩展，遵守以下约定（**保持 12 字节定长帧不变，C6 透传桥零改动**）：

### 8.1 预留上行帧：`0x11 CAR_STATE`（车 → 派，可选）
若希望树莓派日志/状态机感知小车是否已收到火源并完成灭火，可启用 `TYPE = 0x11`：
- `p1 = car_state`：`0=IDLE`、`1=NAV_TO_FIRE`、`2=EXTINGUISHING`、`3=RETURNING`、`4=DONE`、`5=FAULT`
- `p2 = (last_fire_seq << 8) | car_flags`（低字节标志位：`bit0=FIRE_ACK`、`bit1=LASER_ON`、`bit2=AT_HOME`）
- 启用时需同步改动：`pos_link/frame.py`（加入 `KNOWN_TYPES` 与 `allowed_types`）、`pos_link/bridge_node.py`、以及 P4 `link.c`。

### 8.2 预留调试任务号：`mission_id = 6`（可选）
当前 `offboard_test_node` 的 `line`（直线往返）模式仅支持命令行启动。若现场需由小车按键触发，只需同步放宽：
- `pos_link/frame.py`：`MISSION_ID_MAX = 6`
- `competition_g/offboard_test_logic.py`：`MISSION_ID_TO_MODE[6] = "line"`
- `uav_interfaces/msg/CarCommand.msg` 注释及 P4 按键菜单范围 `1..6`。

### 8.3 待补齐的上下游工程项（非协议变更）
1. **树莓派 `map_coordinate_provider`**：补齐 `/field/current_pose` 发布（`odom + (0.35, 0.35) m` 偏置），打通实飞 `0x01 UAV_POS` 数据源。
2. **车端 `car/c6_bridge/` 与 `car/p4_car/`**：按 [`car/PROTOCOL_V4_TODO.md`](../../car/PROTOCOL_V4_TODO.md) 完成 C6 STA+TCP 同步与 P4 `link.c` 12B 二进制解析、航迹/航程显示及一键启动按键。
