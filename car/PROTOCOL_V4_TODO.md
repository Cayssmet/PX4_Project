# 消防车端（ESP32-P4 + ESP32-C6）v4 通信协议对齐与改造需求

> **更新日期**：2026-12-05  
> **前置进展**：树莓派侧 `src/comm/pos_link`（v2.0.0）与独立验证固件 `firmware/esp32c6_pos_bridge/` 已在真机上完成 **树莓派 ↔ ESP32-C6 双向 TCP `:5000` 实测通关**（连续收发 `0x01/0x02/0x03/0x10`，0 坏帧、0 丢帧）。  
> **说明**：本文件只提需求与接口约定，**未修改 `car/` 下任何现有代码**；可按下面 P0 → P1 → P2 顺序逐步合入。

---

## 一、总体架构（保持现有双芯片分工，不推倒重来）

```text
树莓派 5 (AP: PiLink, 192.168.50.1, TCP Server :5000)
        ▲▼  WiFi TCP（12 字节定长双向二进制帧）
ESP32-C6 (STA, TCP Client，纯字节透明转发，不解析协议、不补 '\n')
        ▲▼  UART1 (C6 TX=GPIO4 / RX=GPIO5 ↔ P4 RX=IO23 / TX=IO16，115200 8N1)
ESP32-P4 (解析 12B 帧、显示无人机位姿/航迹/状态、按键选任务启动、驱动底盘灭火)
```

**关键分工**：
- **C6 保持纯透传**：不解析业务帧、不做“二进制 ↔ 文本”翻译。以后改字段只改树莓派 `pos_link` 和 P4 `link.c` 两端。
- **树莓派保持 AP + TCP Server**：比 C6 开 SoftAP + UDP 更稳（小车重启/烧录不影响树莓派 WiFi，TCP 保证 `FIRE_POS` 和 `MISSION_START` 必达，笔记本也能同时连 `PiLink` 调试）。
- **C6 已有现成实测固件**：仓库根目录下 [`firmware/esp32c6_pos_bridge/`](../firmware/esp32c6_pos_bridge/) 已沿用 `TX=GPIO4 / RX=GPIO5 / 115200 8N1` 引脚并通过实机验证，可以直接使用，或将其 STA+TCP 逻辑同步合入 `car/c6_bridge/main/main.c`。

---

## 二、v4 双向 12 字节定长帧协议（树莓派 ↔ P4）

### 1. 字节布局（固定 12 字节，小端）

| 偏移 | 字节数 | 字段 | 说明 |
| :---: | :---: | :--- | :--- |
| `0..1` | 2 | `HEAD` | 固定 `0xAA 0x55` |
| `2` | 1 | `TYPE` | 帧类型（见下表） |
| `3` | 1 | `seq` | 序号 `0..255` 循环递增 |
| `4..5` | 2 | `p1` | `int16_t` 小端（低字节在前） |
| `6..7` | 2 | `p2` | `int16_t` 小端（低字节在前） |
| `8..9` | 2 | `crc16` | **CRC-16/CCITT-FALSE** 小端，覆盖字节 `[0..7]` |
| `10..11` | 2 | `TAIL` | 固定 `0x0D 0x0A` |

### 2. 四种帧类型（绝对安全红线：**严禁急停/降落指令**）

| 方向 | `TYPE` | 名称 | `p1` (`int16`) | `p2` (`int16`) | 触发与频率 |
| :--- | :---: | :--- | :--- | :--- | :--- |
| 派 → 车 | `0x01` | `UAV_POS` | `x_cm`（场地 X，cm） | `y_cm`（场地 Y，cm） | 1 Hz |
| 派 → 车 | `0x02` | `FIRE_POS` | `fire_x_cm`（火源 X，cm） | `fire_y_cm`（火源 Y，cm） | 无人机投放后连发 **5 帧**（间隔 200 ms） |
| 派 → 车 | `0x03` | `UAV_STATE` | `state_code`（0..10） | 低字节 `active_mission_id` \| 高字节 `flags` | 状态跳变即发 + **1 Hz 保活**（替代原 `PING`） |
| 车 → 派 | `0x10` | `MISSION_START` | `mission_id`（`1..5`） | 固定魔数 `0x5A5A`（防误触发） | 车端按下启动键时**连发 3 帧相同 `seq`**（派侧按 `seq+mission_id` 3 秒去重） |

> **安全红线**：小车端**不得**发送任何急停（E-stop）或立即降落（LAND）指令；树莓派协议层也已直接拦截一切非 `0x10` 上行帧。现场紧急接管一律走飞手遥控器硬链路。

### 3. 坐标系与单位约定

- **坐标系**：与 `car/p4_car/main/nav_map.h` 完全一致——场地 `48 dm × 40 dm`，左下角为原点 `(0, 0)`，X 向右、Y 向上。
- **单位换算**：帧内坐标单位为 **厘米 (`cm`)**（范围 `x∈[0, 480]`, `y∈[0, 400]`），P4 收到直接 **`/ 10.0f`** 即为现有的 `float dm`，精度 0.1 dm = 1 cm，下游 `nav_approach_and_aim()` 无需改动。

### 4. `mission_id` 与 `UAV_STATE` 字段定义

- **`mission_id`（车 → 派，一题一选项）**：
  - `1`：基本部分（18 dm 蛇形巡逻 + 1 Hz 上报坐标 + 返航降落）
  - `2`：发挥部分（巡逻 + 发现确认 + 10 dm 悬停 3 s 投放 + 发火源坐标 + 断点续飞 + 返航降落）
  - `3`：调试 A（原地起飞悬停 10 s 垂直降落）
  - `4`：调试 B（小方框短航线验证后返航降落）
  - `5`：调试 C（原地起飞 + K230 视觉对准 + 10 dm 悬停 3 s 投放单项测试）
- **`UAV_STATE.state_code`（`p1`）**：
  `0=IDLE(未就绪)`、`1=READY(EV健康可启动)`、`2=TAKEOFF`、`3=PATROL`、`4=FIRE_APPROACH`、`5=FIRE_DESCEND_HOLD`、`6=FIRE_DROP`、`7=RETURN_HOME`、`8=LANDING`、`9=DONE`、`10=ABORTED(人工接管/异常)`。
- **`UAV_STATE` 解包 `p2`**：
  ```c
  uint16_t u16 = (uint16_t)p2;               // 先转无符号，避免 flags>=0x80 时符号扩展
  uint8_t active_mission_id = u16 & 0xFF;
  uint8_t flags             = (u16 >> 8) & 0xFF;
  ```
  `flags` 位掩码：`0x01=EV_READY`、`0x02=ARMED`、`0x04=FIRE_FOUND`、`0x08=DROPPED`、`0x10=MANUAL_OVERRIDE`。

### 5. CRC-16/CCITT-FALSE 参考实现与实测校验向量

```c
// poly=0x1021, init=0xFFFF, 无反射, 无 xorout；覆盖帧前 8 字节 f[0..7]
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

以下 4 条参考帧直接由树莓派 `pos_link/frame.py` 生成，写完 C 编解码后请逐字节核对：

```text
0x01 UAV_POS(x=125, y=85, seq=0):               AA 55 01 00 7D 00 55 00 82 7A 0D 0A
0x02 FIRE_POS(x=230, y=310, seq=1):             AA 55 02 01 E6 00 36 01 EB 88 0D 0A
0x03 UAV_STATE(state=1, mission=0, flags=0x01, seq=2): AA 55 03 02 01 00 00 01 6D 59 0D 0A
0x10 MISSION_START(mission_id=2, seq=0):        AA 55 10 00 02 00 5A 5A BC 58 0D 0A
```

---

## 三、车端改造清单（按优先级）

### P0：打通联调必需（约 80 行代码，优先完成）

1. **`car/p4_car/main/link.c` & `link.h`**
   - 将按 `\n` 切行的文本解析器改为 **12 字节定长二进制流解析状态机**：
     - 找 `AA 55` → 收满 12 字节 → 校验 `0D 0A` 帧尾 + `crc16_ccitt(f, 8)`；
     - **防吞帧要点**：如果某次 `AA 55` 开头的 12 字节校验失败，**只移出前 2 字节**再重新找下一个 `AA 55`（不要整段丢弃 12 字节，避免假 `AA 55` 吞掉紧邻的真帧头）。
   - 收到任意合法下行帧（`0x01`/`0x02`/`0x03`）均刷新 `s_last_rx`，替代原有的 `PING/PONG`。
   - 收到 `0x02 FIRE_POS`：`x_dm = p1 / 10.0f`，`y_dm = p2 / 10.0f`，沿用 `0 <= x <= NAV_FIELD_W_DM`、`0 <= y <= NAV_FIELD_H_DM` 越界保护后写入 `s_fire`。
     - **去重建议**：树莓派确认火源后会连发 **5 帧** `0x02 FIRE_POS`（每 200 ms 一帧），`link.c` 建议对**与上一帧坐标相同（或在 0.2 dm 内且间隔 < 3 s）的重复 `FIRE_POS`** 做去重，避免 `mission_task` 重复触发 5 次 `nav_approach_and_aim()`。
   - **修复 TX 缓冲**：`link.c` 中 `uart_driver_install(LINK_UART_NUM, 2048, 0, ...)` 的发送缓冲 `0` 改为 **`512`**。
   - 新增上行接口：
     ```c
     /** 打包 0x10 MISSION_START（1..5，魔数 0x5A5A）并往 UART1 连发 3 帧相同 seq */
     bool link_send_mission_start(uint8_t mission_id);
     ```

2. **`car/p4_car/main/car_board.h`**
   - 将 `LINK_TIMEOUT_MS` 从 `1500` 放宽到 **`3000`**（树莓派保活帧周期为 1000 ms，1.5 s 在 WiFi 偶发重传时容易误闪 `LINK --`）。

3. **C6 侧（二选一）**
   - **选项 A（最快）**：直接使用已实测通过并已烧在手头 C6 上的 `firmware/esp32c6_pos_bridge/`（无需再改 C6）。
   - **选项 B（统一回 `car/c6_bridge/`）**：参考 `firmware/esp32c6_pos_bridge/main/main.c` 将 `car/c6_bridge/main/main.c` 改为 STA + TCP Client，并务必注意 4 个已踩过的坑：
     1. **必须删掉原 `udp_to_uart_task` 自动补 `\n` 的代码**，改为纯字节透传，否则会破坏 12B 二进制帧；
     2. **必须显式设置 `threshold.authmode = WIFI_AUTH_WPA_PSK`**（不能留默认 `OPEN`，否则连树莓派 NetworkManager 热点 `PiLink` 会被 IDF 自动升到 WPA2 导致 `reason=211` 连不上；热点 SSID/密码见 `docs/protocols/D_UAV_ESP32_POS_LINK_v1.0.md`）；
     3. 开启 `esp_wifi_set_ps(WIFI_PS_NONE)`、`TCP_NODELAY`、`SO_KEEPALIVE`；
     4. 不要在 WiFi 事件回调里调 `vTaskDelay()`，用独立重连任务做退避。

---

### P1：满足赛题基本部分（50 分）显示与一键启动需求

1. **P4 缓存无人机位姿与状态（`link.h` / `link.c`）**
   - 收到 `0x01 UAV_POS`：保存最新 `(uav_x_dm, uav_y_dm)`、追加到航迹环形缓冲（例如 128~256 点，相邻点位移 > 0.3 dm 才记入防原地堆点）、累加 `uav_total_dist_dm`（**收到新任务启动时清零**）。
   - 收到 `0x03 UAV_STATE`：保存 `(uav_state, active_mission_id, uav_flags)`，对外提供 `link_get_uav_pose()`、`link_get_uav_state()`。
2. **屏幕叠加显示（`car/p4_car/main/lcd_ui.c`）**
   - 在现有 2.4" 320×240 场地图上叠加绘制：无人机当前位置点 + 历史航迹折线；
   - 右侧信息栏显示：无人机实时坐标 `(UX, UY)`、累计航程 `DIST`、无人机状态（如 `RDY` / `PATR` / `DROP` / `ABRT`）与当前选中任务号 `M1..M5`。
3. **车端选题与一键启动按键（`car/p4_car/main/main.c` + `car_board.h`）**
   - 在 P4 空闲 GPIO 接按键（例如「切换任务 1..5」+「确认启动」两键，或长短按单键）；
   - 确认启动时调用 `link_send_mission_start(selected_id)`（1..5），不加急停/降落键；当收到 `UAV_STATE` 返回的 `active_mission_id == selected_id` 时在屏幕提示已启动。

---

### P2：硬件接线与供电避坑（现场必查）

1. **C6 独立 3.3V 稳压供电**：ESP32-C6 WiFi 发射峰值电流约 **350 mA**，不要直接从 P4 开发板板载小 LDO 偷 3.3V（底盘电机一启动很容易拉塌电压导致 C6 棕断重启），建议用独立 ≥1 A 的 5V→3.3V 稳压模块 + 100 μF 退耦电容。
2. **短粗共地**：P4 与 C6 的 `GND` 必须直接共地；UART1 交叉连接：`C6 GPIO4 (TX) → P4 IO23 (RX)`，`C6 GPIO5 (RX) ← P4 IO16 (TX)`。

---

## 四、改完后的 5 分钟联调自检步骤（无需飞控与无人机起飞）

1. 树莓派启动 `pos_link`（确认 `PiLink` 热点在线）：
   ```bash
   source /opt/ros/jazzy/setup.bash && source ~/ros2_ws/install/setup.bash
   ros2 launch pos_link pos_link.launch.py
   ```
2. 给 P4 + C6 上电：
   - 预期：树莓派日志打印 `小车已接入 192.168.50.x:xxxxx`；P4 屏幕 1 秒内亮起 **`LINK OK`**（由 1 Hz `0x03 UAV_STATE` 驱动）。
3. 树莓派手动发 3 条测试消息：
   ```bash
   # 1) 测无人机实时位置 (1.25 m, 0.85 m -> 125, 85 cm -> 12.5, 8.5 dm)
   ros2 topic pub --once /field/current_pose geometry_msgs/msg/PoseStamped \
     "{header: {frame_id: 'field'}, pose: {position: {x: 1.25, y: 0.85, z: 0.0}}}"

   # 2) 测无人机状态 (state=1 READY, flags=0x01 EV_READY)
   ros2 topic pub --once /mission/status uav_interfaces/msg/MissionStatus \
     "{state: 1, active_mission_id: 0, flags: 1}"

   # 3) 测火源坐标 (2.30 m, 3.10 m -> 5 帧 230, 310 cm -> P4 仅触发 1 次前往 (23.0, 31.0) dm)
   ros2 topic pub --once /mission/fire_target geometry_msgs/msg/PointStamped \
     "{header: {frame_id: 'field'}, point: {x: 2.30, y: 3.10, z: 0.0}}"
   ```
4. 测车端上行启动：
   - 树莓派另开终端：`ros2 topic echo /car/mission_cmd`
   - P4 按键（或串口调用 `link_send_mission_start(2)`）发 3 帧 `0x10` → 树莓派终端应**只输出 1 条** `mission_id: 2`（自动去重）。
