# 树莓派 ↔ K230 视觉通信协议 v4（冻结版）

> **状态**：FROZEN（2026-12-05）  
> **适用代码**：K230 侧 `k230/k230_proto.py`、树莓派侧 `src/perception/k230_bridge/`（v2.0.0）  
> **上位约束**：`uav_interfaces/msg/VisionState.msg`、`VisionCommand.msg` 已实编通过，本协议逐位适配，**不得再改消息定义**。  
> **一句话**：树莓派只下发模式/高度/投放授权，K230 只回视觉结论与事件；投放必须由树莓派显式授权，K230 严禁自行投放。

---

## 1. 角色与链路

```text
树莓派 5 (ROS 2 Jazzy)                          K230 庐山派 (CanMV / MicroPython)
  competition_g / 任务状态机
        │ /k230/command (VisionCommand)
        ▼
  k230_bridge  ── 115200 8N1 / TCP ──►  k230/main.py + k230_proto.py
        ▲                                      │
        │ /k230/fire_state (VisionState)        │ 视觉检测 / 火源确认 / 起降垫
        └──────────────────────────────────────┘
                                    电磁铁 GPIO2、示警 LED GPIO3
```

- **物理层优先**：树莓派 USB → **CH340 USB-TTL（udev 按物理 USB 口固定为 `/dev/k230`）** ↔ K230 丝印 2（GPIO11 TX / GPIO12 RX），115200 8N1，TTL 3.3 V，**必须共地**。
- **兜底/调试**：树莓派 GPIO14/15（`/dev/ttyAMA0`）或 TCP（`tcp_client` / `tcp_server`）。传输层对协议完全透明，换线只改参数。
- **唯一权威实现**：K230 侧 `k230_proto.py`、树莓派侧 `k230_bridge/protocol.py`。两侧单元测试逐字节比对，任何一侧改字段都必须先改本文档与两侧代码。

---

## 2. 通用帧封装（全部小端）

```text
偏移        字段        长度     说明
[0..1]      SOF         2 B      固定 0xAA 0x55
[2]         VER         1 B      固定 0x01
[3]         TYPE        1 B      消息类型（见 §4/§5）
[4..5]      LEN         2 B      u16 LE，PAYLOAD 字节数，0..64
[6..6+LEN-1] PAYLOAD    LEN B    消息体
[6+LEN..+1] CRC16       2 B      u16 LE，CRC-16/CCITT-FALSE，覆盖 VER..PAYLOAD（不含 SOF）
```

- **CRC 参数**：`poly=0x1021`、`init=0xFFFF`、`refin=false`、`refout=false`、`xorout=0x0000`；标准检查值 `CRC("123456789") = 0x29B1`。
- **最大载荷**：64 B；超长帧必须拒绝。
- **流解析防吞帧规则**：遇到 `VER != 1`、`LEN > 64` 或 CRC 校验失败时，**只丢弃 1 字节**，然后继续搜索下一个 `0xAA 0x55`。绝不允许整段丢弃，否则假帧头会吞掉紧邻的真帧。
- **无帧头时**：只保留最后 1 字节（可能是半个 SOF），其余计入 `dropped_bytes`。

参考实现（与 `k230_proto.py` / `protocol.py` 等价）：

```python
def crc16_ccitt_false(data):
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc
```

### 2.1 冻结 Hex 校验向量（由两侧代码实际生成，单元测试断言）

```text
HEARTBEAT (Pi→K230, 空):                 AA 55 01 00 00 00 74 F2
CMD_MODE mode=4:                          AA 55 01 01 01 00 04 5D BA
CMD_FLIGHT_STATE mode=4,h=100,valid=3,x=-25,y=40,yaw=-90:
                                          AA 55 01 03 0A 00 04 64 00 03 E7 FF 28 00 A6 FF E2 13
CMD_DROP action_id=7:                     AA 55 01 05 03 00 07 A5 5A D8 78
CMD_RESET_PAYLOAD action_id=7:            AA 55 01 06 03 00 07 5A A5 37 AB
VISION_STATE mode=4,found=1,confirmed=1,dropped=0,x=-37,y=12,h=100,flags=0x0021,seq=0x1234:
                                          AA 55 01 81 0E 00 04 01 01 00 DB FF 0C 00 64 00 21 00 34 12 2A B8
EVENT DROP_DONE action_id=7:              AA 55 01 82 04 00 02 07 00 00 AE D3
STATUS fps=25,drop=1,bad_crc=2,uptime=123456:
                                          AA 55 01 83 08 00 19 01 02 00 40 E2 01 00 F7 F8
```

> 这些向量同时是两侧互操作测试的黄金值：`k230_bridge/test/test_protocol.py` 会加载 `k230/k230_proto.py`，对每种消息断言两侧编码结果完全一致，并断言本文档包含上述每一行。

---

## 3. 任务模式 `mode` (u8)

| 值 | 名称 | 视觉处理约定 |
| :---: | :--- | :--- |
| `0` | `IDLE` | 不输出有效目标；允许 `CMD_RESET_PAYLOAD` 复位电磁铁/清黑名单 |
| `1` | `TAKEOFF` | 不输出有效目标 |
| `2` | `PATROL` | 检测火源；连续确认后置 `found/confirmed` |
| `3` | `APPROACH` | 检测火源；用于视觉对准 |
| `4` | `DROP` | 检测火源；只有此模式允许执行 `CMD_DROP` |
| `5` | `RETURN` | 不输出有效目标 |
| `6` | `LAND` | 检测黑色起降垫，`FLAG_PAD_TARGET` 置位 |

- `mode` 与 `VisionCommand.mode`、`k230/main.py` 的 `STATE_*` 完全一致。
- 模式跳变时，树莓派**立即连发 2 帧** `CMD_MODE`；K230 以收到的最新一帧为准。
- `CMD_FLIGHT_STATE` 每帧也带 `mode`，用于串口丢帧时的兜底一致性检查（K230 可用它纠偏，但 `CMD_MODE` 优先）。

---

## 4. 下行消息（树莓派 → K230）

| TYPE | 名称 | struct (LE) | 长度 | 频率 / 语义 |
| :---: | :--- | :--- | :---: | :--- |
| `0x00` | `HEARTBEAT` | 空 | 0 B | 2 Hz 保活；K230 收到任意合法帧即刷新链路 |
| `0x01` | `CMD_MODE` | `<B` | 1 B | `mode(u8)`；模式跳变时立即连发 2 帧 |
| `0x03` | `CMD_FLIGHT_STATE` | `<BhBhhh` | 10 B | `mode(u8), height_cm(i16), height_valid(u8), field_x_cm(i16), field_y_cm(i16), yaw_deg(i16)`；10 Hz |
| `0x05` | `CMD_DROP` | `<BBB` | 3 B | `action_id(u8), magic1=0xA5, magic2=0x5A`；授权后连发 3 帧相同 `action_id` |
| `0x06` | `CMD_RESET_PAYLOAD` | `<BBB` | 3 B | `action_id(u8), magic1=0x5A, magic2=0xA5`；仅 `IDLE` 允许 |

### 4.1 `CMD_FLIGHT_STATE` 字段

- `height_cm`：树莓派从飞控/EKF 拿到的离地高度，单位 cm，向上为正。K230 用它把像素偏差换算成地面 cm：`offset_cm = 像素偏差 × height_cm / 焦距像素`。
- `height_valid` 位：
  - `bit0 (0x01)` = `HEIGHT_VALID`：高度可信；
  - `bit1 (0x02)` = `HEIGHT_FROM_RANGE`：高度来自激光测距（而不是气压/推算）。
- **失效/超时**：`height_valid.bit0 == 0`，或超过 **500 ms** 没收到新的 `CMD_FLIGHT_STATE`，K230 必须退回默认 **180 cm**，并在 `VISION_STATE.flags` 置 `FLAG_HEIGHT_FIXED`。
- `field_x_cm / field_y_cm`：飞机当前场地坐标（cm，场地左下角为原点，X 向右、Y 向上）；`yaw_deg`：航向角（度，0 = 场地 +X，逆时针为正，范围 −180..180）。K230 用它们把画面火源换算成场地坐标，维护**抛包后火源黑名单**（默认半径 80 cm）。
- `mode`：与 `CMD_MODE` 同步；K230 可用它做一致性兜底。

### 4.2 `CMD_DROP` 安全门控（K230 侧必须逐条满足）

1. `magic1 == 0xA5` 且 `magic2 == 0x5A`；
2. 当前 `mode == STATE_DROP`；
3. 尚未投放（`dropped == False`）；
4. `action_id` 未被处理过（幂等去重）；
5. 电磁铁硬件自检通过（`HW_FAULT` 未置位）。

只有 1–5 全部通过，才允许松开电磁铁，并**连发 3 帧** `EVENT(DROP_DONE, action_id)`；任一条件失败，回 **3 帧** `EVENT(DROP_REJECTED, action_id, reason)`，`reason` 见 §5.4。

> **重复帧处理**：树莓派为可靠性连发 3 帧相同 `CMD_DROP`。K230 对同一 `action_id` 的第 2、3 帧应识别为重复（`DUPLICATE_ACTION_ID`）。若 `controller.dropped` 已为真且 `action_id == controller.last_action_id`，允许**幂等重发 `DROP_DONE`**，但绝不能再次驱动电磁铁；其他重复情况才回 `DROP_REJECTED`。

### 4.3 `CMD_RESET_PAYLOAD`

- 魔数：`0x5A 0xA5`（与 `CMD_DROP` 相反，防误触发）。
- **仅 `STATE_IDLE` 允许**：复位电磁铁吸合、清 `dropped`、清 `drop_count`、灭示警 LED、清空火源黑名单与已处理 `action_id` 集合。
- 其他模式收到 → 忽略并回 `EVENT(DROP_REJECTED, action_id, WRONG_MODE)`（或至少记录，不执行复位）。
- 建议同样连发 3 帧；K230 对重复复位帧幂等。

---

## 5. 上行消息（K230 → 树莓派）

| TYPE | 名称 | struct (LE) | 长度 | 频率 / 语义 |
| :---: | :--- | :--- | :---: | :--- |
| `0x00` | `HEARTBEAT` | 空 | 0 B | 1 Hz 保活 |
| `0x81` | `VISION_STATE` | `<BBBBhhhHH` | 14 B | `mode, found, confirmed, dropped, off_x_cm, off_y_cm, height_cm, flags, seq`；20–30 Hz |
| `0x82` | `EVENT` | `<BBH` | 4 B | `event(u8), action_id(u8), detail(u16)`；事件触发连发 3 次，间隔 50 ms |
| `0x83` | `STATUS` | `<BBHI` | 8 B | `fps(u8), drop_count(u8), bad_crc(u16), uptime_ms(u32)`；1 Hz |

### 5.1 `VISION_STATE`

- `found`：当前帧是否检测到目标（火源或起降垫）。
- `confirmed`：是否达到确认条件（如连续 N 帧）；`PATROL` 下用于决定是否脱离航线。
- `dropped`：电磁铁已释放（锁存），只有 `CMD_RESET_PAYLOAD` 能清零。
- `off_x_cm`：目标相对画面中心的**机体前向**偏差，前正；`off_y_cm`：**机体左向**偏差，左正。K230 必须先用 `cam_to_flu()` 把画面右/下偏差转成 FLU。
- `height_cm`：K230 实际使用的高度（有效值或默认 180）。
- `flags`：位掩码见 §5.2。
- `seq`：0..65535 循环递增，每帧 +1；树莓派用它统计丢帧/乱序。

### 5.2 `flags` 位掩码（与 `VisionState.msg` 逐位一致）

| 位 | 值 | 名称 | 含义 |
| :---: | :---: | :--- | :--- |
| bit0 | `0x0001` | `FLAG_ALIGNED` | 目标已对准（偏差在阈值内） |
| bit1 | `0x0002` | `FLAG_LOST` | 目标丢失 |
| bit2 | `0x0004` | `FLAG_HEIGHT_FIXED` | 当前用默认 180 cm（高度无效/超时） |
| bit3 | `0x0008` | `FLAG_LED_ON` | 示警 LED 点亮 |
| bit4 | `0x0010` | `FLAG_PAD_TARGET` | `LAND` 模式下目标为黑色起降块 |
| bit5 | `0x0020` | `FLAG_DROP_ARMED` | 电磁铁吸合待投（`DROP` 且未投放） |
| bit6 | `0x0040` | `FLAG_OVER_RATE` | 帧率低于降级阈值（建议 < 15 Hz 时置位） |

### 5.3 `EVENT`

| `event` | 名称 | `detail` 语义 |
| :---: | :--- | :--- |
| `1` | `FIRE_CONFIRMED` | 0；火源连续确认 |
| `2` | `DROP_DONE` | 0；投放完成 |
| `3` | `DROP_REJECTED` | 原因码，见 §5.4 |
| `4` | `PAD_ALIGNED` | 0；起降垫对准 |
| `5` | `ERROR` | 自定义错误码（0 表示未细分） |

- 每个事件**连发 3 帧**，间隔 **50 ms**；树莓派按 `(event, action_id, detail)` 在 1 s 窗口内去重，只统计一次。
- `action_id` 对 `DROP_DONE` / `DROP_REJECTED` 必须回填触发它的 `CMD_DROP.action_id`；其他事件填 0。

### 5.4 `DROP_REJECTED` 原因码

| `detail` | 名称 | 触发条件 |
| :---: | :--- | :--- |
| `1` | `BAD_MAGIC` | 魔数不是 `0xA5 0x5A` |
| `2` | `WRONG_MODE` | 当前 `mode != STATE_DROP` |
| `3` | `ALREADY_DROPPED` | 已投放，且是新的 `action_id` |
| `4` | `DUPLICATE_ACTION_ID` | `action_id` 已处理（含 3 帧连发的第 2/3 帧） |
| `5` | `HW_FAULT` | 电磁铁/驱动硬件故障 |

> 控制器检查顺序：**魔数 → 硬件故障 → 模式 → 重复 action_id → 已投放**。这样同一 `action_id` 的重传报 `DUPLICATE_ACTION_ID`，而投放后换一个新 `action_id` 报 `ALREADY_DROPPED`，两种拒绝可区分。

### 5.5 `STATUS`

- `fps`：K230 实际视觉帧率（0–255）。
- `drop_count`：本次任务累计投放次数（复位清零）。
- `bad_crc`：K230 侧解析器累计 CRC 错误数。
- `uptime_ms`：K230 启动以来毫秒数（u32，约 49 天回绕）。

---

## 6. 坐标系与安全铁律

### 6.1 线上统一 FLU

- 树莓派发布的 `VisionState.off_x_m / off_y_m` 是**机体 FLU**：`off_x` 前正、`off_y` 左正；`height_m` 向上为正。
- K230 画面坐标是 `err_x_right`（右正）、`err_y_down`（下正）。默认相机“画面上方朝机头”：

```text
off_x = -err_y_down
off_y = -err_x_right
```

- 若相机安装旋转了 `cam_rot_deg`（顺时针，俯视，0/90/180/270），用 `k230_proto.cam_to_flu(err_x_right, err_y_down, cam_rot_deg)`：

| `cam_rot_deg` | `off_x` | `off_y` |
| :---: | :--- | :--- |
| 0 | `-err_y_down` | `-err_x_right` |
| 90 | `-err_x_right` | `+err_y_down` |
| 180 | `+err_y_down` | `+err_x_right` |
| 270 | `+err_x_right` | `-err_y_down` |

- **现场验证**：把火源/标记放在相机正前方 30 cm，`/k230/fire_state.off_x_m` 应为 `≈ +0.30`、`off_y_m ≈ 0`；放在正左方 30 cm，`off_y_m ≈ +0.30`。若符号相反，先检查相机旋转参数，**不要**在代码里随手翻符号。

### 6.2 投放双确认铁律

1. **K230 严禁私自投放**：`BENCH_SELF_DROP = False` 是默认值；即使桌上调试，也必须由树莓派发 `CMD_DROP`。
2. **树莓派授权**：任务状态机确认降至 **10 dm** 且稳停 **3 s** 后，把 `VisionCommand.drop_authorized` 置 `true`，并给一个**单调递增/不重复**的 `action_id`。
3. **边沿/去重**：`k230_bridge` 只在 `drop_authorized` 上升沿或 `action_id` 变化时触发，连发 3 帧 `CMD_DROP`；同一 `action_id` 不会重复触发。
4. **K230 二次校验**：魔数、`mode == DROP`、未投放、`action_id` 未处理、硬件正常，全部满足才松开电磁铁。
5. **默认安全态**：上电/复位/断链时电磁铁保持吸合；任何异常都不得自动释放。

### 6.3 断链保护

- 树莓派侧：超过 `link_timeout_s`（默认 **1.0 s**）没收到 K230 **任何合法帧**（HEARTBEAT / VISION_STATE / EVENT / STATUS 均可），立即发布 `VisionState(online=False, found=False, confirmed=False, aligned=False, dropped=False, off_x_m=0, off_y_m=0, height_m=0, flags=0)`；之后每 1 s 重复一次，直到链路恢复。
- K230 侧：超过 1 s 没收到树莓派任何合法帧，按 `k230/main.py` 的现场基线退回 `STATE_PATROL` + 默认 180 cm；不得因为断链而改变电磁铁状态。

---

## 7. 接线表

### 7.1 树莓派 ↔ K230（USB-CH340，首选）

| 树莓派 | CH340 | K230 庐山派 | 说明 |
| :--- | :--- | :--- | :--- |
| USB（固定物理口） | USB | — | udev 固定别名 **`/dev/k230`**（底层 `/dev/ttyUSB*`） |
| — | TXD (3.3 V) | 丝印 **2** 的 **GPIO12 (RX)** | 交叉：CH340 TX → K230 RX |
| — | RXD (3.3 V) | 丝印 **2** 的 **GPIO11 (TX)** | 交叉：CH340 RX ← K230 TX |
| GND | GND | GND | **必须共地**，否则偶发坏帧 |
| — | 跳线帽设 **3.3 V** | — | K230 为 3.3 V TTL，**禁止接 5 V** |

- 两个 CH340（飞控 + K230）同为 `1a86:7523` 且无序列号，**不能只用 VID/PID 写 udev 规则**，必须按物理 USB 口路径绑定：

```bash
udevadm info -a -n /dev/ttyUSB0 | grep -E 'KERNELS|ID_PATH|serial'
# /etc/udev/rules.d/99-k230.rules（示例：树莓派 USB 口 1-1.2）
SUBSYSTEM=="tty", KERNELS=="1-1.2", SYMLINK+="k230", MODE="0666"
sudo udevadm control --reload-rules && sudo udevadm trigger
```

- 插拔后确认 `readlink -f /dev/k230` 指向 K230，而不是飞控（`/dev/flight_controller`）。
- K230：`open_uart()` 已把 GPIO11/12 设为 `UART2_TXD/RXD`，115200 8N1，`timeout=0`。

### 7.2 树莓派 5 ↔ K230（GPIO UART，备用）

| 树莓派 5 | 40-pin 物理脚 | K230 庐山派 | 说明 |
| :--- | :---: | :--- | :--- |
| GPIO14 / UART0_TXD | Pin 8 | 丝印 **2** 的 **GPIO12 (RX)** | 交叉：派 TX → K230 RX |
| GPIO15 / UART0_RXD | Pin 10 | 丝印 **2** 的 **GPIO11 (TX)** | 交叉：派 RX ← K230 TX |
| GND | Pin 6/9/14/20/25/30/34/39 | GND | **必须共地**，否则偶发坏帧 |
| 3.3 V | Pin 1/17 | 3.3 V（仅参考，不建议互供） | 逻辑电平 3.3 V，禁止 5 V 直连 |

- 树莓派：`/boot/firmware/config.txt` 加 `enable_uart=1`；若蓝牙占用 UART，加 `dtoverlay=disable-bt`；确认 `/dev/ttyAMA0` 存在，且 `console=serial0` 已从 `cmdline.txt` 移除。
- 权限：树莓派用户加入 `dialout` 组；`ls -l /dev/ttyAMA0` 应为 `crw-rw---- root dialout`。

### 7.3 电磁铁（K230 GPIO2）

| K230 | 外设 | 说明 |
| :--- | :--- | :--- |
| 40-pin **Pin 7 = GPIO2** | MOS 管/继电器模块 `IN` | 高电平吸合（`MAGNET_HOLD=1`）；低电平触发模块把 `MAGNET_HOLD` 改 0 |
| GND | 模块 GND | **共地** |
| 外部 5 V/12 V | 电磁铁线圈 | **独立电源**，不要用 K230 3.3 V 直接驱动线圈 |
| — | 续流二极管 | 线圈两端反并联（如 1N4007），抑制关断尖峰 |

- 电磁铁默认吸合；`DROP` 时松开。GPIO 仅 3.3 V 信号，**不能直接驱动线圈**。

### 7.4 示警 LED（K230 GPIO3，v4 参考分配）

| K230 | LED | 说明 |
| :--- | :--- | :--- |
| 40-pin **Pin 5 = GPIO3** | 330 Ω → LED 阳极 | 高电平点亮；`FLAG_LED_ON` 与实物同步 |
| GND | LED 阴极 | 共地 |

> 该引脚是 v4 的参考分配，队友可在 `main.py` 顶部改成任意空闲 GPIO；改完后必须同步更新本节与 `PROTOCOL_V4_TODO.md`。P1 任务要求“发现火源/确认后点亮，投放或复位后熄灭”。

---

## 8. 5 分钟免飞联调手册（TCP 本机闭环）

> 不需要飞控、不需要 K230、不需要起飞；全程在树莓派或笔记本上完成。

1. **编译**（树莓派）：
   ```bash
   source /opt/ros/jazzy/setup.bash
   cd ~/ros2_ws
   colcon build --packages-select uav_interfaces k230_bridge
   source install/setup.bash
   ```
2. **终端 A：桥节点监听 TCP**
   ```bash
   ros2 launch k230_bridge k230_bridge.launch.py transport:=tcp_server tcp_port:=5001
   ```
3. **终端 B：K230 模拟器连入**
   ```bash
   ros2 run k230_bridge k230_mock --transport tcp_client --port 5001 --aligned
   ```
   预期：终端 A 打印 `传输层已打开`，终端 B 以 25 Hz 发 `VISION_STATE`。
4. **终端 C：看视觉状态**
   ```bash
   ros2 topic echo /k230/fire_state
   ```
   预期：`online: true`，`found/confirmed: true`，`off_x_m/off_y_m ≈ 0`，`height_m: 1.8`（模拟器默认高度）。
5. **终端 D：发模式/高度**
   ```bash
   ros2 topic pub --once /k230/command uav_interfaces/msg/VisionCommand \
   "{mode: 2, height_m: 1.8, field_x_m: 1.0, field_y_m: 1.0, yaw_deg: 0.0, drop_authorized: false, action_id: 0}"
   ```
   预期：终端 C 的 `flags` 出现 `LED_ON`；`mode` 仍为 `PATROL`。
6. **授权投放**
   ```bash
   ros2 topic pub --once /k230/command uav_interfaces/msg/VisionCommand \
   "{mode: 4, height_m: 1.0, field_x_m: 1.2, field_y_m: 0.8, yaw_deg: 0.0, drop_authorized: true, action_id: 1}"
   ```
   预期：桥节点日志出现 `连发 3 帧 CMD_DROP`；模拟器 `drop_count=1`；终端 C 的 `dropped: true`；桥节点统计 `drop_done +1`（模拟器连发 3 帧，桥按事件去重只计一次）。
7. **重复授权不重复投放**：再发一次相同 `action_id: 1` 且 `drop_authorized: true`，预期不产生新的 `CMD_DROP`，`drop_count` 仍为 1。
8. **断链测试**：`Ctrl-C` 终端 B，约 1 s 后终端 C 变为 `online: false`；重启终端 B，1 s 内恢复 `online: true`。
9. **坏 CRC 测试**（可选）：用任意串口助手发 `AA 55 01 01 01 00 04 00 00`，桥节点 `bad_crc` 递增且不产生模式切换。

---

## 9. 故障处理与现场检查

| 现象 | 优先检查 | 处理 |
| :--- | :--- | :--- |
| 桥节点一直 `online: false` | 串口设备名、波特率、TX/RX 是否交叉、是否共地 | `ls -l /dev/ttyAMA0`；用示波器/逻辑分析仪看 K230 TX 是否有 3.3 V 波形 |
| `bad_crc` 持续增长 | 波特率偏差、地线压降、线长、5 V 电平 | 115200 8N1；缩短线；共地；确认 K230 是 3.3 V TTL |
| `found` 有但 `confirmed` 不置位 | K230 确认帧数阈值 | 查 `CONFIRM_FRAMES`；确认火源在画面内连续 N 帧 |
| 收到 `DROP_REJECTED` | `detail` 原因码 | 1=查魔数；2=先发 `CMD_MODE(4)` 等 K230 进入 DROP；3/4=已投过，需 IDLE 复位；5=查电磁铁供电/驱动 |
| 投放后火源又出现 | 黑名单是否生效 | 确认 `field_x/y` 与 `yaw` 实时下发；K230 离开 DROP 时把当前场地坐标加入 80 cm 黑名单 |
| 两个 CH340 抢 `/dev/ttyUSB*` | udev 规则是否只按 VID/PID | 按物理 USB 口路径绑定；见 §7.2 |
| Pi 5 串口被控制台占用 | `cmdline.txt` 的 `console=serial0` | 移除后重启；确认 `/dev/ttyAMA0` 可读写 |

**安全提醒**：地面测试一律拆桨；电磁铁测试用假负载（灯泡/电阻）替代沙包；K230 与树莓派必须共地；不要用飞控 5 V BEC 给树莓派供电。

---

## 10. 版本与兼容

| 版本 | 日期 | 变更 |
| :--- | :--- | :--- |
| v4.0 | 2026-12-05 | 冻结：7 种模式、5 条下行、4 条上行、投放双魔数/幂等、IDLE 复位、FLU、1 s 断链、8 条 Hex 向量 |
| v1 | 2026-11 | 旧 7/11 字节裸帧（`0xAA ... 0x55`），无 CRC/长度/事件；仅作历史参考，**不再兼容** |

- 旧 `k230/main.py` 的 7/11 字节裸帧与新协议**不兼容**；迁移步骤见 `k230/PROTOCOL_V4_TODO.md`。
- 任何字段、枚举、频率、魔数变更都必须：改本文档 → 改两侧 codec → 更新 `TEST_VECTORS` 与互操作测试 → 在树莓派跑 `pytest` 全绿。
