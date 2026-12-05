# 消防车端代码（ESP32）

本目录存放 2023 电赛 G 题《空地协同智能消防》的**地面消防车**部分。
树莓派端代码在 `../src/`（不归本目录维护），K230 视觉在 `../k230/`。

> 本目录含 `COLCON_IGNORE`，树莓派 `colcon build` 会自动跳过，不影响 ROS 2 工作空间。

## 目录结构

```
car/
├── p4_car/      ESP32-P4 主控工程（ESP-IDF 5.3.5）: 底盘/里程计/陀螺仪/A*/屏幕/协议解析
└── c6_bridge/   ESP32-C6 工程（ESP-IDF 5.3.5）: WiFi STA + TCP 客户端，纯字节透传
```

分两块板的原因：**ESP32-P4 没有射频**（没有 WiFi/蓝牙），WiFi 必须外挂一颗 C6。

## 硬件

| 部件 | 型号 / 接口 |
|---|---|
| 主控 | WT9932P4-TINY（ESP32-P4，360 MHz） |
| 电机驱动 | AT8236 双路，20 kHz PWM |
| 编码器 | 500 线 × 20:1 × 4 倍频 = 40000 counts/圈 |
| 陀螺仪 | MPU6050（I2C，IO19/IO22） |
| 屏幕 | 2.4" SPI TFT，ST7789V，320×240 横屏 |
| WiFi | ESP32-C6，UART1 接 P4 的 IO16/IO23 |

接线与标定值全部集中在 **`p4_car/main/car_board.h`**，换线只改这一个文件。

## 编译 / 烧录

```powershell
# 环境（另一个路径不存在，用这个）
. 'C:\Espressif\tools\Microsoft.v5.3.5.PowerShell_profile.ps1'

# ★ 第一次（新克隆、还没有 sdkconfig）必须先设目标芯片，否则编译报
#   "Did not find file Compiler/-ASM"
cd car/p4_car   ; idf.py set-target esp32p4
cd car/c6_bridge; idf.py set-target esp32c6

# 之后正常编译烧录
cd car/p4_car
idf.py -p COM16 flash monitor

cd car/c6_bridge
idf.py -p COM6 flash monitor
```

> `set-target` 会执行 `fullclean`；如果 `build/` 是上次失败留下的残缺目录，
> 它会拒绝自动删除，手动 `rm -r build` 再重来即可。

## 与树莓派通信（协议 v4，已实现）

权威规范：`../docs/protocols/CAR_RPI_PROTOCOL_v4.md`

```
树莓派 (AP PiLink 192.168.50.1:5000, TCP Server)
   ▲ │  TCP 长连接，TCP_NODELAY + SO_KEEPALIVE
   │ ▼
ESP32-C6 (STA + TCP Client，纯字节透传，不解析协议)
   ▲ │  UART1 115200 8N1
   │ ▼
ESP32-P4 (解析 12 字节帧)
```

**帧格式**（全部小端）：

```
AA 55 | TYPE | seq | p1(int16) | p2(int16) | CRC16-CCITT | 0D 0A
                                                  ↑ 覆盖 [0..7]
```

| 方向 | TYPE | 含义 | 车端行为 |
|---|---|---|---|
| 派→车 | 0x01 | 无人机坐标 (cm) | 屏幕显示 + 累计航程 + 画航迹 |
| 派→车 | 0x02 | 火源坐标 (cm) | 5 帧去重后触发一次导航 |
| 派→车 | 0x03 | 无人机状态 + 标志 | 屏幕显示状态码，并刷新链路保活 |
| 车→派 | 0x10 | 一键启动 mission_id | **BOOT 键：短按选题，长按 0.8s 发送**；或串口敲 1~6 回车 |

**车端实现要点**（`p4_car/main/link.c`）：

- 帧解析带**防吞帧重同步**：任一校验失败只丢前 2 字节，不整段丢 12 字节
- `LINK_TIMEOUT_MS = 3000`：树莓派 1 Hz 保活，超过 3 秒没帧才算断链
- 火源去重：距离 < 0.2 dm 且间隔 < 3 s 视为同一帧，只触发一次
- 航程累加：相邻 `0x01` 位移 > 0.3 dm 才计入；收到 `MISSION_START` 或
  无人机进入 `TAKEOFF(2)` 时清零
- UART TX 缓冲 512 字节（上行 0x10 需要，不能是 0）

**C6 实现要点**（`c6_bridge/main/main.c`）：

- STA 连 `PiLink`，必须显式 `threshold.authmode = WIFI_AUTH_WPA_PSK`（否则 reason=211）
- `esp_wifi_set_ps(WIFI_PS_NONE)` 关省电
- 重连退避放在独立任务里，**WiFi 事件回调内不调用 `vTaskDelay`**
- 收到 TCP 字节原样写 UART，UART 字节原样发 TCP，**不补 `\n`、不改字节**

**一键启动按键**：板载 BOOT 键（ESP32-P4 **GPIO35**，按下为低）。

- **短按**（< 0.8 s）：切换题号 `M1 → M2 → … → M5 → M1`
- **长按 0.8 s**：用当前题号上行一帧 `0x10 MISSION_START`
- 屏幕右上角显示当前题号 `M2`，右侧信息栏顶部显示 `MISSION 2` + `HOLD:SEND` 提示

也可以用串口：敲 `1`~`6` 再回车，直接发对应任务号（免按键联调用）。

> ⚠ BOOT 键同时是下载模式的 strapping 脚：**上电复位瞬间按住它，板子会进下载模式**，
> 正常运行时按不受影响。烧录完松手即可。

## 屏幕

320×240 横屏，8 Hz 刷新：

- 左 240×200：场地 48×40 dm（5 px/dm），6 个街区 + 膨胀区、A* 航线（绿）、
  车（红点+朝向线）、**无人机航迹（深蓝）+ 当前位置（青色十字）**、火源（橙色双框）
- 右侧信息栏：**当前题号 MISSION n + HOLD:SEND 提示**、链路状态、无人机坐标、
  累计航程、无人机状态码、火源坐标、导航目标
- 顶部：车位姿 + 航向，**右上角显示当前题号 `M2`**（导航中变绿）

## 当前状态

已完成：

- 电机 / 编码器 / 速度环，原地转向 5% 速度下 90° 精度 ±1°（航向用陀螺仪）
- A* 路径规划 + 外接圆膨胀（r = 2.25 dm）
- 2.4" 屏幕：地图 + 航线 + 航迹 + 位姿
- **协议 v4 全链路**：C6 STA+TCP、P4 12B 帧解析、0x10 一键启动上行

未完成：

- 激光笔开关（`p4_car/main/main.c` 的 `mission_task` 里留了 TODO，等定 GPIO）
- 任务号选择菜单（现在串口直接敲 1~6；按键只发一个固定任务号）

## 联调（协议 §7.4）

1. 树莓派起 `pos_link`，C6 + P4 上电 → P4 屏幕 1 秒内 `LINK OK`
2. 树莓派 `ros2 topic pub --once /mission/status ...` → P4 屏幕状态码跟着变
3. `ros2 topic pub --once /mission/fire_target ...` → P4 收到火源，开始规划
4. 车端串口敲 `2` + 回车 → 树莓派 `ros2 topic echo /car/mission_cmd` 应收到 1 条

> 没有树莓派时想本地测：用 PC 开热点（SSID/密码改成 `PiLink`/`raspberry123`），
> 把 `c6_bridge/main/main.c` 里的 `SERVER_IP` 改成 PC 的热点网关地址（Windows 默认
> `192.168.137.1`），再在 PC 上起一个 TCP server 发 12 字节帧即可。

## 不要提交的东西

仓库根 `.gitignore` 已经覆盖了 `car/**` 下的：

```
sdkconfig  sdkconfig.old  .clangd  managed_components/
dependencies.lock  compile_commands.json  *.bin  .pio/
```

另外 `build/` 和 `.vscode/` 是全局忽略的。提交前跑一下 `git status` 确认没混进来。

## 已知问题

- `p4_car/main/car_board.h` 的中文注释有乱码（早前被非 UTF-8 工具写过），
  宏定义和代码全部正常，编译不受影响。待整理。
- 屏幕 `LCD_ROTATION` 需要按实际装配方向取 1 或 3（两者都是横屏，相差 180°）。
