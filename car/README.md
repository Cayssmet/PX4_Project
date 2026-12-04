# 消防车端代码（ESP32）

本目录存放 2023 电赛 G 题《空地协同智能消防》的**地面消防车**部分。
树莓派端代码在 `../src/`（不归本目录维护），K230 视觉在 `../k230/`。

> 本目录含 `COLCON_IGNORE`，树莓派 `colcon build` 会自动跳过，不影响 ROS 2 工作空间。

## 目录结构

```
car/
├── p4_car/      ESP32-P4 主控工程（ESP-IDF 5.3.5）: 底盘/里程计/陀螺仪/A*/屏幕
└── c6_bridge/   ESP32-C6 工程（ESP-IDF 5.3.5）: WiFi 收发，串口转发给 P4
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

⚠ 两个工程都必须用 **IDF 5.3.5**。换版本要重跑 `idf.py set-target`，否则 `build/` 里的
CMake 缓存会对不上（报 “source ... does not match the source ... used to generate cache”），
把 `build/` 删掉重新生成即可。

## 当前状态

已完成并验证：

- 电机 / 编码器 / 速度环（前馈 + PI）
- 原地转向：低速 5% 下 90° 精度 ±1°（航向用陀螺仪，编码器转向时打滑不可信）
- A* 路径规划 + 膨胀判定（车按外接圆 r=2.25 dm 膨胀街区）
- 2.4" 屏幕：场地地图 + 规划航线 + 车位姿，8 Hz 刷新
- C6 WiFi 桥（AP + UDP）与 P4 串口链路

未完成：

- 激光笔开关（`p4_car/main/main.c` 的 `mission_task` 里留了 TODO，等定 GPIO）
- **与树莓派协议尚未对齐**，见下节

## ⚠ 与树莓派通信协议的差异（待对齐）

树莓派端 `src/comm/pos_link` 已经定好了协议：

- 树莓派开热点 `PiLink`，地址 `192.168.50.1:5000`
- 车作为 **TCP 客户端**连上去
- 帧格式：12 字节定长二进制
  `AA 55 | 0x01 | seq | x(int16 LE) | y(int16 LE) | CRC16-CCITT(LE) | 0D 0A`

而本目录当前实现的是：

- C6 自己开热点 `FIRE-CAR`，树莓派当 STA 连车
- **UDP** 3333 端口，文本行 `FIRE,<x>,<y>`

两者不能互通。因为 `src/` 不归我们改，**正确做法是车这边改**：

1. `c6_bridge` 从 AP 改成 **STA**，连树莓派的 `PiLink`
2. UDP 改成 **TCP 客户端**，连 `192.168.50.1:5000`
3. 收到 12 字节帧后**原样**经 UART 转给 P4
4. `p4_car` 的 `link.c` 从解析文本行改成解析 12 字节帧（帧头/CRC 校验）

改动量：`c6_bridge/main/main.c` 约 80 行，`p4_car/main/link.c` 约 60 行。
在没对齐之前，车只能做本地测试（`NAV_DEMO_ENABLE=1` 的固定坐标路线）。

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
