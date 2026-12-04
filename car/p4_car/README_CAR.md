# WT9932P4-TINY 智能小车工程框架

主控：启明云端 **WT9932P4-TINY**（ESP32-P4）· ESP-IDF **v5.3.5** · 工程名 `fire`

---

## 一、框架分层结构

```
fire/
├── CMakeLists.txt              # 工程顶层（不用改）
├── sdkconfig                   # 编译配置
└── main/
    ├── CMakeLists.txt          # ★ 新加的 .c 必须登记到 SRCS 里
    ├── idf_component.yml       # 依赖 espressif/led_strip（WS2812 用）
    ├── car_board.h             # ★★ 接线与参数配置（唯一需要按硬件改的文件）
    ├── main.c                  # 应用层：入口 + 演示动作（只负责「下指令」）
    ├── motor.h / motor.c       # 电机驱动层：单个轮子 -100 ~ +100 速度
    ├── car.h   / car.c         # 底盘运动层：动作语义 + 互斥保护
    ├── car_task.h / .c         # 底盘控制任务：指令队列 + 固定周期 + 速度斜坡
    ├── selftest.h / .c         # 上电自检：逐轮验证「电机转向 ↔ 编码器」是否自洽
    └── status_led.h / .c       # 状态灯：颜色表示当前状态
```

分层原则：**越往下越不关心业务**。`motor` 只管一个轮子转多快，`car` 只管两个轮子怎么配合，
`car_task` 负责实时输出，`main` 才是你的业务逻辑。

---

## 二、FreeRTOS 架构

```
任意任务（app_main / 遥控 / 避障 / 巡线 …）
     │  car_post(dir, speed)          ← 线程安全、非阻塞
     ▼
 [指令队列]  xQueue（长度 CAR_CMD_QUEUE_LEN）
     │
     ▼
 底盘控制任务  car_ctrl（优先级 CAR_TASK_PRIO）
     │  固定 20ms 周期（vTaskDelayUntil，不累积漂移）
     │  取指令 → 算目标轮速 → 速度斜坡逼近 → 输出
     ▼
 car_set_wheel_speed()  →  motor_set_speed()  →  LEDC PWM
```

### 为什么这么设计

| 设计点 | 解决的问题 |
|---|---|
| **单写者**：只有控制任务输出电机 | 电机状态天然无竞态，控制回路上不用反复加解锁 |
| **指令队列**：`car_post()` 而非直接驱动 | 任意任务随时下指令，互不阻塞、互不抢占 |
| **固定周期** `vTaskDelayUntil` | 严格 20ms 节拍；`vTaskDelay` 会累积漂移 |
| **速度斜坡** | 把「瞬间全速」变成渐进加速，避免起步顿挫、轮子打滑、电池掉压复位 |
| **互斥锁**（`car.c`） | 即使别的任务直接调 `car_move()` 调试，也不会和控制任务抢电机 |
| **紧急刹车**：`car_emergency_stop()` | 清空队列 + **不走斜坡** + **闭锁**（闭锁期间 `car_post()` 一律返回错误，直到 `car_emergency_clear()`） |

> 斜坡步长：`CAR_RAMP_STEP_PCT = 8`，20ms 周期 → 0~100% 约 250ms。

> **死区补偿与斜坡的配合（重要）**：`motor.c` 把请求速度 `[1,100]` **线性映射**到
> 占空比 `[CAR_SPEED_DEADZONE_PCT, 100]`。早期版本用的是「钳位」（1~30% 一律抬到
> 30%），那会让斜坡在低速段**完全失效**——前 4 个周期占空比一模一样，减速时出现
> 80ms 平台期。改成线性映射后占空比随速度单调递增，斜坡才真正连续。
> 请求速度从 0 变到 1 时占空比仍会直接跳到死区值，这是电机物理特性决定的，无法避免。

---

## 三、接线配置（最重要的一步）

打开 `main/car_board.h`，把电机引脚从 `GPIO_NUM_NC` 改成你实际接的 GPIO。
本机用 AT8236（双 PWM，每路两根线）：

```c
/* --- 左轮（A 通道）--- 接 AT8236 的 AIN1 / AIN2 --- */
#define CAR_L_PWM    GPIO_NUM_NC   /* 双 PWM 模式不用，必须留 NC */
#define CAR_L_IN1    GPIO_NUM_17
#define CAR_L_IN2    GPIO_NUM_18

/* --- 右轮（B 通道）--- 接 AT8236 的 BIN1 / BIN2 --- */
#define CAR_R_PWM    GPIO_NUM_NC
#define CAR_R_IN1    GPIO_NUM_20
#define CAR_R_IN2    GPIO_NUM_21
```

> 本工程的电机驱动代码固定实现「双 PWM」这一种方式（AT8236 / L9110S / DRV8833
> 都是这个时序），没有再提供 TB6612 那种「PWM + 方向 + 使能」的开关。
> 换驱动板只需改引脚，不改代码。

> `GPIO_NUM_NC`（-1）= **尚未配置**。在填好之前，程序**绝不会驱动任何引脚**
> （避免踩到 USB / Flash 等复用脚），上电后状态灯黄色慢闪提示。
> 引脚请按 WT9932P4-TINY 官方 wiki 的引脚图或板子丝印，选真实可用的空闲 GPIO。

### 左右反了怎么办

`car_board.h` 第 3 节有一个总开关，它会**同时**交换电机和编码器：

```c
#define CAR_SWAP_LR    1    /* 0 = 按丝印接；1 = 左右对调 */
```

**不要只改一半**（只换电机不换编码器），那样闭环会立刻变正反馈跑飞。

### 单个轮子方向反了

如果只是**某一个**轮子前进变后退（不是左右整体搞反），改 `car_board.h` 第 3 节
对应分支里那一个 `MOTOR_INVERT`（`CAR_L_MOTOR_INVERT` 或 `CAR_R_MOTOR_INVERT`）。

> 这两个宏现在写在 `#if CAR_SWAP_LR / #else` 的两个分支里，因为交换左右时
> 它们必须和编码器方向**成组**一起变。改的时候看清楚自己在哪个分支。

---

## 三·五、本机配置：AT8236 双路驱动模块 + MG310P20 GMR 编码器

> 早期版本用的是 TB6612FNG（TK-MD220A-V1.0）。现已换成 **AT8236**：
> 单通道 H 桥、每路两根 PWM 输入（IN1/IN2），**没有 STBY、没有独立 PWM 脚**。
> 代码侧的改动：`car_board.h` 换模式与引脚，`motor.c` 删掉 STBY 相关代码，
> `car_task.c` 的急停不再拉 STBY（改为保持刹车）。其余逻辑一字未动。

### 引脚分配表（已写入 `car_board.h`，左排针从上往下数）

| 左排针脚号 | GPIO | 接到 |
|---|---|---|
| 1 | IO16 | **空**（原 TB6612 PWMA，AT8236 不需要） |
| 2 | IO17 | AT8236 左路 **AIN1** |
| 3 | IO18 | AT8236 左路 **AIN2** |
| 4 | IO19 | **空**（原 TB6612 PWMB） |
| 5 | IO20 | AT8236 右路 **BIN1** |
| 6 | IO21 | AT8236 右路 **BIN2** |
| 7 | IO22 | **空**（原 TB6612 STBY，AT8236 没有这个脚） |
| 18 | IO26 | 左编码器 **A** |
| 19 | IO27 | 左编码器 **B** |
| 20 | IO28 | 右编码器 **A** |
| 21 | IO29 | 右编码器 **B** |
| 25 | 3.3V | 两个编码器的 **VCC** |
| 9 / 14 / 26 | GND | 编码器 GND、AT8236 GND、电池负极（**必须共地**） |

> 想换别的引脚也行：只改 `car_board.h` 里的 `CAR_L_IN1/IN2`、`CAR_R_IN1/IN2`，
> 四个脚都是 LEDC 输出，任意空闲 GPIO 都能用（避开文末「刻意避开的引脚」）。

### 电源接法

| 来源 | 接到 |
|---|---|
| 电池组正极 | AT8236 **VM**（电机电源 + 芯片自身电源，**5.5 ~ 36V**） |
| 板子 3.3V 脚 | 模块上的 VCC（**如果模块有这个脚**）——有的模块没有，芯片逻辑由 VM 内部稳压 |
| 板子 3.3V 脚 | 两个编码器 VCC（→ A/B 输出摆幅即 3.3V，**不存在打坏 P4 的风险**） |

> ⚠ **电压下限提高了**：TB6612 是 2.5V 起，AT8236 最低 **5.5V**。
> 单节锂电（3.7V）、3 节干电池（4.5V）都推不动，至少 2 节锂电（7.4V）起步。
>
> ⚠ 电机**绝对不要**从板子的 5V / 3.3V 取电——那里带不动电机电流，会拉垮板子甚至烧 LDO。
> 电机电源必须独立电池组，但 **GND 必须和 P4 共地**，否则方向信号没有参考电平。
>
> ⚠ 第 25 脚标着「禁止输入 3.3V」，它是**电源输出**脚：拿它给编码器供电正合适，
> 但不要往里灌电。
>
> ⚠ AT8236 的电流能力比 TB6612 大得多（持续 3~4A / 峰值 6A，TB6612 只有 1.2A），
> 电机的堵转电流会**先烧电机**，所以第 13 节的堵转保护不要关。

### 刻意避开的引脚（都已在 `car_board.h` 注释里说明）

| 引脚 | 为什么不用 |
|---|---|
| **IO43** | SD CLK，做普通 IO **仅能输出** → 绝不能做编码器输入 |
| IO37 / IO38 | UART0 TXD/RXD → 占了就没有串口监视器 |
| IO36 / IO37 / IO38 | strapping 脚，上电被采样 |
| IO2 ~ IO5 | JTAG 复用（MTDI/MTMS/MTCK 等）→ 占了没法 JTAG 调试 |
| IO39 / IO40 / IO44~IO48 | SD 卡数据/命令脚 → 留给 SD 卡 |

### 驱动模式

电机驱动代码固定实现「双 PWM」，AT8236 直接就是这套时序，**无需任何模式开关**：

AT8236 真值表（`motor.c` 已按此实现）：

| IN1 | IN2 | 结果 |
|---|---|---|
| 占空比 | 0 | 正转（慢衰减） |
| 0 | 占空比 | 反转（慢衰减） |
| 0 | 0 | 滑行停止（coast），约 1ms 后自动进低功耗休眠 |
| 1 | 1 | 刹车（short brake，电机两端短接） |

> 另一路拉低（慢衰减）比「另一路拉高 + 占空比互补」（快衰减）更平稳、对电机更友好，
> 所以代码固定用慢衰减。快衰减响应更快但反向电动势更大，不适合这种带减速箱的小车。

**没有 STBY**：AT8236 没有待机脚，所以

- 如果模块上还印着 `STBY` / `ENA`，那多半是卖家套用了 TB6612 的板框，
  AT8236 本身的 8 个脚里没有待机脚，控制线只有 IN1/IN2；
  （**但请以你手上模块的丝印为准**：若模块确实把某根脚引出来做使能，且实测
  拉低会断开输出，请告诉我，我给 `car_board.h` 加回一个可选的使能脚。）
- 急停靠 **IN1=IN2=1 刹车**，且会**一直保持刹车**（TB6612 那种「拉低 STBY 整体断电」没有了）；
- `motor_standby(true)` 现在的含义是「两路拉低 → 滑行 + 休眠」，会取消刹车，
  所以**急停流程里不再调用它**（见 `car_task.c` 第 3 步）。

### 为什么换 AT8236（和 TB6612 的差别）

| 项目 | TB6612FNG | AT8236 |
|---|---|---|
| 通道数 | 双路（一颗管两个轮） | 单路（两个轮要两颗，双路模块 = 两颗同板） |
| 控制脚 | PWMA + AIN1/AIN2 + STBY | 只有 IN1/IN2，PWM 直接进 |
| 电机电压 | 2.5 ~ 13.5V | **5.5 ~ 36V** |
| 持续电流 | 1.2A | 3 ~ 4A |
| 峰值电流 | 3.2A | 6A |
| 待机 | STBY 脚拉低 | 两路都低约 1ms 自动休眠 |
| 限流 | 无（只能靠电机自身） | VREF/ISEN 可设，模块一般已接好 |
| 逻辑电平 | 3.3V 兼容 | 3.3V 兼容（VIH ≈ 1.5V） |

### 换完驱动必须做的 5 件事（否则车会跑歪或不动）

1. **接线照上面的表**：四根信号线（AIN1/AIN2/BIN1/BIN2）绝对不能接到 VM/GND 上；
2. **电池组 ≥ 5.5V**：AT8236 有欠压锁定，电压不够时电机一动不动，**这不是代码问题**；
3. **轮子悬空测方向**：`motor_set_speed(MOTOR_LEFT, 30)`，转反了就改 `CAR_L_MOTOR_INVERT`
   （右轮同理改 `CAR_R_MOTOR_INVERT`），不要靠重新接线硬掰；
4. **重新标定 `CAR_MAX_WHEEL_RPM`**：换了驱动，同样占空比下的转速会变
   （AT8236 内阻更低、压降更小，通常会更快）。不重标定，闭环前馈会系统性偏小/偏大；
5. **死区值重新试一下**：`CAR_SPEED_DEADZONE_PCT` 默认 30 是按旧驱动 + 这台电机凑出来的，
   换驱动后如果低速起步「嗡一下才走」或干脆不转，就微调这个值。

### 「上电就原地打转」怎么查（★ 换驱动后最常见）

**先分清两种打法：**

| 现象 | 原因 | 修法 |
|---|---|---|
| 两个轮子**都朝前**滚，但整车打转 | 差速/机械，不是接线 | 查是不是只有一个轮落地、轮距参数 |
| 一个轮朝前、一个轮朝后，**全速**对转 | 某一轮的「电机转向 ↔ 编码器」反了，闭环正反馈跑飞 | 见下方自检 |

代码里已经加了两道保险，不会再让它一直转下去：

- **反馈方向互斥保护**（`CAR_SIGN_PROTECT_ENABLE`）：目标要正转、编码器实测却在倒转，
  持续 600ms 就停车并闭锁，串口会报 `接线保护：左轮目标 +xxx rpm，实测却是 -xxx rpm`；
- **堵转保护**（原有）：占空比很高但转速≈0，同样停车闭锁。

**根治办法：跑一次自检。**

1. 打开 `main/car_board.h`，把 `CAR_SELFTEST_ON_BOOT` 改成 **1**；
2. **把车架起来，两个轮子悬空**（自检会让电机真的转）；
3. `idf.py -p COMx flash monitor`；
4. 串口会逐轮打印：`正转 +N counts，反转 -N counts`，然后直接给出结论，例如：

```
❌ 左轮 电机装反了：给正转命令，编码器却是负数。
   -> 把 car_board.h 里的 CAR_L_MOTOR_INVERT 改成 1
```

5. 按提示改宏，再跑一次自检确认两轮都 `✅ 自洽`；
6. 最后把 `CAR_SELFTEST_ON_BOOT` 改回 **0**，重新烧录，恢复正常演示。

**判定规则**（自检就是按这个判断的）：单独给某一轮「正转」命令时，编码器读数必须是**正**的；
给「反转」命令时必须是**负**的。反过来就说明这一路的电机线（或编码器 A/B）接反了。

> 改 `CAR_x_MOTOR_INVERT` 会同时翻转「输出方向」和「速度环看到的反馈符号」，
> 所以它是自检推荐的修法；只改电机线也能解决，但两者的组合关系要保持自洽 ——
> 拿不准就跑自检，它会告诉你当前配置到底自洽不自洽。

### 编码器接线（6 线电机）

MG310P20 GMR 款是 **6 根线**：2 根电机动力 + 4 根编码器。

| 线 | 接到 |
|---|---|
| 电机 +/− | AT8236 左路的 **OUT1/OUT2**、右路的 **OUT1/OUT2**（双路模块上看丝印 AOUT1/AOUT2、BOUT1/BOUT2） |
| 编码器 VCC | **优先 3.3V**（见下方安全警告） |
| 编码器 GND | 与 P4 共地 |
| A 相 | `CAR_ENC_L_A` / `CAR_ENC_R_A` |
| B 相 | `CAR_ENC_L_B` / `CAR_ENC_R_B` |

> 如果电机转向和预期相反：**先改 `CAR_L_MOTOR_INVERT` / `CAR_R_MOTOR_INVERT`**，
> 对 AT8236 也可以直接对调 OUT1/OUT2 两根线，效果一样。

> ✅ **电平安全已确认**：编码器 VCC 接板子的 3.3V 输出脚（左排针 25 号），
> A/B 输出摆幅就是 3.3V，**可直接接 P4 的 GPIO，无需电平转换**。
> （将来若改成 5V 供电，A/B 必须加电平转换，否则会打坏 P4 的 3.3V IO。）

### 编码器计数换算

```
输出轴一圈计数 = CAR_ENCODER_PPR × CAR_ENCODER_GEAR_RATIO × 4
```

已按你的电机填好：**500 × 20 × 4 = 40000 counts/圈**。

这个分辨率很高，两边都要考虑：

- **好处**：20ms 采样下 1 个计数 ≈ **0.075 RPM**，低速也能精确闭环
- **代价**：约 **0.75 圈**就撞一次 ±30000 的计数边界。所以编码器层依赖 PCNT 的 `accum_count` 做硬件累加，并额外做了**增量合理性检查**——驱动内部的 `accum_value` 是 `int`，约 5.3 万圈回绕一次，那一刻算出的增量会是天文数字；不拦的话 RPM 会瞬间爆表、闭环把电机猛抽一下。现在这种不可能出现的增量会被直接丢弃并重建基线。

`CAR_MAX_WHEEL_RPM` 还需**实测标定**（默认 300）：让车满速跑，看串口遥测里 100% 时稳定在多少 RPM，填进去。填小了会导致「100% 只跑到实际能力的一部分」。

### 闭环调速（已默认开启）

串口每 500ms 打印一行遥测，是调参的主要依据：

```
左 目标  60% 实测  178 rpm 输出  74% | 右 目标  60% 实测  181 rpm 输出  76%
```

调参顺序（别跳步）：

1. **先标定前馈**：把 `CAR_SPEED_KP` 和 `CAR_SPEED_KI` 都设 0，看纯前馈下各速度请求能跑到多少 RPM，据此校正 `CAR_MAX_WHEEL_RPM`
2. **加 Kp**：`CAR_SPEED_KP` 从 `0.2` 起逐步加大，直到「实测能跟上目标且不抖」；开始振荡就往回调
3. **加 Ki**：`CAR_SPEED_KI` 从 `0.3` 起，用来消掉稳态误差；出现低频摆动就减小它，或调小 `CAR_SPEED_INTEGRAL_MAX`

运行时可以随时切换对比：`car_set_speed_loop(false)` 回开环、`true` 回闭环（编码器没接好会返回 false）。

### 三个容易踩的坑（本框架已规避）

1. **`#if GPIO_NUM_NC >= 0` 是错的**：`GPIO_NUM_xx` 是枚举常量不是宏，`#if` 会把未定义标识符当 0，导致「未配置」被判成「已配置」。所以「某功能是否启用」一定用独立的 0/1 宏（以前 STBY 用 `CAR_TB6612_STBY_ENABLE`；换成 AT8236 后 STBY 整个删掉了，但同一个坑对所有「GPIO 是否配置」的编译期判断仍然成立）。`CAR_DRIVER_MODE` 这类必须是宏（`CAR_DRIVER_DUAL_PWM` 是 `#define`），才能在 `#if` 里正确比较。
2. **`%f` 不一定能打印**：ESP-IDF 默认 newlib nano printf 可能不支持浮点格式化，所以遥测用整数 RPM。
3. **PI 输出不能再走死区重映射**：`motor_set_speed()` 内部会做「速度→占空比」的死区重映射，而 PI 算出来的已经是占空比，所以另外提供了 `motor_set_output()` / `car_set_wheel_output()` 直通口。

---

## 三·六、闭环控制：速度环 + 位置环（串级）

> 这一节是第二节架构图在**有编码器时**的展开：第二节画的是开环路径，
> 有编码器后控制任务内部会走下面这套串级结构。

### 控制结构

```
位置目标(mm / 度)
    │  ① 位置环 motion.c：平方根速度规划
    │       v = min(巡航速度, sqrt(2·a·剩余距离))
    ▼
目标 (v, ω)
    │  ② 差速运动学：左轮 = v − ω·轮距/2，右轮 = v + ω·轮距/2
    ▼
左右轮目标 RPM
    │  ③ 速度环 pid.c：前馈 + PI
    ▼
占空比 → AT8236
```

两个环都在**同一个** 20ms 控制任务里串行计算，所以不存在两个任务抢电机的问题，也不需要环间同步。反馈都来自 500 线编码器：

| 环 | 目标 | 反馈 | 输出 |
|---|---|---|---|
| 位置环（外） | 位移 mm / 转角 度 | 里程计（编码器积分） | 目标 (v, ω) |
| 速度环（内） | 轮转速 RPM | 编码器实测 RPM | PWM 占空比 |

### 用位置指令

```c
/* 精确前进 300mm，55% 巡航速度，到位自动停 */
car_post_move_mm(300, 55);

/* 精确左转 90°（正数 = 逆时针 = 左转，负数 = 右转），到位自动停 */
car_post_turn_deg(90, 45);

/* 等它跑完，再判断结果 */
while (car_motion_busy()) { vTaskDelay(pdMS_TO_TICKS(20)); }
if (car_get_motion_state() != MOTION_DONE) { /* 超时或被中止 */ }
```

**为什么必须先 `car_motion_busy()` 再读状态**：位置指令是异步的，post 之后控制任务要等下一个周期才取走。如果 post 完立刻查状态，会读到**上一条指令遗留的 `MOTION_DONE`** 而误判完成。所以入队成功后会立刻标记 `MOTION_PENDING`，调用者只要「等到不 busy」，就一定是自己那条指令跑完了。

终态（`DONE` / `TIMEOUT` / `ABORTED`）会**保留到下一条指令**，不会被自动清掉，方便事后判断。

### 为什么用平方根规划而不是纯比例控制

```
v = min(巡航速度, sqrt(2·a·剩余距离))
```

根号里那一项就是「以减速度 a 刹车到 0 所需距离所对应的速度上限」。所以一进入减速区速度就自然平滑下降，**到目标点时速度刚好接近 0**，不会冲过头再倒回来。纯 P 控制（`v = Kp × 误差`）在高速接近时很容易过冲。

### 机械参数必须实测（否则定位不准）

| 宏 | 含义 | 怎么测 |
|---|---|---|
| `CAR_WHEEL_DIAMETER_MM` | 轮子直径（含胎） | 卡尺量；更准：让车直行 1 米，用 `encoder_get_turns()` 读圈数，则 直径 = 1000 / (圈数 × π) |
| `CAR_TRACK_WIDTH_MM` | 轮距（左右轮接地点中心距） | 直尺量。**填错会导致「转 90° 实际转过多/过少」** |

### 位置环调参

| 宏 | 作用 | 调法 |
|---|---|---|
| `CAR_POS_ACCEL_MM_S2` | 直线规划减速度 | 调小→更柔和但更慢；调大→更快但可能打滑 |
| `CAR_POS_ANG_ACCEL_DPS2` | 转向规划减速度 | 同上 |
| `CAR_POS_TOL_MM` | 直线到位容差 | 默认 5mm 足够（1 个计数 ≈ 0.005mm） |
| `CAR_POS_TOL_DEG` | 转角到位容差 | 默认 2° |
| `CAR_POS_TIMEOUT_MS` | 超时兜底 | 卡住/打滑/巡航速度小到推不动轮子时会超时，避免无限"努力"却不动 |

### 一个关键设计：闭环时前馈**不做死区补偿**

开环路径用死区补偿（把 1~30% 的请求抬到 30% 占空比）是必要的拐杖——没有反馈，只能硬凑。

但**闭环时如果也这么做，位置环的收尾阶段就毁了**：目标速度降到很低时，死区补偿会把占空比硬抬到 30%，小车会「窜一下」，定位精度全丢。

所以闭环路径的前馈是**线性**的，克服静摩擦死区完全交给 PI 的积分项——这也是 `CAR_SPEED_INTEGRAL_MAX` 留到 100 的原因（要给它足够的权限）。

### 里程计会累积误差

里程计是纯航迹推算，**没有外部绝对参考**：轮子打滑、轮径不准、轮距不准都会累积进去。短距离（几米内）精度够用；长距离精确导航需要额外传感器（IMU / 视觉 / 激光）。

---

## 四、编译烧录

先激活 IDF 5.3.5 环境，再进工程目录：

```powershell
. C:\esp\v5.3.5\esp-idf\export.ps1      # 若此脚本报错，见文末「环境问题」
cd "D:\ESP32 code\fire"
idf.py set-target esp32p4
idf.py build
idf.py -p COMx flash monitor            # COMx 换成你的串口
```

### 用哪个口看串口日志（WT9932P4-TINY）

板子有两个 Type-C：

| 丝印 | 名字 | 用途 |
|---|---|---|
| **FUSB** | 全速 USB（IO24/IO25，内置 USB-Serial-JTAG） | **烧录 + 看日志** ← 用这个 |
| HUSB | 高速 USB 2.0（专用 PHY） | 只是另一个 USB 口，不负责烧录 |

**可以，直接用 FUSB 就行**，不需要 USB-TTL 模块。它走的是 ESP32-P4 片内
USB-Serial-JTAG 外设，插上电脑会出现一个串口（设备管理器里显示
`USB 串行设备 (COMx)` 或 `USB JTAG/serial debug unit`）。

本工程 `sdkconfig` 里控制台相关配置是（无需改）：

```
CONFIG_ESP_CONSOLE_UART_DEFAULT=y              # 主控制台 = UART0
CONFIG_ESP_CONSOLE_SECONDARY_USB_SERIAL_JTAG=y # 次级控制台 = USB-Serial-JTAG
```

也就是说 **UART0（IO37/IO38）和 FUSB 会同时输出同一份日志**。
`ESP_LOGI` 打印的内容两边都能看到，所以直接用 FUSB 最省事。

> ⚠ 但 `idf.py monitor` 只能连**一个**口。用 FUSB 时记得在命令里指定它对应的 COM 号：
> `idf.py -p COMx flash monitor`，这里的 COMx 必须是 FUSB 那个（不是蓝牙串口，
> 也不是板子上没接的 UART 排针）。

### 三种看日志的方式

**① 最常用：`idf.py monitor`**（烧录后自动进入）

```powershell
idf.py -p COM9 flash monitor     # COM9 换成 FUSB 的串口号
# 退出：Ctrl + ]（不是 Ctrl+C）
```

**② 只想看日志，不重新烧录**

```powershell
idf.py -p COM9 monitor
```

**③ 不想用 IDF 环境**：VS Code 里装 `ms-vscode.vscode-serial-monitor`，
或用任意串口助手（波特率 **115200**，8N1，无流控）。

> 注意 USB-Serial-JTAG 是**虚拟串口**，波特率其实被忽略，写多少都能通；
> 但用 UART0 时必须是 115200。

### FUSB 不出串口怎么办

1. **换根线**：很多 Type-C 线只有电源没有数据线芯，这是最常见的原因；
2. **确认插的是 FUSB**，不是 HUSB；
3. 设备管理器里找带感叹号的设备 → 装 USB-Serial-JTAG 驱动（Win10/11 自带，一般不用装）；
4. 板子进下载模式：按住 **BOOT**（IO25）再按一下 **RST**，松开 BOOT；
5. 如果 FUSB 被别的程序占用（串口助手、上一个 monitor 没退出），先关掉。

---

## 五、怎么用这套框架写自己的逻辑

### 基本用法：下指令

```c
car_post(CAR_FORWARD, 60);     /* 60% 速度前进（非阻塞，立即返回） */
vTaskDelay(pdMS_TO_TICKS(2000));
car_post(CAR_RIGHT, 50);
vTaskDelay(pdMS_TO_TICKS(1000));
car_post(CAR_STOP, 0);
```

### 加一个自己的任务（推荐方式）

`main.c` 里有一个 `#if 0` 包起来的避障任务骨架，把 `0` 改成 `1` 即可参考：

```c
static void my_obstacle_task(void *arg)
{
    while (1) {
        int distance_cm = read_ultrasonic();
        if (distance_cm < 20) {
            car_post(CAR_SPIN_RIGHT, 50);     /* 太近，原地右转 */
        } else {
            car_post(CAR_FORWARD, 60);
        }
        vTaskDelay(pdMS_TO_TICKS(50));        /* 20Hz 决策 */
    }
}

/* 在 app_main 里创建： */
xTaskCreate(my_obstacle_task, "obstacle", 4096, NULL, 5, NULL);
```

多个任务各自 `car_post()` 是安全的——队列和互斥锁已经处理好同步。

### 紧急刹车

```c
car_emergency_stop();   /* 清空队列 + 闭锁；实际刹车在下个控制周期内完成（≤20ms） */

/* 闭锁期间所有 car_post() 都会被拒绝： */
car_post(CAR_FORWARD, 60);   /* -> ESP_ERR_INVALID_STATE，不会执行 */

car_emergency_clear();  /* 解除闭锁（目标会重置为 STOP，不会残留旧指令） */
```

> 为什么设计成**闭锁**而不是「下一条指令自动解除」：真车上
> 「刹车后被一条残留指令带走」远比「踩了不动」危险。

### 调试用：绕过队列直接驱动

```c
motor_set_speed(MOTOR_LEFT, 70);   /* 正数前进，负数后退，0 滑行停 */
motor_brake(MOTOR_RIGHT);          /* 刹车停住 */
car_move(CAR_FORWARD, 50);         /* 直接走动作语义，不走斜坡 */
```

> 注意：直接调用会和控制任务抢输出，只适合台架调试。正式逻辑请用 `car_post()`。

### 直行跑偏怎么修

```c
car_set_trim(10, 0);   /* 直行总往右偏 = 左轮偏慢，把左轮调快 10% */
```

### 加新文件

新建 `main/xxx.c` 后，**一定要**登记到 `main/CMakeLists.txt`：

```cmake
idf_component_register(
    SRCS "main.c" "motor.c" "car.c" "car_task.c" "status_led.c" "xxx.c"
    INCLUDE_DIRS "."
)
```

不登记的话文件不会被编译，链接时才会报 `undefined reference`。

---

## 六、状态灯含义

| 颜色 | 状态 | 含义 |
|---|---|---|
| 蓝色常亮 | `LED_STATE_IDLE` | 待机 |
| 绿色常亮 | `LED_STATE_RUNNING` | 运行中（有动作） |
| 红色常亮 | `LED_STATE_STOPPED` | 停止 |
| 红色快闪 | `LED_STATE_ERROR` | 出错 |
| **黄色慢闪** | `LED_STATE_UNCONFIGURED` | **引脚还没配置，去改 car_board.h** |

---

## 七、可调参数（都在 `car_board.h`）

| 宏 | 默认 | 说明 |
|---|---|---|
| `CAR_SWAP_LR` | 1 | **左右互换**：0 = 按丝印接，1 = 左轮用 IO20/21、右轮用 IO17/18（电机+编码器一起换） |
| `CAR_PWM_FREQ_HZ` | 20000 | PWM 频率，20kHz 避开人耳听觉，电机更安静 |
| `CAR_SPEED_DEADZONE_PCT` | 30 | 启动死区补偿；电机在小占空比下转不动，低于此值自动拉高 |
| `CAR_DEFAULT_SPEED_PCT` | 60 | 速度传 0 时用的默认值 |
| `CAR_TURN_SPEED_PCT` | 35 | 转弯内侧轮 = 外侧轮 × 该百分比（**速度请求**比例；因死区补偿，实际占空比比例更接近外侧，转弯比标称更急，想更缓就调小） |
| `CAR_SPIN_SPEED_PCT` | 55 | 原地旋转速度（速度传 0 时） |
| `CAR_CONTROL_PERIOD_MS` | 20 | 控制任务周期（50Hz） |
| `CAR_RAMP_STEP_PCT` | 8 | 斜坡步长，软启动/软停止快慢 |
| `CAR_TASK_STACK` | 4096 | 控制任务栈大小（字节） |
| `CAR_TASK_PRIO` | 6 | 控制任务优先级 |
| `CAR_CMD_QUEUE_LEN` | 8 | 指令队列长度 |
| `CAR_SELFTEST_ON_BOOT` | 0 | 上电跑逐轮自检（**排查接线用，正常后改回 0**） |
| `CAR_ENCODER_MONITOR` | 0 | 上电只读编码器、不驱动电机（**排查编码器用**） |
| `CAR_SIGN_PROTECT_ENABLE` | 1 | 反馈方向互斥保护：接线反导致闭环正反馈时停车闭锁 |
| `BOARD_LED_BRIGHTNESS` | 20 | 状态灯亮度 0~255 |

---

## 八、安全提醒

- ESP32-P4 的 IO 是 **3.3V 逻辑**，电机驱动板信号脚按 3.3V 接。
- **电机电源单独用电池组供电**，不要从板子的 USB 取电，否则烧录时会复位甚至烧板。
- 电机电源的 **GND 必须和 P4 的 GND 共地**，否则方向信号没有参考电平。
- 大功率电机建议在电机端子并一个 0.1µF 陶瓷电容 + 100µF 电解电容抑制干扰。
- 调试时先让轮子**悬空**测试方向，确认转向正确再落地。

---

## 九、环境问题备忘（本机实测）

**① Flash 大小设错了**
本板是 **16MB** Flash，但 `sdkconfig` 里是 `CONFIG_ESPTOOLPY_FLASHSIZE="2MB"`。
用 `idf.py menuconfig` → `Serial flasher config` → `Flash size` → `16 MB` 改掉。
（根目录的 `sdkconfig.defaults` 已写好 16MB，但只在首次生成 `sdkconfig` 时生效。）

**② IDF 5.3.5 的 `export.ps1` 会报错中断**

```
ERROR: tool xtensa-esp-elf has no installed versions.
```

原因：`C:\Espressif\tools\xtensa-esp-elf\` 下只有 `esp-14.2.0_20260121`，
缺 5.3.5 要求的 `esp-13.2.0_20250707`，而 `export.ps1` 会因此整体中断，
导致 `idf.py` 根本没进 PATH。

> ESP32-P4 是 RISC-V，用的是 `riscv32-esp-elf`（**13.2.0 这个版本是齐的**），
> 所以并不影响 P4 编译，纯粹是脚本的启动检查太严格。

修法（二选一）：
- 联网后补装：`python C:\esp\v5.3.5\esp-idf\tools\idf_tools.py install xtensa-esp-elf`
- 或改用 **IDF 5.5.5**（`C:\esp\v5.5.5\esp-idf`），工具链是完整的

**③ EIM 的目录布局和 `export.ps1` 期望的不一致**

本机是 ESP-IDF Installation Manager 装的：IDF 在 `C:\esp\vX.Y\esp-idf`，
venv 在 `C:\Espressif\tools\python\vX\venv`；
而 `export.ps1` 期望传统布局 `$IDF_TOOLS_PATH\python_env\idfX.Y_py3.13_env`。
所以别依赖 `export.ps1`——用 **VS Code 的 Espressif 插件**或 Espressif IDE 启动终端更省事。

**④ F12 跳不了函数定义（代码导航失效）**

症状：`Ctrl+Click` / `F12` 毫无反应，头文件下划线报红，但工程能正常编译。

原因不是代码，是**编辑器里没有 C/C++ 语言服务器**。VS Code 的扩展按**配置文件（Profile）**
隔离：本工程被关联到名为 **ESP32** 的 Profile（见 `%APPDATA%\Code\User\globalStorage\storage.json`
的 `profileAssociations`），而那个 Profile 里只有 `espressif.esp-idf-extension`
（只管构建/烧录）和 `ms-vscode.cpp-devtools`。

⚠ **`ms-vscode.cpp-devtools` 不是语言服务器**。它只是把「跳定义/找引用」包装成
GitHub Copilot 可以调用的工具，底层仍然去调 `ms-vscode.cpptools`；没装 cpptools 时它
自己就报 `The C/C++ extension is not installed. Please install the ms-vscode.cpptools extension`。
所以「装到所有配置文件」解决不了跳转。

正确做法（本工程已配好）：用 **clangd**。

1. ESP32 Profile 里装 `llvm-vs-code-extensions.vscode-clangd`；
2. `D:\ESP32 code\fire\.clangd` 指定编译数据库目录 `build/`，并 `Remove: [-f*, -m*]`
   去掉 IDF 编译命令里 clangd 不认识的 GCC 专有开关；
3. `.vscode/settings.json` 里 `C_Cpp.intelliSenseEngine` 设为 `disabled`，避免两个引擎互抢跳转；
4. 命令行自检（不依赖 VS Code）：

```powershell
& 'C:\Espressif\tools\esp-clang\esp-19.1.2_20250312\esp-clang\bin\clangd.exe' --check='main/motor.c'
# 期望看到：Loaded compilation database from .../build/compile_commands.json
#          Built preamble of size ... for file .../main/motor.c
```

改动 `.clangd` 或装完扩展后必须 `Ctrl+Shift+P` → **Developer: Reload Window**。
