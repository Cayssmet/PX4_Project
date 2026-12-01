# `tools/` 工具索引

这里放的是**排查、测试、分析用的独立脚本**，不属于 ROS 2 工作区（不参与 `colcon build`），
基本都是「直接开串口」或「离线读日志」的一次性/复用工具。

判断一个脚本该不该放这里：**它不需要 ROS 2 运行环境，只靠串口 / 文件 / 网络就能工作**。

---

## 0. 依赖怎么装

绝大多数脚本用到了第三方库，全部装进 `tools/.pylibs/`（已在 `.gitignore` 里，不入库）：

```bash
# 树莓派上（或本机）
python3 -m pip install --target <仓库>/tools/.pylibs pymavlink pyulog pyserial
```

然后每次运行前加一句 `PYTHONPATH`：

```bash
# Linux / 树莓派
export PYTHONPATH=<仓库>/tools/.pylibs:$PYTHONPATH

# Windows PowerShell
$env:PYTHONPATH="D:\09_PX4\PX4_Project\tools\.pylibs"
```

| 依赖 | 被谁用 |
| --- | --- |
| `pymavlink` | 所有 `px4_*.py`（除 `px4_link_quality.py`）、`health_probe.py`、`mavlink_probe.py`、`tlog_scan*.py` |
| `pyserial` | `px4_link_quality.py`、`k230_rate_probe.py`、`mavlink_usb_udp_bridge.py`、`px4_mag_cal.py`（`mavutil.mavserial` 需要） |
| `pyulog` + `numpy` | 所有 `ulog_*.py` |
| **纯标准库** | `proto_selftest.py`、`pos_link_sim.py`、`verify_frames.py` 之外的坐标库 |

> `px4_link_quality.py` 只有 `pyserial` 一个依赖，MAVLink 编解码用的是
> `src/flight/px4_offboard/px4_offboard/mavlink_codec.py`（零依赖，自己实现）。

---

## 1. ★ 日常必用（活跃）

| 脚本 | 一句话 | 典型用法 |
| --- | --- | --- |
| **`px4_preflight.py`** | **飞行前检查**（地面、装桨、未解锁）：链路 / 解锁状态 / 姿态是否水平（±0.6°）/ EKF 各创新比 / 磁强 \|B\| / 光流测距气压是否在发 / RC 通道与模式槽位 / **电机输出是否为零** / 关键参数对照。退出码 0 通过、1 告警、2 致命、3 连不上。 | `python3 tools/px4_preflight.py COM9` |
| **`px4_link_quality.py`** | **链路体检**：点名若干消息，量实际频率、帧间隔 p50/p95/max、往返延迟、上下行字节率、坏 CRC。**开跑前会检查串口有没有被别的进程抢占**，占着就拒绝运行。 | `python3 tools/px4_link_quality.py --dev /dev/flight_controller --seconds 60`<br>`... --rtt-only --seconds 30`（干净 RTT）<br>`... --lpn-hz 50 --att-hz 30`（余量测试） |
| **`px4_param.py`** | 绕过 QGC 直接读写飞控参数。处理了 PX4 两个坑：**INT32 参数当 float 位模式发（denormal）**、**`PARAM_SET` 只改 RAM 需补 `PREFLIGHT_STORAGE` 才存 flash**。 | `python3 tools/px4_param.py COM9 --get MPC_THR_HOVER,EKF2_EV_CTRL`<br>`... --set MPC_THR_HOVER=0.58`（自动存 flash）<br>`... --show EKF2_` / `--list` |
| **`px4_nsh.py`** | 经 MAVLink `SERIAL_CONTROL` 在飞控上跑 nsh 命令（等价于 QGC 的 MAVLink Console，但不用开 QGC）。 | `python3 tools/px4_nsh.py COM9 "uxrce_dds_client status"`<br>`... "listener distance_sensor -n 1"`<br>`... "uorb top -1" --seconds 3` |
| **`health_probe.py`** | 飞控体检（只读）：心跳/解锁/模式/姿态/电池 + `EKF_STATUS_REPORT` 的罗盘方差与 flags。 | `python3 tools/health_probe.py COM9` |
| **`proto_selftest.py`** | **三条自定义链路的唯一参考实现**（帧格式 + CRC + 编解码），33 项自检。改协议后先跑它。 | `python3 tools/proto_selftest.py` |
| **`pos_link_sim.py`** | 假 ESP32：连上树莓派的 `pos_link` 端口收帧、校验、打印。手边没有小车板子时用。 | `python3 tools/pos_link_sim.py --host 192.168.50.1`<br>`... --port 5100 --verbose` |
| **`k230_rate_probe.py`** | 实测 K230 视觉上报的真实帧率与抖动（判据：平均 ≥20 Hz 且帧间隔 p95 <80 ms）。**顺带能识别两条 CH340 是否插反**（收到 `0xFE/0xFD` 而不是 `AA 55` 就报警）。 | `python3 tools/k230_rate_probe.py --dev /dev/k230 --seconds 10` |
| **`verify_frames.py`** | 复核 ENU/FLU↔NED/FRD 的坐标换算（位置 `(y,x,−z)`、四元数两次 Hamilton 积、`yaw=π/2−yaw`）。改 `frames.py` 后跑它交叉验证。 | `python3 tools/verify_frames.py` |

---

## 2. 飞控标定与实测（2026-11-29 新增）

这一组是为了解决「起飞单向漂移 + 罗盘被拒收」做的实验工具，**结论已写进
`docs/调参进展_20261129.md`**，脚本留着以便复现。

| 脚本 | 一句话 | 备注 |
| --- | --- | --- |
| `px4_accel_cal.py` | 经 MAVLink 触发加速度计六面标定，实时打印 `STATUSTEXT` 的 `[cal] ...` 进度 | 依赖 STATUSTEXT 流；这台飞控的 USB 口是 Onboard 模式，**发不到** ⇒ 改用下面那个 |
| `px4_accel_cal_nsh.py` | 同上，但进度从 **nsh 控制台**回显（走 `SERIAL_CONTROL`），不依赖 STATUSTEXT | ✅ 这台机器上可用的那一版 |
| `px4_status_text_watch.py` | 单纯盯 `STATUSTEXT`，带超时退出 | 标定时辅助观察用 |
| `px4_gyrocal_test.py` | 陀螺仪标定「到底跑没跑」的**数值判据**：标定前后读 `CAL_GYRO*_XOFF/YOFF/ZOFF` 比数值，完全不依赖日志 | 3000 行日志也判不出的问题，用这个 8 秒判定 |
| `px4_motor_mag_test.py` | 拆桨电机磁干扰量化：`ACTUATOR_TEST` 驱动四电机，同时看 `SCALED_IMU` 的 \|B\| 与 EKF `mag_ratio` | ★ **必须拆桨**。这版固件不认 `MAV_CMD_DO_MOTOR_TEST(209)`，走 commander 的 `ACTUATOR_TEST` |
| `px4_ftp_pull.py` | 经 MAVLink FTP 从飞控 SD 卡拉 `.ulg` | `python3 tools/px4_ftp_pull.py COM9 /fs/microsd/log/sess107/log100.ulg ./log100.ulg` |
| `px4_mag_cal.py` | 罗盘六面标定：检测到机体确实在转才下发 `PREFLIGHT_CALIBRATION(param2=1)`，避开 PX4「35 s 内必须检测到旋转」的对时问题；标定前后对比 `CAL_MAG0_*` 判定是否真的写入 | `python3 tools/px4_mag_cal.py COM9 --auto-start --rotate 60`<br>串口走 `mavutil.mavserial()`（**不要**用 `mavlink_connection('COM9')`，会把串口当文件） |

---

## 3. 飞行日志离线分析（`.ulg`）

全部基于 `pyulog`，**不占串口**，可以在飞行后慢慢跑。

| 脚本 | 一句话 | 用法 |
| --- | --- | --- |
| `ulog_dig.py` | 快速盘点：列所有 topic 与消息数；看某 topic 的字段范围；模糊找 topic | `python3 ulog_dig.py <file.ulg>` / `--topic vehicle_local_position` / `--find pos` |
| `ulog_window.py` | 把若干 topic 重采样到统一时间轴，打印窗口内时序表；`--events` 只打状态切换点 | `python3 ulog_window.py <file.ulg> --from 0 --to 20 --hz 5` |
| `ulog_zoom.py` | 任意字段组合的高密度缩放视图（找翻转/突变的时刻） | `python3 ulog_zoom.py <file.ulg> --from 5 --to 6` |
| `ulog_innov.py` | 窗口内的 EKF 创新比、融合状态、位置设定值 | 定位「罗盘/光流/测距 有没有被拒收」 |
| `ulog_scan.py` | 批量扫描一批 `.ulg`，找「Position 模式起飞 / 炸机」特征 | `python3 tools/ulog_scan.py 'D:/09_PX4/_logs/*.ulg'` |

> ★ QGC 目录下的 tlog（`Documents/QGroundControl/Telemetry/*.tlog`）**不要相信它的时间戳**：
> 这台机器上多次出现 `LastWriteTime` 早于 `CreationTime`，也不代表「这次连接成功」。

---

## 4. 诊断留证 / 已退役（保留是为了能回看当时怎么排的）

这些东西**现在不要再用**，留着是因为它们记录了踩过的坑。

| 脚本 | 是什么 | 为什么退役 |
| --- | --- | --- |
| `mavlink_probe.py` | 早期光流/测距探针：看 `SYS_STATUS` 的 OPTICAL_FLOW/LASER_POSITION 位 + 有没有 `DISTANCE_SENSOR` 在流 | MTF-01 已接入并稳定，日常用 `px4_nsh.py "uorb top"` 更快 |
| `px4_quickread.py` / `px4_quickread2.py` | 一次性读关键状态/固件版本/校准状态 | 被 `px4_param.py --get` 和 `health_probe.py` 取代 |
| `px4_metadata_probe.py` | 读飞控组件元数据（判定执行器元数据在飞控里还是云端） | 问题已结案 |
| `mtf01_fix.py` | MTF-01 光流测距连通性修复（观测 `MAV_1_*` 参数族） | 光流已通 |
| `param_set_via_bridge.py` | 经 UDP 桥改参数（不独占 COM 口） | `px4_param.py` 直连更直接；UDP 桥本身也退役了 |
| `set_proto_ver.py` | 改 `MAV_PROTO_VER` | **实测无效**，脚本头已写明「保留仅为留证」 |
| `mavlink_usb_udp_bridge.py` | 把飞控 USB 串口字节桥到 UDP 14550，绕开 QGC 5.0.8「打开串口却不读数据」的故障 | 只是给 QGC 的 bug 打的补丁；现在改用 `px4_offboard` 直连，日常可不用 |
| `bridge_supervise.cmd` / `start_qgc_with_bridge.cmd` / `qgc_auto_connect.ps1` / `启动QGC_自动连接.cmd` | 上面那个桥的 Windows 启停包装（含计划任务 `PX4_QGC_Bridge`） | 同上 |
| `tlog_scan.py` / `tlog_scan2.py` | 离线扫 QGC 遥测日志（查消息频率、参数、ACK） | 已被「直接读 `.ulg`」取代，`.ulg` 信息更全 |
| `setup_px4_msgs.sh` | 拉 `px4_msgs`（`release/1.17`）到 `src/px4_msgs/` | **uXRCE-DDS 路线退役**（飞控 `UXRCE_DDS_CFG=0`），现在走 MAVLink，不需要 `px4_msgs` |

---

## 5. 三个必踩的坑（写在这里省得再查）

### 5.1 串口只能有一个读者

两个进程同时开 `/dev/ttyUSB0`（或 `COM9`）时，**内核把字节分给其中一个**，
结果是**每个读者都只拿到一半字节、每一帧都是坏的**。

症状看起来完全不像"抢串口"：

```
频率只有 0.1 Hz（应该 25 Hz）
坏 CRC 359 个
解析出根本不存在的消息 ID（6909030、131844 ...）
解析器丢弃 6 万个字节
```

这类现象**第一嫌疑永远是「还有没有别人在开这个口」**，不是线坏了、不是波特率不对。

排查：

```bash
pgrep -a -x MicroXRCEAgent          # 那个已退役的 XRCE 服务，历史惯犯
sudo systemctl disable --now micro-xrce-agent
fuser -v /dev/ttyUSB0              # 再确认一遍
ls -l /proc/<pid>/fd               # 看某个进程是不是开着 tty
```

`px4_link_quality.py` 已经把这一步做成**开跑前的强制检查**了。

### 5.2 `pkill -f` 会杀掉你自己

`pkill -f MicroXRCEAgent` 会匹配到**正在跑这条命令的 ssh/bash**（它的命令行里也含这个词），
表现为「命令无任何输出、exit code 1」，非常容易误判成脚本崩了。

- 用 `pkill -x <进程名>`（按可执行文件名精确匹配）
- 或把模式串写进 `.sh` 文件再 `scp` 上去执行

顺带：`bash script.sh | head -20` 会让脚本中途吃 SIGPIPE，**脚本末尾的清理不执行**，
留下僵尸进程接着占串口。测完一定 `fuser -v` 复查。

### 5.3 PX4 的两个协议坑

1. **INT32 参数是按 float 的位模式发的**（denormal），`103` 会显示成 `1.44e-43`。
   读的时候要 `struct.unpack('<i', struct.pack('<f', value))[0]` 还原。
2. **`PARAM_SET` 只改 RAM，不写 flash** ⇒ 必须补发 `MAV_CMD_PREFLIGHT_STORAGE(245) param1=1`。
   QGC 每次都替你发了，所以直接用 MAVLink 写参数时才会掉进这个坑。

`px4_param.py` 两个都处理了。

---

## 6. 想加新工具？

1. 先判断它属于哪一组，加到本文件对应表格（**一句话 + 典型用法**）。
2. 只依赖标准库的优先；要第三方库的，写进 §0 的依赖表。
3. 头注释里写清「**存在理由**」—— 为什么非要有这个脚本，解决什么具体问题。
   这一条比代码本身重要，半年后没人记得当时在排什么。
