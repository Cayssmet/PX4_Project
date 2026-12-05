# K230 侧 v4 协议对齐与改造清单（P0 → P1 → P2）

> **日期**：2026-12-05  
> **前置**：协议已冻结在 [`docs/protocols/K230_RPI_PROTOCOL_v4.md`](../docs/protocols/K230_RPI_PROTOCOL_v4.md)；CanMV 参考实现 [`k230_proto.py`](k230_proto.py)。  
> **约束**：本文件只给改造指导，**不直接修改 `k230/main.py`**（队友现场调试基线）。改完后请按 §4 自检并通知树莓派侧联调。

---

## 1. 当前 `main.py` 与 v4 的差距（按行号）

| 位置 | 现状 | v4 要求 |
| :--- | :--- | :--- |
| `main.py:82-88` | `STATE_IDLE..STATE_LAND` 已与 v4 一致 | 保留，作为 `proto.MODE_*` 的本地别名 |
| `main.py:90-92` | `DROP_STATES` + `MAGNET_RELEASE`，视觉自己判断“瞄准就抛” | **删除自投放路径**；只由 `CMD_DROP` 触发 |
| `main.py:94-97` | `FRAME_HEAD/TAIL`、`TX_LEN=7`、`RX_LEN=11` 裸帧 | 换成 `k230_proto` 的 `AA 55 + VER + TYPE + LEN + CRC16` |
| `main.py:131-137` | `fire_world_cm()` 把 `dx`（右）当“前”、`dy`（下）直接旋转 | 先 `cam_to_flu()` 得 FLU，再按 `yaw` 旋转 |
| `main.py:263-294` | `read_fc()` 按 11 字节裸帧解析 | `StreamParser.feed()` + `decode_cmd_*` |
| `main.py:296-308` | `send_target()` 发 7 字节 `0xAA valid err_x err_y 0x55` | 发 14 字节 `VISION_STATE`，20–30 Hz |
| `main.py:310-316` | `open_magnet()` 上电吸合 | 保留；上电默认吸合（安全态） |
| `main.py:318-336` | `update_magnet()` 在 PATROL/APPROACH/DROP 连续瞄准 4 帧就松开 | **删除**；改由 `DropSafetyController.handle_drop()` 驱动 |
| `main.py:338-349` | `open_uart()` GPIO11/12 UART2 115200 8N1 | 保留 |
| `main.py:386-392` | 默认 `STATE_PATROL` + 180 cm | 保留；补 1 s 断链回退 + `FLAG_HEIGHT_FIXED` |
| `main.py:401-477` | 主循环：读 FC → 找火源 → `send_target` → `update_magnet` | 读帧 → 按 TYPE 处理 → 发 VISION_STATE/HEARTBEAT/STATUS → 处理 CMD_DROP/CMD_RESET |
| `main.py:459-460` | 每帧都 `send_target` + `update_magnet` | `send_target` 改 `encode_vision_state`；删除 `update_magnet` |
| `main.py:461-465` | 只显示“已抛投” | 增加 LED 控制 + `FLAG_LED_ON` / `FLAG_DROP_ARMED` |
| `main.py:479-498` | 退出时按 `dropped` 决定电磁铁终态 | 保留；建议异常退出也保持吸合（除非已投放） |

---

## 2. P0：打通 v4 联调（必须最先做）

### P0-1 引入协议模块

- 把 `k230/k230_proto.py` 原样拷到 K230 文件系统（与 `main.py` 同目录），顶部加：
  ```python
  import k230_proto as proto
  ```
- **不要**改 `k230_proto.py` 的语法：它只用 `struct`、`math` 和基础类型，兼容 CanMV MicroPython；不要加 `from __future__`、dataclasses、typing、f-string。
- 删除 `main.py:94-97` 的 `FRAME_HEAD/FRAME_TAIL/TX_LEN/RX_LEN` 和 `main.py:263-308` 的裸帧收发函数。

### P0-2 下行：替换 `read_fc()`

```python
rx_parser = proto.StreamParser()

def read_fc(uart, parser, fc, controller):
    data = uart.read()
    if not data:
        return
    for msg_type, payload in parser.feed(data):
        if msg_type == proto.TYPE_HEARTBEAT:
            fc["last_cmd_ms"] = time.ticks_ms()
        elif msg_type == proto.TYPE_CMD_MODE:
            cmd = proto.decode_cmd_mode(payload)
            fc["state"] = cmd["mode"]
        elif msg_type == proto.TYPE_CMD_FLIGHT_STATE:
            cmd = proto.decode_cmd_flight_state(payload)
            fc["state"] = cmd["mode"]
            fc["height"] = cmd["height_cm"] if cmd["height_ok"] else 180
            fc["height_valid"] = cmd["height_ok"]
            fc["field_x"] = cmd["field_x_cm"]
            fc["field_y"] = cmd["field_y_cm"]
            fc["yaw"] = cmd["yaw_deg"]
            fc["last_state_ms"] = time.ticks_ms()
            controller.update_flight_state(
                cmd["mode"], cmd["field_x_cm"], cmd["field_y_cm"],
                cmd["height_cm"], cmd["height_ok"],
            )
        elif msg_type == proto.TYPE_CMD_DROP:
            cmd = proto.decode_cmd_drop(payload)
            accepted, reason = controller.handle_drop(
                cmd["action_id"], cmd["magic1"], cmd["magic2"], fc["state"]
            )
            if accepted:
                magnet.value(MAGNET_RELEASE)
                send_event_burst(proto.EVENT_DROP_DONE, cmd["action_id"], 0)
            elif controller.dropped and cmd["action_id"] == controller.last_action_id:
                # 3 帧重传的幂等重发，不再次驱动电磁铁
                send_event_burst(proto.EVENT_DROP_DONE, cmd["action_id"], 0)
            else:
                send_event_burst(proto.EVENT_DROP_REJECTED, cmd["action_id"], reason)
        elif msg_type == proto.TYPE_CMD_RESET_PAYLOAD:
            cmd = proto.decode_cmd_reset_payload(payload)
            ok, _reason = controller.handle_reset(
                cmd["action_id"], cmd["magic1"], cmd["magic2"], fc["state"]
            )
            if ok:
                magnet.value(MAGNET_HOLD)
                dropped = False
                led.value(0)
  ```

要点：
- 解析器**不要**在 `while len(rx_buf) >= RX_LEN` 里自己切；`StreamParser` 已处理分片/粘包/坏 CRC/假帧头。
- 收到任何合法帧都刷新 `fc["last_cmd_ms"]`，用于 1 s 断链回退。
- `CMD_FLIGHT_STATE` 超过 500 ms 未更新 → `fc["height"]=180`、`height_valid=False`，`VISION_STATE.flags` 置 `FLAG_HEIGHT_FIXED`。

### P0-3 上行：`send_target()` → `encode_vision_state()`

每帧（20–30 Hz）发：

```python
off_x, off_y = proto.cam_to_flu(err_x_right, err_y_down, CAM_ROT_DEG)
flags = 0
if aligned:            flags |= proto.FLAG_ALIGNED
if not found:          flags |= proto.FLAG_LOST
if not height_valid:   flags |= proto.FLAG_HEIGHT_FIXED
if led_on:             flags |= proto.FLAG_LED_ON
if state == proto.MODE_LAND: flags |= proto.FLAG_PAD_TARGET
if state == proto.MODE_DROP and not dropped: flags |= proto.FLAG_DROP_ARMED
if measured_fps < 15:  flags |= proto.FLAG_OVER_RATE

uart.write(proto.encode_vision_state(
    state, found, confirmed, dropped,
    off_x, off_y, height_cm, flags, seq,
))
seq = (seq + 1) & 0xFFFF
```

- `found/confirmed/dropped` 用 0/1；`dropped` 是锁存值，只有 `CMD_RESET_PAYLOAD` 清零。
- `IDLE/TAKEOFF/RETURN`：`found=0`、`off_x=off_y=0`、`flags=0`（不要输出有效目标）。
- `LAND`：目标为黑色起降垫，`flags` 置 `PAD_TARGET`；对准时置 `ALIGNED`。
- 另发 1 Hz `proto.encode_heartbeat()` 和 1 Hz `proto.encode_status(fps, drop_count, bad_crc, uptime_ms)`。
- 事件统一走 `send_event_burst(event, action_id, detail)`：**连发 3 帧，间隔 50 ms**；`FIRE_CONFIRMED`、`PAD_ALIGNED` 的 `action_id=0`。

### P0-4 删除私自投放

- 删除 `main.py:90-92` 的 `DROP_STATES` 自投放判断和 `main.py:318-336` 的 `update_magnet()`。
- 顶部加 `BENCH_SELF_DROP = False`；即使桌上调试也只能由树莓派发 `CMD_DROP`。
- 电磁铁上电默认 `MAGNET_HOLD`；任何异常/断链都保持吸合，不得自动释放。
- `DropSafetyController` 已封装：双魔数、`mode == STATE_DROP`、`dropped` 锁存、`action_id` 去重、`IDLE` 复位、80 cm 黑名单。

### P0-5 修正坐标变换（`fire_world_cm`，第 131-137 行）

当前实现把画面 `dx`（右）当成前向，且 `dy`（下）符号不明确。改为：

```python
def fire_world_cm(blob, img, height_cm, drone_x, drone_y, yaw_deg):
    err_x = pixel_offset_cm(blob.cx() - img.width() // 2, FOCAL_PX_X, height_cm)
    err_y = pixel_offset_cm(blob.cy() - img.height() // 2, FOCAL_PX_Y, height_cm)
    off_x, off_y = proto.cam_to_flu(err_x, err_y, CAM_ROT_DEG)
    yaw = math.radians(yaw_deg)
    cos_y = math.cos(yaw)
    sin_y = math.sin(yaw)
    return (
        drone_x + off_x * cos_y - off_y * sin_y,
        drone_y + off_x * sin_y + off_y * cos_y,
    )
```

- `CAM_ROT_DEG`：画面上方朝机头 = 0；相机顺时针转 90/180/270 就填对应值。
- 黑名单用场地坐标；离开 `STATE_DROP` 时把当前 `(field_x, field_y)` 加入 80 cm 黑名单，`IDLE` 复位时清空。

---

## 3. P1：满足发挥部分与可观测性

1. **示警 LED（GPIO3 / Pin 5）**：发现并确认火源时 `led.value(1)`、置 `FLAG_LED_ON`；投放完成或 `CMD_RESET_PAYLOAD` 后 `led.value(0)`。
2. **`STATE_LAND` 标记**：`select_pad()` 命中时 `found=1`、`flags |= FLAG_PAD_TARGET`；对准时 `FLAG_ALIGNED`；可发 `EVENT(PAD_ALIGNED)`。
3. **`FLAG_DROP_ARMED`**：`state == STATE_DROP and not dropped` 时置位，让树莓派知道电磁铁已吸合待投。
4. **`FLAG_OVER_RATE`**：统计最近 1 s 实际帧率，低于 15 Hz 置位；`STATUS.fps` 同步。
5. **黑名单**：抛包后火源仍亮，离开 `STATE_DROP` 时记录 80 cm 黑名单；`CMD_RESET_PAYLOAD` 清空；`VISION_STATE.dropped` 锁存到复位。
6. **高度失效**：`height_valid=0` 或 >500 ms 未更新 → 180 cm + `FLAG_HEIGHT_FIXED`；恢复有效后自动清除。
7. **`STATUS`**：1 Hz 上报 `fps/drop_count/bad_crc/uptime_ms`；`bad_crc` 取 `StreamParser.bad_crc`。

---

## 4. P2：接线、供电与现场检查

1. **共地**：树莓派 GND ↔ K230 GND ↔ CH340 GND ↔ 电磁铁电源 GND 必须共地；否则 CRC 偶发错误。
2. **电平**：K230 UART2 为 3.3 V TTL，禁止接 5 V；树莓派 GPIO14/15 也是 3.3 V。
3. **GPIO 分配**：串口 = 丝印 2 的 GPIO11(TX)/GPIO12(RX)；电磁铁 = Pin 7/GPIO2；LED = Pin 5/GPIO3（可在顶部改，但需同步文档）。
4. **电磁铁供电**：线圈独立 5 V/12 V + MOS/继电器 + 续流二极管；不要用 K230 3.3 V 直接驱动。
5. **CH340**：两个 CH340 可能同 VID/PID，udev 必须按物理 USB 口路径绑定；不要只写 `idVendor/idProduct`。
6. **树莓派串口**：`enable_uart=1`、必要时 `dtoverlay=disable-bt`、移除 `console=serial0`；用户加入 `dialout`。
7. **复制方式**：K230 通过 CanMV IDE 保存 `main.py` + `k230_proto.py` 到同一目录；用 `import k230_proto` 验证；文件必须是 LF。
8. **上电顺序**：先 K230 初始化 UART/电磁铁吸合，再启动树莓派桥节点；断电时电磁铁保持吸合（除非已投放）。

---

## 5. 改完后的 3 分钟自检（不接飞控）

1. K230 串口助手（USB-TTL）接 GPIO11/12，115200 8N1，确认每 40 ms 收到一帧 `AA 55 01 81 0E 00 ...`（20–30 Hz）。
2. 串口助手发 `CMD_MODE(4)` 的 Hex：`AA 55 01 01 01 00 04 5D BA`，再发 `CMD_DROP(1)`：`AA 55 01 05 03 00 01 A5 5A ?? ??`（CRC 用 `k230_proto.encode_cmd_drop(1)` 生成），确认电磁铁松开且回 3 帧 `EVENT DROP_DONE`。
3. 再发一次同一 `CMD_DROP(1)`，确认**不**再次动作，只回 `DROP_DONE` 或 `DROP_REJECTED(DUPLICATE_ACTION_ID)`。
4. 发 `CMD_RESET_PAYLOAD(1)`（仅 `CMD_MODE(0)` 后）：`AA 55 01 06 03 00 01 5A A5 ?? ??`，确认电磁铁重新吸合、`dropped=0`、黑名单清空。
5. 拔掉树莓派 TX，1 s 后确认 `VISION_STATE.flags` 出现 `FLAG_HEIGHT_FIXED`，且电磁铁状态不变。

---

## 6. 验收清单

- [ ] `k230_proto.py` 原样拷贝，`python3 -m py_compile k230_proto.py` 通过（CPython 兼容性检查）。
- [ ] `main.py` 不再出现 `FRAME_HEAD/FRAME_TAIL/TX_LEN/RX_LEN` 裸帧常量。
- [ ] 不再有“视觉连续瞄准 N 帧就松开电磁铁”的代码路径。
- [ ] `VISION_STATE` 20–30 Hz、`HEARTBEAT` 1 Hz、`STATUS` 1 Hz、事件 3×50 ms。
- [ ] `CMD_DROP` 的 5 种拒绝原因都能在串口助手上复现。
- [ ] `CMD_RESET_PAYLOAD` 只在 `IDLE` 生效。
- [ ] FLU 现场验证：正前 30 cm → `off_x≈+30`，正左 30 cm → `off_y≈+30`。
- [ ] 与树莓派 `k230_bridge` 的 TCP/串口联调通过，`/k230/fire_state` 无 NaN、`online` 正常翻转。
