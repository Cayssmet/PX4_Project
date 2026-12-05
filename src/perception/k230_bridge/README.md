# k230_bridge v2.0.0 —— 树莓派 ↔ K230 视觉桥

## 1. 这个包负责什么

| | |
|---|---|
| **负责** | 把 `uav_interfaces/VisionCommand` 编码成 v4 串口/TCP 帧；把 K230 的 `VISION_STATE`/`EVENT`/`STATUS` 解码成 `VisionState`；维护 2 Hz 心跳、10 Hz 飞行状态、模式连发、投放双确认、1 s 断链判定 |
| **不负责** | 图像处理、火源识别、视觉伺服、电磁铁 GPIO —— 全部在 K230 上（CanMV） |
| **不负责** | 任务状态机 / 飞控控制 —— 由 `competition_g`、`px4_offboard` 负责 |

**协议权威文档**：[`docs/protocols/K230_RPI_PROTOCOL_v4.md`](../../../docs/protocols/K230_RPI_PROTOCOL_v4.md)  
**K230 侧参考实现**：[`k230/k230_proto.py`](../../../k230/k230_proto.py)  
**队友改造清单**：[`k230/PROTOCOL_V4_TODO.md`](../../../k230/PROTOCOL_V4_TODO.md)

## 2. 数据流

```text
/k230/command  (uav_interfaces/VisionCommand)
        │
        ▼
   bridge_node ── bridge_core（纯逻辑）── transport
        │                                  ├─ SerialTransport  /dev/k230 (CH340) | /dev/ttyAMA0
        │                                  ├─ TcpClientTransport
        │                                  └─ TcpServerTransport
        ▼
/k230/fire_state (uav_interfaces/VisionState)
```

- `protocol.py`：帧编解码、CRC、`StreamParser`、8 条冻结 Hex 向量。
- `transport.py`：抽象基类 + 串口/TCP 客户端/TCP 服务端。
- `bridge_core.py`：**不 import rclpy**，纯 Python 状态机，可在笔记本上直接单测。
- `bridge_node.py`：薄 ROS 2 包装（节点名 `k230_bridge`）。
- `k230_mock.py`：基于 `k230/k230_proto.py` 的离线模拟器，支持 TCP/串口。

## 3. 编译与运行

```bash
source /opt/ros/jazzy/setup.bash
cd ~/ros2_ws
colcon build --packages-select uav_interfaces k230_bridge
source install/setup.bash

# 默认 USB-CH340（udev 按物理 USB 口固定为 /dev/k230）
ros2 launch k230_bridge k230_bridge.launch.py

# GPIO UART 备用（/dev/ttyAMA0）
ros2 launch k230_bridge k230_bridge.launch.py serial_device:=/dev/ttyAMA0

# TCP 兜底：树莓派监听，K230 连入
ros2 launch k230_bridge k230_bridge.launch.py transport:=tcp_server tcp_port:=5001

# TCP 兜底：K230 当服务端，树莓派连出
ros2 launch k230_bridge k230_bridge.launch.py transport:=tcp_client tcp_host:=192.168.50.20 tcp_port:=5001
```

参数全表见 `config/k230_bridge.yaml`；节点名必须保持 `k230_bridge`。

## 4. 话题

| 方向 | 话题 | 类型 | 说明 |
| :--- | :--- | :--- | :--- |
| 订阅 | `/k230/command` | `uav_interfaces/VisionCommand` | `mode`、`height_m`、`field_x/y_m`、`yaw_deg`、`drop_authorized`、`action_id` |
| 发布 | `/k230/fire_state` | `uav_interfaces/VisionState` | `online`、`found`、`confirmed`、`aligned`、`dropped`、`off_x/y_m`、`height_m`、`flags` |

- 断链 > `link_timeout_s`（默认 1.0 s）→ 发布 `online=False`，之后每 1 s 重复一次。
- `height_m` 为 `NaN`/≤0/超范围 → `CMD_FLIGHT_STATE.height_valid=0`，K230 退回 180 cm 并置 `FLAG_HEIGHT_FIXED`。
- **投放**：只有 `drop_authorized=True` 的上升沿或 `action_id` 变化才连发 3 帧 `CMD_DROP`；同一 `action_id` 不会重复触发。K230 仍会二次校验双魔数 + `mode==DROP` + 未投放。

## 5. 离线模拟器

### 5.1 TCP 本机闭环（推荐）

```bash
# 终端 A：桥节点监听
ros2 launch k230_bridge k230_bridge.launch.py transport:=tcp_server tcp_port:=5001

# 终端 B：模拟器连入（25 Hz 视觉，目标已对准）
ros2 run k230_bridge k230_mock --transport tcp_client --port 5001 --aligned

# 终端 C：看状态
ros2 topic echo /k230/fire_state

# 终端 D：授权投放
ros2 topic pub --once /k230/command uav_interfaces/msg/VisionCommand \
"{mode: 4, height_m: 1.0, field_x_m: 1.2, field_y_m: 0.8, yaw_deg: 0.0, drop_authorized: true, action_id: 1}"
```

预期：模拟器 `drop_count=1`，`/k230/fire_state.dropped=true`，桥节点 `drop_done` 统计 +1（模拟器连发 3 帧事件，桥按事件去重只计一次）。

### 5.2 串口模拟

```bash
# K230 侧模拟器接 USB-TTL；树莓派侧用真实 UART
ros2 run k230_bridge k230_mock --transport serial --device /dev/ttyUSB0 --aligned
```

### 5.3 模拟器选项

| 参数 | 默认 | 说明 |
| :--- | :--- | :--- |
| `--transport` | `tcp_client` | `serial` / `tcp_client` / `tcp_server` |
| `--aligned` | off | 目标始终在画面中心，便于测投放 |
| `--no-fire` | off | 关闭火源目标 |
| `--no-pad` | off | 关闭 LAND 起降垫目标 |
| `--mode` | `2` | 初始模式（2=PATROL） |
| `--fps` | `25` | VISION_STATE 频率（20–30） |
| `--self-drop` | off | 仅台架；仍必须收到合法 `CMD_DROP` |
| `--proto-path` | 自动查找 | 指定 `k230/k230_proto.py` |

## 6. 测试

```bash
cd ~/ros2_ws/src/perception/k230_bridge
python3 -m pytest test -q
```

覆盖：

- CRC 标准检查值 `0x29B1` 与仓库既有向量 `0x2E0E`；
- 8 条冻结 Hex 向量与协议文档逐字节一致；
- 分片、粘包、假帧头、坏 CRC、坏 VER、超长 LEN 的单字节重同步；
- `k230_proto.py` ↔ `protocol.py` 双向逐字节互通；
- `cam_to_flu` 0/90/180/270°；
- 投放 5 种拒绝场景（坏魔数/错模式/已投放/重复 action_id/硬件故障）；
- 2 Hz/10 Hz 节拍、模式连发 2 帧、投放 3 帧去重、1 s 断链；
- TCP 回环端到端（`BridgeCore` ↔ `k230_mock`）。

## 7. 安全边界

- 本包**不**解析图像，也不直接驱动电磁铁；投放动作最终由 K230 执行。
- K230 默认 `BENCH_SELF_DROP=False`，没有树莓派授权绝不投放。
- 断链、高度无效、CRC 错误都不会触发投放；电磁铁保持吸合。
- 地面测试一律拆桨；电磁铁测试用假负载。
