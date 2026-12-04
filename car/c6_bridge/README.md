# ESP32-C6 WiFi 桥

车上的 WiFi 入口：树莓派 → WiFi(UDP) → C6 → UART → P4。

P4（ESP32-P4）没有射频，所以 WiFi 必须外挂。C6 只做**透明转发**，不解析协议，
协议都在 P4 侧（`main/link.c`）。

```
树莓派 (STA)  ──WiFi──>  C6 (SoftAP 192.168.4.1:3333)  ──UART──>  P4 (UART1)
                         收 UDP 原样转串口              解析 FIRE,<x>,<y>
```

## 接线

| C6 | P4 | 说明 |
|---|---|---|
| GPIO4 (TX) | **IO23 (RX)** | 交叉 |
| GPIO5 (RX) | **IO16 (TX)** | 交叉 |
| GND | GND | **必须共地** |
| 3.3V | 3V3 | 建议单独稳 3.3V，C6 发射峰值 ~350mA |

C6 的 USB 口是它自己的 UART0，用来烧录和看日志，不要拿它接 P4。

## 编译烧录（C6）

```powershell
. 'C:\Espressif\tools\Microsoft.v5.3.5.PowerShell_profile.ps1'
cd "D:\ESP32 code\fire\c6_bridge"
idf.py -p COMx flash monitor      # COMx 换成 C6 那个口
```

第一次进这个目录已经做过 `set-target esp32c6`；换电脑或删了 build 才需要重做。

开机应该看到：

```
I c6: 热点已开：SSID=FIRE-CAR 密码=12345678 信道=6，车 IP=192.168.4.1:3333
I c6: UART1 就绪：TX=4 RX=5 115200 8N1
I c6: UDP 已监听 3333，等待树莓派发数据
```

## 树莓派配置

**1. 连热点**（`/etc/wpa_supplicant/wpa_supplicant.conf`，或者 `nmcli`）：

```bash
sudo nmcli dev wifi connect FIRE-CAR password 12345678
```

**2. 给 wlan0 配静态 IP**，省掉 DHCP 的几秒钟，也避免 DHCP 失败：

```bash
# NetworkManager
sudo nmcli con mod FIRE-CAR ipv4.method manual \
     ipv4.addresses 192.168.4.2/24 ipv4.gateway 192.168.4.1
```

用 dhcpcd 的系统则写 `/etc/dhcpcd.conf`：

```
interface wlan0
static ip_address=192.168.4.2/24
static routers=192.168.4.1
```

> 不配静态 IP 也能用——C6 的 DHCP 会分一个 192.168.4.x 给你，
> 只是每次开机多 1~2 秒。

**3. 测试脚本**（树莓派上）：

```python
import socket, time

CAR_IP, CAR_PORT = "192.168.4.1", 3333
s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

while True:
    s.sendto(b"FIRE,23.0,31.0\n", (CAR_IP, CAR_PORT))   # 火源坐标，单位 dm
    time.sleep(0.1)
```

跑起来后车上串口应该刷：

```
I link: 火源坐标 (23.00, 31.00) dm
```

**4. 心跳**：正式流程里建议每 1 秒发一次 `PING\n`，P4 靠它判断链路还活着
（超过 1.5 秒没数据 = 链路断）。

## 协议

一行一条，`\n` 结尾，115200 8N1：

| 方向 | 内容 | 说明 |
|---|---|---|
| Pi → C6 → P4 | `FIRE,<x>,<y>` | 火源坐标，dm，0≤x≤48，0≤y≤40 |
| Pi → C6 → P4 | `PING` | 心跳 |
| P4 → C6 → Pi | 任意文本 | C6 原样回给最后一个发过包的 IP |

C6 不认识的走法：UDP 包没有换行时自动补一个；P4 收到不认识的行直接忽略。

## 排错

| 现象 | 先看哪里 |
|---|---|
| P4 屏幕一直 `LINK --` | 树莓派连上热点没有？`ping 192.168.4.1` |
| C6 串口没打印「客户端已连接」 | 树莓派 WiFi 没连上，或密码错 |
| P4 收到了但这行 `火源坐标` 不出现 | 检查 P4 `LINK_ENABLE` 是否为 1，UART 线是否交叉 |
| 数据乱码 | 波特率不是 115200；或 GND 没共地 |
| 偶发断连 | 换信道（1/11），或树莓派天线朝向、距离 |

## 已知限制

- 2.4G 现场干扰大，信道 6 是默认值，撞车就换 1 或 11
- 只支持一个客户端（虽然配置写了 2）
- 没有认证，谁连上都能发坐标——比赛够用，别接公网
