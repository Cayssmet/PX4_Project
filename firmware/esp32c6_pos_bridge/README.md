# esp32c6_pos_bridge —— ESP32-C6 WiFi STA + TCP 透传与 pos_link v4 联调固件

独立的树莓派 ↔ ESP32-C6 TCP 通信验证与透传固件（不改动 `car/` 目录）。

## 特性
- **WiFi STA 连树莓派 `PiLink`**（显式 `WIFI_AUTH_WPA_PSK` 规避 `reason=211`，`WIFI_PS_NONE`，BSSID 锁定 + 连失 5 次自动解锁）
- **TCP Client 连 `192.168.50.1:5000`**（`TCP_NODELAY` + `SO_KEEPALIVE` + 断线自动重连）
- **UART1 纯字节双向透传**（`TX=GPIO4`, `RX=GPIO5`, `115200 8N1`，与 `car/c6_bridge` 同引脚，不补 `\n`）
- **USB 串口旁路监控与上行测试**：自动解析打印 `0x01 UAV_POS` / `0x02 FIRE_POS` / `0x03 UAV_STATE`；串口发字符 `'1'..'5'` 或按板载 BOOT 键（`GPIO9`）发送 3 帧 `0x10 MISSION_START`（魔数 `0x5A5A`），发 `'s'` 打印统计。

## 编译与烧录（ESP-IDF v5.5.3 PowerShell）

```powershell
. 'C:\Espressif\tools\Microsoft.v5.5.3.PowerShell_profile.ps1'
cd D:\09_PX4\PX4_Project\firmware\esp32c6_pos_bridge
idf.py set-target esp32c6
idf.py build
idf.py -p COM13 flash monitor
```
