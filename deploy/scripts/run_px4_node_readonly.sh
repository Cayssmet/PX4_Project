#!/bin/bash
# 只读模式验证 px4_offboard：启动节点 → 抓一条 /flight/status → 量频率 → 收工。
#
# 判据（三条全过才算通）：
#   1) communication_ok: true
#   2) /flight/status 稳定 10 Hz
#   3) 日志里「串口异常」计数 == 0
#
# 跑之前必须确认串口只有一个读者：MicroXRCEAgent 那个已退役的服务如果还在跑，
# 会和本节点抢 /dev/ttyUSB0 —— 两个读者各拿一半字节，表现是「ACK 偶尔有、状态永远不新鲜」。
set -e

WS="${WS:-$HOME/ros2_ws}"
DEV="${DEV:-/dev/flight_controller}"
LOG="${LOG:-/tmp/px4_node_readonly.log}"

source /opt/ros/jazzy/setup.bash
export PYTHONPATH=/opt/ros/jazzy/lib/python3.12/site-packages:${PYTHONPATH:-}
source "$WS/install/setup.bash"

echo "===== 0) 设备与占用 ====="
ls -l "$DEV" 2>&1 || { echo "❌ $DEV 不存在：CH340 没插，或插到了别的 USB 口（udev 规则按物理口绑定）"; exit 1; }
if pgrep -x MicroXRCEAgent >/dev/null; then
    echo "❌ MicroXRCEAgent 正在运行，它会抢同一个串口："
    pgrep -a -x MicroXRCEAgent
    echo "   先执行： sudo systemctl disable --now micro-xrce-agent"
    exit 1
fi
echo "✅ 没有 MicroXRCEAgent 在跑"
command -v fuser >/dev/null && { fuser -v "$DEV" 2>&1 || echo "✅ 设备无占用"; }

echo
echo "===== 1) 启动 px4_node（只读，不发任何控制量） ====="
ros2 run px4_offboard px4_node > "$LOG" 2>&1 &
NODE_PID=$!
trap 'kill -9 $NODE_PID 2>/dev/null || true' EXIT
sleep 8

echo "===== 2) 节点日志（跳过 ACK 刷屏） ====="
grep -v "ACK cmd=512 ACCEPTED" "$LOG" | head -15

echo
echo "===== 3) 抓一条 /flight/status ====="
timeout 20 ros2 topic echo /flight/status --once 2>&1

echo
echo "===== 4) 频率（8 秒） ====="
timeout -s INT 8 ros2 topic hz /flight/status 2>&1 | tail -3

echo
echo "===== 5) 串口异常计数（应为 0） ====="
grep -c "串口异常" "$LOG" || true

echo "===== done ====="
