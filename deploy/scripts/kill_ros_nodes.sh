#!/bin/bash
# 杀掉残留的 px4_offboard 节点，并复查串口占用。
#
# 为什么需要专门一个脚本（而不是直接 pkill）：
#   在 ssh 里敲 `pkill -f px4_node` 时，**远端 bash 自己的命令行里也含 "px4_node"**，
#   pkill 会连这条 ssh 会话一起杀掉 —— 表现是「命令无任何输出 + exit code 1」，
#   非常容易误判成脚本崩了。
#   把模式串写进文件再执行，模式串就不在调用者的命令行里了。
#
# 另一条纪律：不要在脚本末尾用 `bash x.sh | head`
#   SIGPIPE 会让脚本中途退出、末尾的清理不执行，留下僵尸进程继续占串口。
#
# 用法： bash kill_ros_nodes.sh [额外模式串 ...]
set +e

DEV="${DEV:-/dev/flight_controller}"

PATTERNS=(
    "lib/px4_offboard/px4_node"
    "ros2 run px4_offboard"
)
PATTERNS+=("$@")

for pat in "${PATTERNS[@]}"; do
    pkill -9 -f "$pat" 2>/dev/null && echo "已杀: $pat"
done

sleep 1
echo
echo "== 剩余 px4_node =="
pgrep -a -f "lib/px4_offboard/px4_node" || echo NONE
echo
echo "== 剩余 MicroXRCEAgent =="
pgrep -a -x MicroXRCEAgent || echo NONE
echo
echo "== 串口占用 =="
if command -v fuser >/dev/null; then
    fuser -v "$DEV" 2>&1 || echo "FREE ✅"
else
    echo "（没有 fuser，装一个： sudo apt install psmisc）"
fi
