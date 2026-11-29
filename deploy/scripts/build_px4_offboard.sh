#!/bin/bash
# 在树莓派上编译 px4_offboard 并检查产物。
#
# 为什么非要有这个脚本：`colcon build` 在这里会报
#   ModuleNotFoundError: No module named 'ament_package'
# 原因不是没装 ament，而是 `/opt/ros/jazzy/setup.bash` 只把 ROS 的 Python 路径加到
# `AMENT_PREFIX_PATH` 相关变量里，`colcon` 起子进程时 `PYTHONPATH` 仍然是系统的那份。
# 必须**显式**把 `/opt/ros/jazzy/lib/python3.12/site-packages` 塞进 PYTHONPATH。
#
# 另：本脚本**不要**加 `set -u` —— `/opt/ros/jazzy/setup.bash` 里有未定义变量
# （如 AMENT_TRACE_SETUP_FILES），`set -u` 下会直接 `未绑定的变量` 退出。
set -e

WS="${WS:-$HOME/ros2_ws}"
PKG="${PKG:-px4_offboard}"

source /opt/ros/jazzy/setup.bash
export PYTHONPATH=/opt/ros/jazzy/lib/python3.12/site-packages:${PYTHONPATH:-}
if [ -f "$WS/install/setup.bash" ]; then
    source "$WS/install/setup.bash"
fi

cd "$WS"
rm -rf "build/$PKG" "install/$PKG"
colcon build --packages-select "$PKG" --symlink-install \
    --event-handlers console_direct+ 2>&1 | tail -30

echo "---- install tree ----"
ls -l "install/$PKG/lib/$PKG" 2>/dev/null || echo "(no lib dir)"
ls "install/$PKG/share/$PKG" 2>/dev/null || echo "(no share dir)"
