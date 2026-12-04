# v4 飞控命令通道（任务状态机 -> px4_offboard）。
#
# enable_uplink=false 时 px4_offboard 必须拒绝所有命令；本消息只表达
# 意图，实际 MAVLink 帧由 px4_offboard 在串口线程里编码发送。

uint8 CMD_NONE=0
uint8 CMD_PREARM_STREAM=1
uint8 CMD_SET_OFFBOARD=2
uint8 CMD_ARM=3
uint8 CMD_LAND=4
uint8 CMD_DISARM=5
uint8 CMD_STOP_STREAM=6
uint8 CMD_RESET_OVERRIDE=7

std_msgs/Header header
uint8 command

# 命令序号，供上游去重/追踪；本节点不要求严格连续。
uint32 seq

# 目标高度（m，向上为正）。NaN 表示不修改当前目标高度。
float32 target_altitude_m
