# v4 K230 视觉状态（k230_bridge -> 任务状态机）。
#
# off_x_m / off_y_m 为机体 FLU 系：前正、左正；height_m 为 K230 测得的
# 离地高度（m，向上为正）。flags 位含义由 k230_bridge 定义：
#   bit0=ALIGNED, bit1=LOST, bit2=HEIGHT_FIXED, bit3=LED_ON

std_msgs/Header header
bool online
bool found
bool confirmed
bool aligned
bool dropped
float32 off_x_m
float32 off_y_m
float32 height_m
uint16 flags
