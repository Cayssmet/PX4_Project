# v4 K230 视觉命令（任务状态机 / k230_bridge -> K230）。
#
# mode：0=IDLE .. 6=LAND（中间枚举在 k230_bridge 与 K230 协议对齐时确定）。
# drop_authorized 必须由树莓派在 10 dm 稳停 3 s 后置 true，K230 不得自行投放。

std_msgs/Header header
uint8 mode
float32 height_m
float32 field_x_m
float32 field_y_m
float32 yaw_deg
bool drop_authorized
uint8 action_id
