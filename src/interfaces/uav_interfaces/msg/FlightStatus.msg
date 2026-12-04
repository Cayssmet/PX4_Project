# v4 飞控状态快照（px4_offboard -> 任务状态机 / 地面站）。
#
# 所有时间字段只用本消息自身的 header.stamp；age 字段表示对应数据
# 已经多久没更新，单位毫秒。只有 height_valid=true 时才允许使用
# current_height / vertical_velocity。

std_msgs/Header header

# 串口、飞控心跳、LOCAL_POSITION_NED 均在超时阈值内。
bool communication_ok
bool armed
bool in_offboard

# PX4 custom_mode 拆解：bit16-23 主模式，bit24-31 子模式。
uint8 main_mode
uint8 sub_mode
string mode_name

bool failsafe
bool landed
bool airborne

# EV（ODOMETRY 331）健康：ESTIMATOR_STATUS 新鲜且姿态/水平速度/水平位置
# 测试通过；enable_uplink 且发送 EV 时还要求 /map/current_pose 新鲜。
bool ev_healthy
float32 pos_horiz_accuracy

# 相对起飞点高度（m，向上为正）与垂直速度（m/s，向上为正）。
float32 current_height
float32 vertical_velocity
bool height_valid
uint16 height_age_ms

# 人工接管永久熔断：进入过 Offboard 后飞控自行脱离 Offboard，且不是本节点
# 主动 CMD_LAND / CMD_STOP_STREAM / CMD_DISARM，则置 true 并拒绝反抢。
bool manual_override_latched

# 最近一次非 512 例行命令的 COMMAND_ACK（0/0 表示尚未收到）。
uint16 last_ack_cmd
uint8 last_ack_result
