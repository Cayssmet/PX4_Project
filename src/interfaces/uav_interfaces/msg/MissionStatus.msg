# v4 任务状态快照（competition_g -> 地面站 / 记录 / pos_link）。
#
# state 严格对齐 docs/v4_总体方案与软件框架.md §五.1 的 UAV_STATE.state_code。

uint8 STATE_IDLE=0
uint8 STATE_READY=1
uint8 STATE_TAKEOFF=2
uint8 STATE_PATROL=3
uint8 STATE_FIRE_APPROACH=4
uint8 STATE_FIRE_DESCEND_HOLD=5
uint8 STATE_FIRE_DROP=6
uint8 STATE_RETURN_HOME=7
uint8 STATE_LANDING=8
uint8 STATE_DONE=9
uint8 STATE_ABORTED=10

# flags 位掩码。
uint8 FLAG_EV_READY=1
uint8 FLAG_ARMED=2
uint8 FLAG_FIRE_FOUND=4
uint8 FLAG_DROPPED=8
uint8 FLAG_MANUAL_OVERRIDE=16

std_msgs/Header header
uint8 state
uint8 active_mission_id
uint8 flags

# 当前航点下标从 0 开始；没有有效航线时保持 0。
uint16 current_waypoint_index
uint16 total_waypoints
