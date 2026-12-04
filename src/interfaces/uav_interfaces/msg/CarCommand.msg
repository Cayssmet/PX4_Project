# v4 小车任务命令（pos_link 收到 MISSION_START 帧后发布）。
#
# mission_id 取值 1..5：
#   1 基本部分（18 dm 蛇形 + 1 Hz 坐标上报 + 返航降落）
#   2 发挥部分（巡逻 + 火源确认 + 10 dm 悬停 3 s 投放 + 断点续飞）
#   3 调试 A：原地起飞悬停 10 s 后垂直降落
#   4 调试 B：小方框 / 短航线巡航验证后返航降落
#   5 调试 C：原地起飞 + K230 视觉对准 + 10 dm 悬停 3 s 投放单项测试

std_msgs/Header header
uint8 mission_id
uint8 seq
