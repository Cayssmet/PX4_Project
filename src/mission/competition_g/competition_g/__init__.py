"""competition_g：2023 电赛 G 题任务层（v0.3.0）。

交付两个节点：
- `basic_mission_node`：G 题基本部分（选项 1）自主巡逻（5 行蛇形 + 返航降落）；
- `offboard_test_node`：自动 Offboard 实飞验证（hover / line / box）。

所有安全决策都在无 ROS 依赖的 `basic_mission_logic` / `offboard_test_logic`
中，便于本机 pytest 全覆盖。
"""
