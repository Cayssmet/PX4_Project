"""pos_link v4 的 launch 入口。

    ros2 launch pos_link pos_link.launch.py
    ros2 launch pos_link pos_link.launch.py port:=5100
    ros2 launch pos_link pos_link.launch.py uav_pose_topic:=/map/current_pose

默认加载包内 `config/pos_link.yaml`；下面列出的参数可在命令行覆写，
其余参数（场地边界、去重窗口、火源连发次数等）直接改 YAML。
本包不拉起坐标源/任务状态机——那是上层的职责。没有输入时节点稳定打印等待日志。
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    port = LaunchConfiguration("port")
    period_ms = LaunchConfiguration("send_period_ms")
    uav_pose_topic = LaunchConfiguration("uav_pose_topic")
    input_topic = LaunchConfiguration("input_topic")
    fire_target_topic = LaunchConfiguration("fire_target_topic")
    mission_status_topic = LaunchConfiguration("mission_status_topic")
    car_command_topic = LaunchConfiguration("car_command_topic")

    config_file = PathJoinSubstitution(
        [FindPackageShare("pos_link"), "config", "pos_link.yaml"]
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "port", default_value="5000", description="TCP 监听端口（小车连这个端口）"
            ),
            DeclareLaunchArgument(
                "send_period_ms", default_value="1000", description="UAV_POS/STATE 周期，毫秒"
            ),
            DeclareLaunchArgument(
                "uav_pose_topic",
                default_value="/field/current_pose",
                description="无人机场地坐标（PoseStamped，米）",
            ),
            DeclareLaunchArgument(
                "input_topic",
                default_value="/pos_link/target",
                description="旧手敲坐标话题（PointStamped）",
            ),
            DeclareLaunchArgument(
                "fire_target_topic",
                default_value="/mission/fire_target",
                description="火源坐标（PointStamped，米）",
            ),
            DeclareLaunchArgument(
                "mission_status_topic",
                default_value="/mission/status",
                description="任务状态（uav_interfaces/MissionStatus）",
            ),
            DeclareLaunchArgument(
                "car_command_topic",
                default_value="/car/mission_cmd",
                description="上行任务启动命令（uav_interfaces/CarCommand）",
            ),
            Node(
                package="pos_link",
                executable="bridge",
                name="pos_link_bridge",
                output="screen",
                parameters=[
                    config_file,
                    {
                        "listen_port": ParameterValue(port, value_type=int),
                        "send_period_ms": ParameterValue(period_ms, value_type=int),
                        "uav_pose_topic": ParameterValue(
                            uav_pose_topic, value_type=str
                        ),
                        "input_topic": ParameterValue(input_topic, value_type=str),
                        "fire_target_topic": ParameterValue(
                            fire_target_topic, value_type=str
                        ),
                        "mission_status_topic": ParameterValue(
                            mission_status_topic, value_type=str
                        ),
                        "car_command_topic": ParameterValue(
                            car_command_topic, value_type=str
                        ),
                    },
                ],
            ),
        ]
    )
