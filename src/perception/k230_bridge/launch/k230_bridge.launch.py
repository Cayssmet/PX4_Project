"""k230_bridge v4 launch.

    ros2 launch k230_bridge k230_bridge.launch.py
    ros2 launch k230_bridge k230_bridge.launch.py transport:=tcp_server tcp_port:=5001
    ros2 launch k230_bridge k230_bridge.launch.py serial_device:=/dev/ttyAMA0

默认加载包内 `config/k230_bridge.yaml`。本 launch 只拉起桥节点，不拉起任务
状态机 / 飞控节点；没有 VisionCommand 时节点仍会以 2 Hz/10 Hz 发心跳和飞行
状态（高度无效位），K230 会退回默认 180 cm。
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    transport = LaunchConfiguration("transport")
    serial_device = LaunchConfiguration("serial_device")
    baudrate = LaunchConfiguration("baudrate")
    tcp_host = LaunchConfiguration("tcp_host")
    tcp_port = LaunchConfiguration("tcp_port")
    command_topic = LaunchConfiguration("command_topic")
    vision_topic = LaunchConfiguration("vision_topic")
    link_timeout_s = LaunchConfiguration("link_timeout_s")

    config_file = PathJoinSubstitution(
        [FindPackageShare("k230_bridge"), "config", "k230_bridge.yaml"]
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "transport",
                default_value="serial",
                description="serial / tcp_client / tcp_server",
            ),
            DeclareLaunchArgument(
                "serial_device",
                default_value="/dev/k230",
                description="CH340 /dev/k230（默认）或 GPIO UART /dev/ttyAMA0",
            ),
            DeclareLaunchArgument(
                "baudrate", default_value="115200", description="串口波特率"
            ),
            DeclareLaunchArgument(
                "tcp_host", default_value="127.0.0.1", description="TCP 客户端目标"
            ),
            DeclareLaunchArgument(
                "tcp_port", default_value="5001", description="TCP 端口"
            ),
            DeclareLaunchArgument(
                "command_topic",
                default_value="/k230/command",
                description="VisionCommand 输入",
            ),
            DeclareLaunchArgument(
                "vision_topic",
                default_value="/k230/fire_state",
                description="VisionState 输出",
            ),
            DeclareLaunchArgument(
                "link_timeout_s", default_value="1.0", description="断链判定秒数"
            ),
            Node(
                package="k230_bridge",
                executable="bridge",
                name="k230_bridge",
                output="screen",
                parameters=[
                    config_file,
                    {
                        "transport": ParameterValue(transport, value_type=str),
                        "serial_device": ParameterValue(
                            serial_device, value_type=str
                        ),
                        "baudrate": ParameterValue(baudrate, value_type=int),
                        "tcp_host": ParameterValue(tcp_host, value_type=str),
                        "tcp_port": ParameterValue(tcp_port, value_type=int),
                        "command_topic": ParameterValue(
                            command_topic, value_type=str
                        ),
                        "vision_topic": ParameterValue(
                            vision_topic, value_type=str
                        ),
                        "link_timeout_s": ParameterValue(
                            link_timeout_s, value_type=float
                        ),
                    },
                ],
            ),
        ]
    )
