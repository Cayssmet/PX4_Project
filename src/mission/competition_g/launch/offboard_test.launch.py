"""competition_g 自动 Offboard 实飞验证一键 launch（v0.2.0）。

安全时序：
    t=0 s  lslidar_driver_node
    t=3 s  base_link -> laser 静态 TF + cartographer_node
    t=6 s  map_coordinate_node + position_pid_node + px4_node
    t=8 s  offboard_test_node

默认 enable_uplink=false：px4_offboard 只读遥测、拒绝一切飞控命令。
实飞必须显式传 enable_uplink:=true；默认 auto_start=false，防止上电误飞。

用法：
    ros2 launch competition_g offboard_test.launch.py
    ros2 launch competition_g offboard_test.launch.py \
        enable_uplink:=true test_mode:=hover auto_start:=false
    ros2 topic pub --once /offboard_test/start std_msgs/msg/Bool "{data: true}"
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    lidar_share = get_package_share_directory("lslidar_driver")
    cartographer_share = get_package_share_directory("cartographer_config")
    coordinate_share = get_package_share_directory("map_coordinate_provider")
    pid_share = get_package_share_directory("position_pid_controller")
    px4_share = get_package_share_directory("px4_offboard")
    competition_share = get_package_share_directory("competition_g")

    lidar_serial_device = LaunchConfiguration("lidar_serial_device")
    enable_uplink = LaunchConfiguration("enable_uplink")
    test_mode = LaunchConfiguration("test_mode")
    takeoff_alt_m = LaunchConfiguration("takeoff_alt_m")
    auto_start = LaunchConfiguration("auto_start")
    hold_yaw_rad = LaunchConfiguration("hold_yaw_rad")
    control_mode = LaunchConfiguration("control_mode")
    enable_pos_link = LaunchConfiguration("enable_pos_link")

    declare_args = [
        DeclareLaunchArgument(
            "lidar_serial_device",
            default_value="/dev/wheeltec_laser",
            description="镭神 N10 串口设备（udev 固定名）",
        ),
        DeclareLaunchArgument(
            "enable_uplink",
            default_value="false",
            description=(
                "是否允许 px4_offboard 向飞控发命令；实飞必须显式传 true"
            ),
        ),
        DeclareLaunchArgument(
            "test_mode",
            default_value="hover",
            description="hover / line / box",
        ),
        DeclareLaunchArgument(
            "takeoff_alt_m",
            default_value="1.2",
            description="相对起飞点目标高度（m）",
        ),
        DeclareLaunchArgument(
            "auto_start",
            default_value="false",
            description="门控就绪后是否倒计时自动启动（实飞默认关闭）",
        ),
        DeclareLaunchArgument(
            "hold_yaw_rad",
            default_value="0.0",
            description="px4_offboard 锁定的航向（ENU 弧度）",
        ),
        DeclareLaunchArgument(
            "control_mode",
            default_value="position",
            description="px4_offboard 控制模式：position（PX4 原生位置环，推荐）/ velocity",
        ),
        DeclareLaunchArgument(
            "enable_pos_link",
            default_value="false",
            description="可选旁路：是否顺带拉起 pos_link 与小车通信（默认 false，不影响原起飞流程）",
        ),
    ]

    lidar_params = os.path.join(
        lidar_share, "params", "lidar_uart_ros2", "lsn10.yaml"
    )
    cartographer_config_dir = os.path.join(
        cartographer_share, "configuration_files"
    )
    coordinate_params = os.path.join(
        coordinate_share, "config", "coordinate_params.yaml"
    )
    pid_params = os.path.join(pid_share, "config", "position_pid_params.yaml")
    px4_params = os.path.join(px4_share, "config", "px4_offboard.yaml")
    offboard_test_params = os.path.join(
        competition_share, "config", "offboard_test.yaml"
    )

    lidar = Node(
        package="lslidar_driver",
        executable="lslidar_driver_node",
        name="lslidar_driver_node",
        output="screen",
        emulate_tty=True,
        parameters=[lidar_params, {"serial_port_": lidar_serial_device}],
    )

    base_to_laser = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="base_to_laser_static_transform",
        output="screen",
        arguments=[
            "--x", "0", "--y", "0", "--z", "0",
            "--roll", "0", "--pitch", "0", "--yaw", "0",
            "--frame-id", "base_link",
            "--child-frame-id", "laser",
        ],
    )

    cartographer = Node(
        package="cartographer_ros",
        executable="cartographer_node",
        name="cartographer_node",
        output="screen",
        arguments=[
            "-configuration_directory", cartographer_config_dir,
            "-configuration_basename", "n10_2d.lua",
        ],
        remappings=[("scan", "/scan")],
    )

    coordinate = Node(
        package="map_coordinate_provider",
        executable="map_coordinate_node",
        name="map_coordinate_node",
        output="screen",
        parameters=[coordinate_params],
    )

    pid = Node(
        package="position_pid_controller",
        executable="position_pid_node",
        name="position_pid_controller",
        output="screen",
        parameters=[pid_params],
    )

    # 高度走 position_z（目标由 CMD_PREARM_STREAM 写入），航向全程锁死；
    # 必须开启 use_message_interval=True + ev_msg_type="odometry"（511 10Hz TIMESYNC + 25Hz LPN）。
    px4 = Node(
        package="px4_offboard",
        executable="px4_node",
        name="px4_node",
        output="screen",
        emulate_tty=True,
        parameters=[
            px4_params,
            {
                "serial_device": "/dev/flight_controller",
                "baud": 115200,
                "enable_uplink": ParameterValue(enable_uplink, value_type=bool),
                "send_vision_position": True,
                "send_setpoint": True,
                "ev_msg_type": "odometry",
                "use_message_interval": True,
                "control_mode": ParameterValue(control_mode, value_type=str),
                "altitude_mode": "position_z",
                "target_altitude_m": ParameterValue(
                    takeoff_alt_m, value_type=float
                ),
                "hold_yaw_rad": ParameterValue(
                    hold_yaw_rad, value_type=float
                ),
                "print_status": True,
            },
        ],
    )

    offboard_test = Node(
        package="competition_g",
        executable="offboard_test_node",
        name="offboard_test_node",
        output="screen",
        parameters=[
            offboard_test_params,
            {
                "test_mode": ParameterValue(test_mode, value_type=str),
                "takeoff_alt_m": ParameterValue(
                    takeoff_alt_m, value_type=float
                ),
                "auto_start": ParameterValue(auto_start, value_type=bool),
            },
        ],
    )

    pos_link_node = Node(
        package="pos_link",
        executable="bridge",
        name="pos_link_bridge",
        output="screen",
        emulate_tty=True,
        condition=IfCondition(enable_pos_link),
        parameters=[
            PathJoinSubstitution(
                [FindPackageShare("pos_link"), "config", "pos_link.yaml"]
            )
        ],
    )

    delayed_mapping = TimerAction(
        period=3.0,
        actions=[base_to_laser, cartographer],
    )
    delayed_control = TimerAction(
        period=6.0,
        actions=[coordinate, pid, px4],
    )
    # 等定位、PID、飞控桥全部稳定后再让任务层上线。
    delayed_mission = TimerAction(
        period=8.0,
        actions=[offboard_test],
    )

    return LaunchDescription(
        declare_args
        + [lidar, pos_link_node, delayed_mapping, delayed_control, delayed_mission]
    )
