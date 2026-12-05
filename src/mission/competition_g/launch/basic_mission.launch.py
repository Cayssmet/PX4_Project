"""competition_g G 题基本部分（选项 1）一键 launch（v0.3.0）。

安全时序：

    t=0 s  lslidar_driver_node
    t=3 s  base_link -> laser 静态 TF + cartographer_node
    t=6 s  map_coordinate_node + px4_node（加载 px4_offboard.yaml）
           + 条件拉起 pos_link bridge_node（车端双向链路）
    t=8 s  basic_mission_node（蛇形巡逻任务层）

默认 enable_uplink=false：px4_offboard 只读遥测、拒绝一切飞控命令，适合
拆桨地面联调。实飞必须显式传 enable_uplink:=true。默认 enable_pos_link=true
（小车链路只收发坐标/状态，不下发急停或降落指令）。

用法：
    ros2 launch competition_g basic_mission.launch.py
    ros2 launch competition_g basic_mission.launch.py enable_uplink:=true
    ros2 launch competition_g basic_mission.launch.py field_scale:=0.4
    ros2 topic pub --once /mission/start std_msgs/msg/Bool "{data: true}"
    # 车端也可发 CarCommand mission_id=1（pos_link 转 /car/mission_cmd）
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    lidar_share = get_package_share_directory("lslidar_driver")
    cartographer_share = get_package_share_directory("cartographer_config")
    coordinate_share = get_package_share_directory("map_coordinate_provider")
    px4_share = get_package_share_directory("px4_offboard")
    pos_link_share = get_package_share_directory("pos_link")
    competition_share = get_package_share_directory("competition_g")

    lidar_serial_device = LaunchConfiguration("lidar_serial_device")
    enable_uplink = LaunchConfiguration("enable_uplink")
    enable_pos_link = LaunchConfiguration("enable_pos_link")
    takeoff_alt_m = LaunchConfiguration("takeoff_alt_m")
    field_scale = LaunchConfiguration("field_scale")
    hold_yaw_rad = LaunchConfiguration("hold_yaw_rad")
    map_frame = LaunchConfiguration("map_frame")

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
            "enable_pos_link",
            default_value="true",
            description="是否同时拉起 pos_link 小车双向链路（bridge）",
        ),
        DeclareLaunchArgument(
            "takeoff_alt_m",
            default_value="1.8",
            description="相对起飞点目标高度（m），题面 18 dm",
        ),
        DeclareLaunchArgument(
            "field_scale",
            default_value="1.0",
            description="巡逻航点缩比系数 0.2~1.0（小场地试飞用 0.4）",
        ),
        DeclareLaunchArgument(
            "hold_yaw_rad",
            default_value="0.0",
            description="px4_offboard 锁定的航向（ENU 弧度）",
        ),
        DeclareLaunchArgument(
            "map_frame",
            default_value="odom",
            description="定位/任务层统一坐标系",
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
    px4_params = os.path.join(px4_share, "config", "px4_offboard.yaml")
    pos_link_params = os.path.join(pos_link_share, "config", "pos_link.yaml")
    basic_mission_params = os.path.join(
        competition_share, "config", "basic_mission.yaml"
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
        parameters=[coordinate_params, {"map_frame": map_frame}],
    )

    # 原生位置环：XY/Z 位置交给 PX4 100 Hz 位置控制器，航向全程锁死。
    # 必须开启 use_message_interval=True + ev_msg_type="odometry"
    # （511 10 Hz TIMESYNC + 25 Hz LOCAL_POSITION_NED）。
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
                "control_mode": "position",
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

    # pos_link 的 console_script 名是 `bridge`（源码 pos_link/bridge_node.py:main）；
    # 节点名必须是 pos_link_bridge，否则 config/pos_link.yaml 加载不上。
    pos_link = Node(
        package="pos_link",
        executable="bridge",
        name="pos_link_bridge",
        output="screen",
        condition=IfCondition(enable_pos_link),
        parameters=[
            pos_link_params,
            {
                "uav_pose_topic": "/field/current_pose",
                "mission_status_topic": "/mission/status",
                "car_command_topic": "/car/mission_cmd",
            },
        ],
    )

    basic_mission = Node(
        package="competition_g",
        executable="basic_mission_node",
        name="basic_mission_node",
        output="screen",
        parameters=[
            basic_mission_params,
            {
                "takeoff_alt_m": ParameterValue(
                    takeoff_alt_m, value_type=float
                ),
                "field_scale": ParameterValue(field_scale, value_type=float),
                "hold_yaw_rad": ParameterValue(
                    hold_yaw_rad, value_type=float
                ),
                "map_frame": ParameterValue(map_frame, value_type=str),
            },
        ],
    )

    delayed_mapping = TimerAction(
        period=3.0,
        actions=[base_to_laser, cartographer],
    )
    delayed_control = TimerAction(
        period=6.0,
        actions=[coordinate, px4, pos_link],
    )
    # 等定位、飞控桥、车端链路全部稳定后再让任务层上线。
    delayed_mission = TimerAction(
        period=8.0,
        actions=[basic_mission],
    )

    return LaunchDescription(
        declare_args
        + [lidar, delayed_mapping, delayed_control, delayed_mission]
    )
