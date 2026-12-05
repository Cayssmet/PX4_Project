"""position_pid_controller v2.0.0 的 ROS 2 接口与失效保护集成测试。

覆盖 v4 的 `/pid/visual_mode` + `/k230/fire_state`（VisionState）双模接口、
平面加速度斜坡限幅、以及任一输入失效时立即零速且不回退到另一模式。
"""

import math
import os
import time
import unittest

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped, TwistStamped
import launch
import launch_ros.actions
import launch_testing.actions
import launch_testing.asserts
import pytest
import rclpy
from std_msgs.msg import Bool
from uav_interfaces.msg import VisionState


@pytest.mark.launch_test
def generate_test_description():
    params_file = os.path.join(
        get_package_share_directory("position_pid_controller"),
        "config",
        "position_pid_params.yaml",
    )

    # 加载真正的 YAML，再覆盖测试参数；这也能发现 YAML 结构或参数名错误。
    pid_process = launch_ros.actions.Node(
        package="position_pid_controller",
        executable="position_pid_node",
        name="position_pid_controller",
        output="screen",
        parameters=[
            params_file,
            {
                "target_x": 1.0,
                "target_y": 0.0,
                "x_kp": 0.01,
                "x_ki": 0.0,
                "x_kd": 0.0,
                "y_kp": 0.01,
                "y_ki": 0.0,
                "y_kd": 0.0,
                # 覆盖 YAML 的 0.0/0.35，方便用固定最小速度与上限做断言。
                "min_xy_speed": 0.15,
                "max_xy_speed": 0.25,
                # 保留加速度斜坡，便于验证不会瞬时跳到最高速。
                "max_xy_accel": 0.5,
                "pose_timeout_ms": 1500,
                "valid_timeout_ms": 1500,
                "vision_timeout_ms": 500,
                "vision_forward_kp": 0.01,
                "vision_left_kp": 0.01,
                "vision_forward_ki": 0.0,
                "vision_left_ki": 0.0,
                "vision_forward_kd": 0.0,
                "vision_left_kd": 0.0,
                "vision_min_xy_speed": 0.10,
                "print_status": False,
            },
        ],
        remappings=[
            ("/map/current_pose", "/test/position_pid/current_pose"),
            ("/map/current_pose_valid", "/test/position_pid/current_pose_valid"),
            ("/pid/target_pose", "/test/position_pid/target_pose"),
            ("/pid/visual_mode", "/test/position_pid/visual_mode"),
            ("/k230/fire_state", "/test/position_pid/vision_state"),
            ("/pid/cmd_vel", "/test/position_pid/cmd_vel"),
            ("/pid/control_valid", "/test/position_pid/control_valid"),
            ("/pid/target_reached", "/test/position_pid/target_reached"),
            (
                "/pid/visual_control_active",
                "/test/position_pid/visual_control_active",
            ),
        ],
    )

    return launch.LaunchDescription(
        [pid_process, launch_testing.actions.ReadyToTest()]
    ), {"pid_process": pid_process}


class TestPositionPidNode(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node("position_pid_integration_test")

        cls.pose_publisher = cls.node.create_publisher(
            PoseStamped, "/test/position_pid/current_pose", 10
        )
        cls.valid_publisher = cls.node.create_publisher(
            Bool, "/test/position_pid/current_pose_valid", 10
        )
        cls.target_publisher = cls.node.create_publisher(
            PoseStamped, "/test/position_pid/target_pose", 10
        )
        cls.visual_mode_publisher = cls.node.create_publisher(
            Bool, "/test/position_pid/visual_mode", 10
        )
        cls.vision_state_publisher = cls.node.create_publisher(
            VisionState, "/test/position_pid/vision_state", 10
        )

        cls.latest_command = None
        cls.latest_control_valid = None
        cls.latest_target_reached = None
        cls.latest_visual_control_active = None
        cls.command_history = []
        cls.valid_count = 0
        cls.reached_count = 0
        cls.visual_active_count = 0

        cls.node.create_subscription(
            TwistStamped,
            "/test/position_pid/cmd_vel",
            cls._command_callback,
            10,
        )
        cls.node.create_subscription(
            Bool, "/test/position_pid/control_valid", cls._valid_callback, 10
        )
        cls.node.create_subscription(
            Bool, "/test/position_pid/target_reached", cls._reached_callback, 10
        )
        cls.node.create_subscription(
            Bool,
            "/test/position_pid/visual_control_active",
            cls._visual_active_callback,
            10,
        )

        # 等待 DDS 发现完成，避免第一批测试消息在订阅匹配前丢失。
        cls._wait_for(
            lambda: cls.pose_publisher.get_subscription_count() > 0
            and cls.valid_publisher.get_subscription_count() > 0
            and cls.target_publisher.get_subscription_count() > 0
            and cls.visual_mode_publisher.get_subscription_count() > 0
            and cls.vision_state_publisher.get_subscription_count() > 0,
            timeout=10.0,
        )

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    @classmethod
    def _command_callback(cls, message):
        cls.latest_command = message
        cls.command_history.append(message)

    @classmethod
    def _valid_callback(cls, message):
        cls.latest_control_valid = message.data
        cls.valid_count += 1

    @classmethod
    def _reached_callback(cls, message):
        cls.latest_target_reached = message.data
        cls.reached_count += 1

    @classmethod
    def _visual_active_callback(cls, message):
        cls.latest_visual_control_active = message.data
        cls.visual_active_count += 1

    @classmethod
    def _wait_for(cls, predicate, timeout=3.0, keepalive=None):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if keepalive is not None:
                keepalive()
            rclpy.spin_once(cls.node, timeout_sec=0.02)
            if predicate():
                return
        raise AssertionError("等待 ROS 2 测试条件超时")

    @classmethod
    def _pose(cls, x=0.0, y=0.0, frame="odom", yaw=0.0, valid_quaternion=True):
        message = PoseStamped()
        message.header.stamp = cls.node.get_clock().now().to_msg()
        message.header.frame_id = frame
        message.pose.position.x = x
        message.pose.position.y = y
        if valid_quaternion:
            message.pose.orientation.z = math.sin(yaw / 2.0)
            message.pose.orientation.w = math.cos(yaw / 2.0)
        # valid_quaternion=False 时保持全零四元数，用来验证非法输入保护。
        return message

    @classmethod
    def _publish_state(cls, pose, valid=True):
        cls.pose_publisher.publish(pose)
        valid_message = Bool()
        valid_message.data = valid
        cls.valid_publisher.publish(valid_message)

    @classmethod
    def _publish_vision(cls, online=True, found=True, off_x=0.0, off_y=0.0):
        message = VisionState()
        message.header.stamp = cls.node.get_clock().now().to_msg()
        message.online = online
        message.found = found
        message.off_x_m = float(off_x)
        message.off_y_m = float(off_y)
        cls.vision_state_publisher.publish(message)

    @classmethod
    def _publish_visual_mode(cls, requested):
        message = Bool()
        message.data = requested
        cls.visual_mode_publisher.publish(message)

    @classmethod
    def _wait_for_new_output(cls, predicate, timeout=3.0, keepalive=None):
        start_valid_count = cls.valid_count
        start_reached_count = cls.reached_count
        start_visual_active_count = cls.visual_active_count
        cls._wait_for(
            lambda: cls.valid_count > start_valid_count
            and cls.reached_count > start_reached_count
            and cls.visual_active_count > start_visual_active_count
            and predicate(),
            timeout=timeout,
            keepalive=keepalive,
        )

    @classmethod
    def _vision_keepalive(cls, yaw=0.0, off_x=1.0, off_y=0.0):
        # 视觉超时 500 ms，等待期间必须持续刷新位姿与 VisionState。
        cls._publish_state(cls._pose(0.0, 0.0, yaw=yaw), valid=True)
        cls._publish_vision(online=True, found=True, off_x=off_x, off_y=off_y)

    @classmethod
    def _collect_new_commands(cls, count, timeout=5.0, keepalive=None):
        start = len(cls.command_history)
        deadline = time.monotonic() + timeout
        while len(cls.command_history) - start < count and time.monotonic() < deadline:
            if keepalive is not None:
                keepalive()
            rclpy.spin_once(cls.node, timeout_sec=0.02)
        collected = cls.command_history[start:]
        if len(collected) < count:
            raise AssertionError("采集 PID 输出数量不足")
        return collected[:count]

    def test_v4_control_and_safety_sequence(self):
        # 未提供任何输入时，节点仍持续输出零命令，但 control_valid 必须为 false。
        self._wait_for_new_output(
            lambda: self.latest_control_valid is False
            and self.latest_command.twist.linear.x == 0.0
            and self.latest_command.twist.linear.y == 0.0
            and self.latest_command.twist.linear.z == 0.0
            and self.latest_command.twist.angular.z == 0.0
        )
        self.assertEqual(self.latest_command.header.frame_id, "odom")

        # YAML 目标 x=1；小 Kp 输出被提升到最小速度 0.15，并经斜坡收敛。
        self._publish_state(self._pose(0.0, 0.0), valid=True)
        self._wait_for_new_output(
            lambda: self.latest_control_valid is True
            and abs(self.latest_command.twist.linear.x - 0.15) < 1.0e-3
            and abs(self.latest_command.twist.linear.y) < 1.0e-9
            and self.latest_target_reached is False
            and self.latest_command.twist.angular.z == 0.0
        )

        # 新目标覆盖 YAML；当前位姿正好位于目标，进入迟滞保持并平缓刹停。
        # 目标四元数全零也必须接受：v4 航向完全由 px4_offboard 锁定。
        self.target_publisher.publish(
            self._pose(0.0, 0.0, valid_quaternion=False)
        )
        self._wait_for_new_output(
            lambda: self.latest_control_valid is True
            and self.latest_target_reached is True
            and abs(self.latest_command.twist.linear.x) < 1.0e-6
            and abs(self.latest_command.twist.linear.y) < 1.0e-6
            and self.latest_command.twist.angular.z == 0.0
        )

        # 目标携带 90 度 yaw 时同样必须被忽略。
        self.target_publisher.publish(self._pose(0.0, 0.0, yaw=math.pi / 2.0))
        self._publish_state(self._pose(0.0, 0.0, yaw=math.pi / 2.0), valid=True)
        self._wait_for_new_output(
            lambda: self.latest_control_valid is True
            and self.latest_target_reached is True
            and self.latest_command.twist.angular.z == 0.0
        )

        # 错误 frame 的目标必须整条拒绝，旧目标 (0,0) 继续有效。
        self.target_publisher.publish(self._pose(100.0, 0.0, frame="map"))
        self._publish_state(self._pose(0.2, 0.0, yaw=0.0), valid=True)
        self._wait_for_new_output(
            lambda: self.latest_control_valid is True
            and self.latest_target_reached is False
            and self.latest_command.twist.linear.x < -0.05
            and self.latest_command.twist.angular.z == 0.0
        )

        # 错误 frame 的当前位姿立即判无效并输出零速。
        self._publish_state(self._pose(0.2, 0.0, frame="map"), valid=True)
        self._wait_for_new_output(
            lambda: self.latest_control_valid is False
            and self.latest_target_reached is False
            and self.latest_command.twist.linear.x == 0.0
            and self.latest_command.twist.linear.y == 0.0
        )

        # 恢复合法输入后控制恢复。
        self._publish_state(self._pose(0.2, 0.0), valid=True)
        self._wait_for_new_output(
            lambda: self.latest_control_valid is True
            and self.latest_command.twist.linear.x < -0.05
        )

        # 全零四元数同样属于非法位姿。
        self._publish_state(
            self._pose(0.0, 0.0, valid_quaternion=False), valid=True
        )
        self._wait_for_new_output(
            lambda: self.latest_control_valid is False
            and self.latest_command.twist.linear.x == 0.0
        )

        # 即使位姿本身合法，valid=false 也必须立即关闭控制。
        self._publish_state(self._pose(0.0, 0.0), valid=False)
        self._wait_for_new_output(
            lambda: self.latest_control_valid is False
            and self.latest_target_reached is False
        )

        # 恢复合法输入并回到原目标。
        self._publish_state(self._pose(0.0, 0.0), valid=True)
        self._wait_for_new_output(
            lambda: self.latest_control_valid is True
            and self.latest_target_reached is True
        )

        # 加速度斜坡：远目标下输出必须逐周期爬升，不能瞬间跳到 0.25 m/s。
        self.target_publisher.publish(self._pose(100.0, 0.0))
        self._publish_state(self._pose(0.0, 0.0), valid=True)
        commands = self._collect_new_commands(
            12,
            keepalive=lambda: self._publish_state(
                self._pose(0.0, 0.0), valid=True
            ),
        )
        velocities = [command.twist.linear.x for command in commands]
        self.assertLess(velocities[0], 0.15)
        self.assertTrue(any(0.02 < value < 0.24 for value in velocities))
        largest_step = max(
            abs(second - first)
            for first, second in zip(velocities, velocities[1:])
        )
        self.assertLess(largest_step, 0.08)
        self.assertLessEqual(max(velocities), 0.25 + 1.0e-6)

        # 视觉模式：在线且 found 时按机体系偏差闭环，angular.z 恒为 0。
        self._publish_state(self._pose(0.0, 0.0), valid=True)
        self._publish_vision(online=True, found=True, off_x=1.0, off_y=0.0)
        self._publish_visual_mode(True)
        self._wait_for_new_output(
            lambda: self.latest_control_valid is True
            and self.latest_visual_control_active is True
            and abs(self.latest_command.twist.linear.x - 0.10) < 1.0e-3
            and abs(self.latest_command.twist.linear.y) < 1.0e-6
            and self.latest_command.twist.linear.z == 0.0
            and self.latest_command.twist.angular.z == 0.0,
            keepalive=lambda: self._vision_keepalive(yaw=0.0),
        )

        # 机头转 90 度后，同一机体系前向偏差必须旋转为 map +y。
        self._wait_for_new_output(
            lambda: self.latest_visual_control_active is True
            and abs(self.latest_command.twist.linear.x) < 1.0e-3
            and abs(self.latest_command.twist.linear.y - 0.10) < 1.0e-3
            and self.latest_command.twist.angular.z == 0.0,
            keepalive=lambda: self._vision_keepalive(yaw=math.pi / 2.0),
        )

        # 视觉链路掉线：立即零速 + 无效，绝不回退到仍指向 (100,0) 的地图目标。
        self._publish_vision(online=False, found=True, off_x=1.0, off_y=0.0)
        self._wait_for_new_output(
            lambda: self.latest_control_valid is False
            and self.latest_visual_control_active is False
            and self.latest_command.twist.linear.x == 0.0
            and self.latest_command.twist.linear.y == 0.0
        )
        self._wait_for_new_output(
            lambda: self.latest_control_valid is False
            and self.latest_command.twist.linear.x == 0.0
        )

        # found=false 同样失效。
        self._publish_vision(online=True, found=False)
        self._wait_for_new_output(
            lambda: self.latest_control_valid is False
            and self.latest_visual_control_active is False
        )

        # 恢复视觉后超过 500 ms 收不到新 VisionState 也必须失效零速。
        self._publish_vision(online=True, found=True, off_x=1.0, off_y=0.0)
        self._publish_state(self._pose(0.0, 0.0), valid=True)
        self._wait_for_new_output(
            lambda: self.latest_control_valid is True
            and self.latest_visual_control_active is True,
            keepalive=lambda: self._vision_keepalive(yaw=0.0),
        )
        self._wait_for_new_output(
            lambda: self.latest_control_valid is False
            and self.latest_command.twist.linear.x == 0.0
            and self.latest_visual_control_active is False,
            timeout=2.0,
        )

        # 只有任务层显式撤销视觉模式，才允许回到地图目标。
        self._publish_state(self._pose(0.0, 0.0), valid=True)
        self._publish_visual_mode(False)
        self._wait_for_new_output(
            lambda: self.latest_control_valid is True
            and self.latest_visual_control_active is False
            and self.latest_command.twist.linear.x > 0.0
        )

        # 停止发送定位输入后，1.5 s 超时保护必须再次输出无效零速度。
        self._wait_for_new_output(
            lambda: self.latest_control_valid is False
            and self.latest_command.twist.linear.x == 0.0
            and self.latest_command.twist.linear.y == 0.0
            and self.latest_command.twist.angular.z == 0.0,
            timeout=3.0,
        )


@launch_testing.post_shutdown_test()
class TestProcessExit(unittest.TestCase):
    def test_node_exits_cleanly(self, proc_info):
        """测试结束关闭 launch 时，节点不应因异常崩溃。"""
        launch_testing.asserts.assertExitCodes(proc_info)
