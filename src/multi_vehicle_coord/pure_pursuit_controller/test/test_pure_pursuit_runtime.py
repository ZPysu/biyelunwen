"""Pure Pursuit 在真实 Gazebo 阿克曼车辆上的最小闭环验收。"""

import math
import time
import unittest

import launch
import launch_testing
import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry, Path


def generate_test_description():
    """启动无界面组合路径演示。"""
    package_share = get_package_share_directory('pure_pursuit_controller')
    demo = launch.actions.IncludeLaunchDescription(
        launch.launch_description_sources.PythonLaunchDescriptionSource(
            [package_share, '/launch/pure_pursuit_demo.launch.py']),
        launch_arguments={
            'gui': 'false', 'rviz': 'false', 'path_type': 'combined'
        }.items(),
    )
    return launch.LaunchDescription([
        demo,
        launch_testing.actions.ReadyToTest(),
    ])


class TestPurePursuitRuntime(unittest.TestCase):
    """检查组合路径误差、转角限幅和终点停车。"""

    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.node = rclpy.create_node('pure_pursuit_runtime_test')
        self.executor = rclpy.executors.SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self.odom = None
        self.path = None
        self.command = None
        self.node.create_subscription(Odometry, '/odom', self._on_odom, 10)
        self.node.create_subscription(Path, '/reference_path', self._on_path, 10)
        self.node.create_subscription(Twist, '/cmd_vel', self._on_command, 10)

    def tearDown(self):
        self.executor.remove_node(self.node)
        self.node.destroy_node()

    def _on_odom(self, message):
        self.odom = message

    def _on_path(self, message):
        self.path = message

    def _on_command(self, message):
        self.command = message

    def _wait_for_interfaces(self, timeout=30.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if self.odom is not None and self.path is not None and self.command is not None:
                return
            self.executor.spin_once(timeout_sec=0.1)
        self.fail('未收到 /odom、/reference_path 或 /cmd_vel')

    @staticmethod
    def _distance_to_path(x, y, path):
        return min(
            math.hypot(x - pose.pose.position.x, y - pose.pose.position.y)
            for pose in path.poses)

    def test_combined_path_tracking(self):
        self._wait_for_interfaces()
        samples = []
        moved = False
        stopped_since = None
        deadline = time.monotonic() + 35.0

        while time.monotonic() < deadline:
            self.executor.spin_once(timeout_sec=0.05)
            if self.odom is None or self.command is None:
                continue
            position = self.odom.pose.pose.position
            speed = self.odom.twist.twist.linear.x
            steering = self.command.angular.z
            values = (position.x, position.y, speed, steering)
            self.assertTrue(all(math.isfinite(value) for value in values))
            samples.append(values)
            moved = moved or math.hypot(position.x, position.y) > 0.5

            goal = self.path.poses[-1].pose.position
            goal_error = math.hypot(position.x - goal.x, position.y - goal.y)
            if moved and goal_error < 0.30 and abs(speed) < 0.05:
                stopped_since = stopped_since or time.monotonic()
                if time.monotonic() - stopped_since > 1.0:
                    break
            else:
                stopped_since = None

        self.assertTrue(moved, '车辆没有沿参考路径移动')
        self.assertIsNotNone(stopped_since, '车辆未在终点附近稳定停车')
        moving_samples = [sample for sample in samples if abs(sample[2]) > 0.05]
        self.assertTrue(moving_samples)
        average_error = sum(
            self._distance_to_path(sample[0], sample[1], self.path)
            for sample in moving_samples) / len(moving_samples)
        self.assertLessEqual(average_error, 0.20)

        final = samples[-1]
        goal = self.path.poses[-1].pose.position
        self.assertLessEqual(math.hypot(final[0] - goal.x, final[1] - goal.y), 0.30)
        self.assertLessEqual(max(abs(sample[3]) for sample in samples), 0.5236 + 1e-6)
        self.assertLess(abs(final[2]), 0.05)
