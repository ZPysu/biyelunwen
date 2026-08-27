"""Runtime acceptance test for the native Gazebo Ackermann controller."""

import math
import os
import time
import unittest

import launch
import launch_testing
import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState


def generate_test_description():
    """Start the real vehicle launch without a Gazebo GUI."""
    package_share = get_package_share_directory('veh_model_description')
    launch_file = launch.actions.IncludeLaunchDescription(
        launch.launch_description_sources.PythonLaunchDescriptionSource(
            [package_share, '/launch/gazebo_sim.launch.py']),
        launch_arguments={
            'gui': 'false',
            'steering_pid_p': os.environ.get('STEERING_PID_P', '5.0'),
            'steering_pid_d': os.environ.get('STEERING_PID_D', '0.10'),
            'linear_velocity_pid_p': os.environ.get(
                'LINEAR_VELOCITY_PID_P', '5.0'),
            'linear_velocity_pid_d': os.environ.get(
                'LINEAR_VELOCITY_PID_D', '0.20'),
        }.items(),
    )
    return launch.LaunchDescription([
        launch_file,
        launch_testing.actions.ReadyToTest(),
    ])


class TestAckermannRuntime(unittest.TestCase):
    """Exercise the vehicle through its public ROS topics."""

    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.node = rclpy.create_node('ackermann_runtime_test')
        self.executor = rclpy.executors.SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self.cmd_pub = self.node.create_publisher(Twist, '/cmd_vel', 10)
        self.odom = None
        self.joints = None
        self.node.create_subscription(Odometry, '/odom', self._odom_callback, 10)
        self.node.create_subscription(
            JointState, '/joint_states', self._joint_callback, 10)

    def tearDown(self):
        self._publish_command(0.0, 0.0)
        self.executor.remove_node(self.node)
        self.node.destroy_node()

    def _odom_callback(self, message):
        self.odom = message

    def _joint_callback(self, message):
        self.joints = message

    def _spin_for(self, duration):
        deadline = time.monotonic() + duration
        while time.monotonic() < deadline:
            self.executor.spin_once(timeout_sec=0.05)

    def _wait_for_state(self, timeout=20.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if self.odom is not None and self.joints is not None:
                return
            self.executor.spin_once(timeout_sec=0.1)
        self.fail('vehicle did not publish /odom and /joint_states')

    def _publish_command(self, linear, steering):
        message = Twist()
        message.linear.x = linear
        message.angular.z = steering
        self.cmd_pub.publish(message)

    def _run_command(self, linear, steering, duration):
        samples = []
        deadline = time.monotonic() + duration
        while time.monotonic() < deadline:
            self._publish_command(linear, steering)
            self.executor.spin_once(timeout_sec=0.03)
            if self.odom is not None and self.joints is not None:
                samples.append(self._snapshot())
        return samples

    def _snapshot(self):
        orientation = self.odom.pose.pose.orientation
        yaw = math.atan2(
            2.0 * (orientation.w * orientation.z
                   + orientation.x * orientation.y),
            1.0 - 2.0 * (orientation.y * orientation.y
                         + orientation.z * orientation.z),
        )
        velocity = {
            name: value
            for name, value in zip(self.joints.name, self.joints.velocity)
        }
        position = {
            name: value
            for name, value in zip(self.joints.name, self.joints.position)
        }
        return (
            self.odom.pose.pose.position.x,
            self.odom.pose.pose.position.y,
            yaw,
            self.odom.twist.twist.linear.x,
            velocity,
            position,
        )

    @staticmethod
    def _assert_finite(samples):
        for sample in samples:
            values = sample[:4]
            assert all(math.isfinite(value) for value in values)
            assert all(
                math.isfinite(value)
                for value in sample[4].values()
            )
            assert all(
                math.isfinite(value)
                for value in sample[5].values()
            )

    def _run_rest(self):
        self._spin_for(3.0)
        samples = [self._snapshot()]
        self._spin_for(5.0)
        samples.append(self._snapshot())
        self._assert_finite(samples)
        self.assertLess(abs(samples[-1][0] - samples[0][0]), 0.02)
        self.assertLess(abs(samples[-1][1] - samples[0][1]), 0.02)
        self.assertLess(abs(samples[-1][2] - samples[0][2]), 0.02)
        self.assertLess(max(abs(v) for v in samples[-1][4].values()), 0.2)
        return samples[-1]

    def _run_straight(self, start):
        samples = self._run_command(0.5, 0.0, 4.0)
        self._assert_finite(samples)
        tail = samples[len(samples) // 2:]
        average_speed = sum(sample[3] for sample in tail) / len(tail)
        self.assertGreater(average_speed, 0.4)
        self.assertLess(average_speed, 0.6)
        self.assertGreater(samples[-1][0] - start[0], 1.2)
        self.assertLess(abs(samples[-1][1] - start[1]), 0.1)
        self.assertLess(abs(samples[-1][2] - start[2]), 0.08)
        self.assertLess(max(abs(v) for v in samples[-1][4].values()), 10.0)
        return samples[-1]

    def _run_turn(self, start):
        samples = self._run_command(0.5, 0.2, 4.0)
        self._assert_finite(samples)
        yaw_change = samples[-1][2] - start[2]
        distance = math.hypot(
            samples[-1][0] - start[0],
            samples[-1][1] - start[1],
        )
        self.assertGreater(
            yaw_change, 0.35 * distance,
            msg=f"turn curvature low: yaw={yaw_change:.4f}, distance={distance:.4f}")
        self.assertLess(
            yaw_change, 0.65 * distance,
            msg=f"turn curvature high: yaw={yaw_change:.4f}, distance={distance:.4f}")
        for name in ('left_steering_joint', 'right_steering_joint'):
            self.assertGreater(
                samples[-1][5][name], 0.0,
                msg=f"steering sign/value: {samples[-1][5]}")
            self.assertLessEqual(abs(samples[-1][5][name]), 0.5236)
        self.assertLess(max(abs(v) for v in samples[-1][4].values()), 10.0)
        return samples[-1]

    def _run_stop(self):
        samples = self._run_command(0.0, 0.0, 2.0)
        self._assert_finite(samples)
        self.assertLess(abs(samples[-1][3]), 0.05)
        self.assertLess(max(abs(v) for v in samples[-1][4].values()), 1.0)

    def test_vehicle_stage(self):
        """Run one selected stage to localize controller regressions."""
        self._wait_for_state()
        stage = os.environ.get('ACKERMANN_STAGE', 'all')
        rest = self._run_rest()
        if stage == 'rest':
            return
        if stage == 'straight':
            self._run_straight(rest)
            return
        if stage == 'turn':
            self._run_turn(rest)
            return
        if stage == 'stop':
            self._run_stop()
            return
        straight = self._run_straight(rest)
        self._run_stop()
        self._run_turn(straight)
        self._run_stop()
