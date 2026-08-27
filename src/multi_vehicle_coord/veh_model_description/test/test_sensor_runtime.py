"""Runtime acceptance test for Gazebo sensor topics and dynamic TF."""

import math
import time
import unittest

import launch
import launch_testing
import rclpy
from ament_index_python.packages import get_package_share_directory
from sensor_msgs.msg import Image, Imu, LaserScan, NavSatFix
from tf2_msgs.msg import TFMessage


def generate_test_description():
    """Start the vehicle with Gazebo GUI disabled."""
    package_share = get_package_share_directory('veh_model_description')
    launch_file = launch.actions.IncludeLaunchDescription(
        launch.launch_description_sources.PythonLaunchDescriptionSource(
            [package_share, '/launch/gazebo_sim.launch.py']),
        launch_arguments={'gui': 'false'}.items(),
    )
    return launch.LaunchDescription([
        launch_file,
        launch_testing.actions.ReadyToTest(),
    ])


class TestSensorRuntime(unittest.TestCase):
    """Verify that configured sensor interfaces are live and finite."""

    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.node = rclpy.create_node('sensor_runtime_test')
        self.executor = rclpy.executors.SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self.counts = {'imu': 0, 'scan': 0, 'gps': 0, 'image': 0, 'tf': 0}
        self.invalid = []
        self.node.create_subscription(Imu, '/imu', self._imu, 10)
        self.node.create_subscription(LaserScan, '/scan', self._scan, 10)
        self.node.create_subscription(NavSatFix, '/gps/fix', self._gps, 10)
        self.node.create_subscription(Image, '/camera_sensor/image_raw', self._image, 10)
        self.node.create_subscription(TFMessage, '/tf', self._tf, 10)

    def tearDown(self):
        self.executor.remove_node(self.node)
        self.node.destroy_node()

    def _finite(self, values, label):
        if not all(math.isfinite(float(value)) for value in values):
            self.invalid.append(label)

    def _imu(self, message):
        self.counts['imu'] += 1
        self._finite((message.angular_velocity.x, message.angular_velocity.y,
                      message.angular_velocity.z, message.linear_acceleration.x,
                      message.linear_acceleration.y, message.linear_acceleration.z), 'imu')

    def _scan(self, message):
        self.counts['scan'] += 1
        # LaserScan uses +inf for a valid no-return ray; reject NaN/-inf.
        if any(math.isnan(float(value)) or float(value) == -math.inf
               for value in message.ranges):
            self.invalid.append('scan')

    def _gps(self, message):
        self.counts['gps'] += 1
        self._finite((message.latitude, message.longitude, message.altitude), 'gps')

    def _image(self, message):
        self.counts['image'] += 1

    def _tf(self, message):
        self.counts['tf'] += 1
        for transform in message.transforms:
            self._finite((transform.transform.translation.x,
                          transform.transform.translation.y,
                          transform.transform.translation.z,
                          transform.transform.rotation.x,
                          transform.transform.rotation.y,
                          transform.transform.rotation.z,
                          transform.transform.rotation.w), 'tf')

    def test_sensor_topics_are_live_and_finite(self):
        """Collect five seconds and enforce conservative minimum rates."""
        deadline = time.monotonic() + 10.0
        while time.monotonic() < deadline:
            self.executor.spin_once(timeout_sec=0.05)
            if all(self.counts[name] > 0 for name in self.counts):
                break
        self.assertFalse(self.invalid, f'non-finite sensor values: {self.invalid}')
        self.assertGreaterEqual(self.counts['imu'], 50)
        self.assertGreaterEqual(self.counts['scan'], 5)
        self.assertGreaterEqual(self.counts['gps'], 1)
        self.assertGreaterEqual(self.counts['image'], 5)
        self.assertGreater(self.counts['tf'], 0)


@launch_testing.post_shutdown_test()
class TestSensorRuntimeShutdown(unittest.TestCase):
    """Ensure launch processes shut down cleanly."""

    def test_processes_exit_cleanly(self, proc_info):
        """Check the adapter and Gazebo processes after the test."""
        launch_testing.asserts.assertExitCodes(proc_info)
