"""定位统计回归：异步对齐、角度环绕和即时落盘。"""
import importlib.util
import math
from pathlib import Path
import tempfile
import unittest
import rclpy
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseWithCovarianceStamped
spec = importlib.util.spec_from_file_location('metrics', Path(__file__).parents[1] / 'scripts/localization_metrics.py')
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)

def message(cls, time, x, yaw=0.0):
    m = cls()
    m.header.stamp.sec = int(time)
    m.header.stamp.nanosec = round((time-int(time))*1e9)
    m.header.frame_id = 'odom' if cls is Odometry else 'map'
    m.pose.pose.position.x = x
    m.pose.pose.orientation.z = math.sin(yaw/2)
    m.pose.pose.orientation.w = math.cos(yaw/2)
    return m

class MetricsTest(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.output = Path(self.temp.name) / 'metrics.csv'
        rclpy.init(args=['--ros-args', '-p', 'output_file:='+str(self.output)])
        self.node = module.LocalizationMetrics()
    def tearDown(self):
        self.node.save()
        self.node.destroy_node()
        rclpy.shutdown()
        self.temp.cleanup()
    def test_waits_for_bracketing_truth_and_interpolates(self):
        self.node.on_odom(message(Odometry, 1.0, 0.0))
        self.node.on_pf(message(PoseWithCovarianceStamped, 1.02, 1.0))
        self.assertEqual(len(self.node.rows), 0)
        self.node.on_odom(message(Odometry, 1.04, 2.0))
        self.assertEqual(len(self.node.rows), 1)
        self.assertAlmostEqual(self.node.rows[0][5], 0.0, places=6)
    def test_wraps_yaw_interpolation_and_flushes(self):
        self.node.on_odom(message(Odometry, 1.0, 0.0, math.radians(179)))
        self.node.on_odom(message(Odometry, 1.04, 0.0, math.radians(-179)))
        self.node.on_pf(message(PoseWithCovarianceStamped, 1.02, 0.0, math.pi))
        self.assertAlmostEqual(self.node.rows[0][6], 0.0, places=6)
        self.assertTrue(self.output.exists())
        self.assertEqual(len(self.output.read_text().splitlines()), 2)
    def test_rejects_stale_truth(self):
        self.node.on_odom(message(Odometry, 1.0, 0.0))
        self.node.on_odom(message(Odometry, 2.0, 2.0))
        self.node.on_pf(message(PoseWithCovarianceStamped, 1.5, 1.0))
        self.assertEqual(len(self.node.rows), 0)

if __name__ == '__main__':
    unittest.main()
