#!/usr/bin/env python3
"""记录单车定位轨迹和误差，供论文图表与 RMSE 统计使用。"""

import csv
import math
from pathlib import Path

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Float64, UInt64


class LocalizationMetrics(Node):
    def __init__(self):
        super().__init__('localization_metrics')
        self.declare_parameter('output_file', '/tmp/localization_metrics.csv')
        self.declare_parameter('gps_noise_stddev', 2.0)
        self.declare_parameter('random_seed', 42)
        self.declare_parameter('use_lidar', False)
        self.truth = None
        self.neff = float('nan')
        self.resample_count = 0
        self.rows = []
        self.create_subscription(Odometry, '/odom', self.on_odom, 20)
        self.create_subscription(
            PoseWithCovarianceStamped, '/pf/pose', self.on_pf, 20)
        self.create_subscription(Float64, '/pf/neff', self.on_neff, 20)
        self.create_subscription(
            UInt64, '/pf/resample_count', self.on_resample, 20)

    def on_odom(self, message):
        self.truth = message

    def on_neff(self, message):
        self.neff = message.data

    def on_resample(self, message):
        self.resample_count = message.data

    def on_pf(self, message):
        if self.truth is None:
            return
        truth = self.truth.pose.pose.position
        estimate = message.pose.pose.position
        error = math.hypot(estimate.x - truth.x, estimate.y - truth.y)
        stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
        self.rows.append([
            stamp, truth.x, truth.y, estimate.x, estimate.y, error,
            self.neff, self.resample_count,
            self.get_parameter('gps_noise_stddev').value,
            self.get_parameter('random_seed').value,
            self.get_parameter('use_lidar').value,
        ])

    def save(self):
        output = Path(self.get_parameter('output_file').value)
        with output.open('w', newline='', encoding='utf-8') as stream:
            writer = csv.writer(stream)
            writer.writerow([
                'time', 'truth_x', 'truth_y', 'pf_x', 'pf_y', 'position_error',
                'neff', 'resample_count', 'gps_noise_stddev', 'random_seed',
                'use_lidar'])
            writer.writerows(self.rows)


def main():
    rclpy.init()
    node = LocalizationMetrics()
    try:
        rclpy.spin(node)
    finally:
        node.save()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
