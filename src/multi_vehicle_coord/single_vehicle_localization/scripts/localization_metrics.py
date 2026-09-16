#!/usr/bin/env python3
"""按传感器时间对齐定位与参考轨迹，并逐行保存诊断指标。"""
import csv
import math
from collections import deque
from pathlib import Path

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from std_msgs.msg import Float64, UInt64


class LocalizationMetrics(Node):
    def __init__(self):
        super().__init__('localization_metrics')
        self.declare_parameter('output_file', '/tmp/localization_metrics.csv')
        self.declare_parameter('gps_noise_stddev', 2.0)
        self.declare_parameter('random_seed', 42)
        self.declare_parameter('use_lidar', False)
        self.declare_parameter('truth_topic', '/odom')
        self.declare_parameter('max_truth_gap', 0.1)
        self.truth_buffer = deque(maxlen=300)
        self.pending = deque(maxlen=300)
        self.neff = float('nan')
        self.resample_count = 0
        self.rows = []
        self.last_pf_stamp = -1.0
        output = Path(self.get_parameter('output_file').value)
        output.parent.mkdir(parents=True, exist_ok=True)
        self.stream = output.open('w', newline='', encoding='utf-8')
        self.writer = csv.writer(self.stream)
        self.writer.writerow([
            'time', 'truth_x', 'truth_y', 'pf_x', 'pf_y', 'position_error',
            'yaw_error', 'neff', 'resample_count', 'gps_noise_stddev',
            'random_seed', 'use_lidar', 'truth_before', 'truth_after'])
        self.stream.flush()
        self.create_subscription(Odometry, self.get_parameter('truth_topic').value,
                                 self.on_odom, 20)
        self.create_subscription(PoseWithCovarianceStamped, '/pf/pose', self.on_pf, 20)
        self.create_subscription(Float64, '/pf/neff', self.on_neff, 20)
        self.create_subscription(UInt64, '/pf/resample_count', self.on_resample, 20)

    @staticmethod
    def _stamp(message):
        return message.header.stamp.sec + message.header.stamp.nanosec * 1e-9

    @classmethod
    def _pose(cls, message):
        p = message.pose.pose
        return (cls._stamp(message), p.position.x, p.position.y, cls._yaw(p.orientation))

    def on_odom(self, message):
        value = self._pose(message)
        if not all(math.isfinite(x) for x in value):
            return
        if self.truth_buffer and value[0] <= self.truth_buffer[-1][0]:
            return
        self.truth_buffer.append(value)
        self._drain()

    def on_neff(self, message):
        self.neff = message.data

    def on_resample(self, message):
        self.resample_count = message.data

    def on_pf(self, message):
        value = self._pose(message)
        if not all(math.isfinite(x) for x in value) or value[0] <= self.last_pf_stamp:
            return
        self.last_pf_stamp = value[0]
        self.pending.append((value, self.neff, self.resample_count))
        self._drain()

    def _drain(self):
        while self.pending and self.truth_buffer:
            estimate, neff, count = self.pending[0]
            t, x, y, yaw = estimate
            if t > self.truth_buffer[-1][0]:
                return  # 等待右侧参考消息，禁止外推。
            self.pending.popleft()
            if t < self.truth_buffer[0][0]:
                continue
            before = self.truth_buffer[0]
            after = before
            for candidate in self.truth_buffer:
                after = candidate
                if candidate[0] >= t:
                    break
                before = candidate
            gap = after[0] - before[0]
            if gap > self.get_parameter('max_truth_gap').value:
                continue
            ratio = (t - before[0]) / gap if gap > 0 else 0.0
            tx = before[1] + ratio * (after[1] - before[1])
            ty = before[2] + ratio * (after[2] - before[2])
            heading = before[3] + ratio * self._normalize_angle(after[3] - before[3])
            row = [t, tx, ty, x, y, math.hypot(x-tx, y-ty),
                   abs(self._normalize_angle(yaw-heading)), neff, count,
                   self.get_parameter('gps_noise_stddev').value,
                   self.get_parameter('random_seed').value,
                   self.get_parameter('use_lidar').value, before[0], after[0]]
            self.rows.append(row)
            self.writer.writerow(row)
            self.stream.flush()  # 已采集数据不依赖进程退出时一次性写入。

    @staticmethod
    def _yaw(q):
        return math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y + q.z*q.z))

    @staticmethod
    def _normalize_angle(angle):
        return math.atan2(math.sin(angle), math.cos(angle))

    def save(self):
        if not self.stream.closed:
            self.stream.flush()
            self.stream.close()


def main():
    rclpy.init()
    node = LocalizationMetrics()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.save()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
