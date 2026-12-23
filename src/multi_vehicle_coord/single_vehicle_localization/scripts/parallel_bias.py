#!/usr/bin/env python3
"""仿真辅助节点。真值只用于生成区域偏差和离线评价，发车及停车按仿真时钟控制。"""

from bisect import bisect_left
from collections import defaultdict
import csv
from functools import partial
from itertools import combinations
import math
from pathlib import Path
from tempfile import mkdtemp

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped as Pose, Twist
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import UInt64
from veh_model_description.msg import PfWindowDiagnostics, UwbRange


CARS = ('veh1', 'veh2', 'veh3')
SOURCES = ('pose', 'cooperative_pose')
SECOND = 1_000_000_000
TRUTH_GAP = SECOND // 10
PF_GAP = SECOND // 5  # 不跨过丢失的 0.2 s 定位窗口
DRIVE = 40 * SECOND
PARK = 3 * SECOND


def stamp(msg):
    t = msg.header.stamp
    return t.sec * SECOND + t.nanosec


def in_zone(x, y):
    return -4.5 <= x <= -1.5 and 2.5 <= y <= 3.5


def bias_y(x, y):
    # 沿直行方向两端各过渡 0.5 m，中央 2 m 持续偏移，模拟未报告的定位偏差。
    if not in_zone(x, y):
        return 0.0
    return 1.5 * min(1.0, (x + 4.5) / 0.5, (-1.5 - x) / 0.5)


class Track:
    """按消息时间存储后轴位置。仅在有效相邻帧间插值，不外推。"""

    def __init__(self):
        self.times = []
        self.points = []

    def add(self, msg):
        t = stamp(msg)
        p = msg.pose.pose.position
        if (self.times and t <= self.times[-1]) or not all(map(math.isfinite, (p.x, p.y))):
            return
        self.times.append(t)
        self.points.append((p.x, p.y))

    def at(self, t, limit):
        i = bisect_left(self.times, t)
        if i < len(self.times) and self.times[i] == t:
            return self.points[i]
        if not i or i == len(self.times):
            return None
        gap = self.times[i] - self.times[i - 1]
        if gap > limit:
            return None
        f = (t - self.times[i - 1]) / gap
        return tuple(a + f * (b - a) for a, b in zip(self.points[i - 1], self.points[i]))


class ParallelBias(Node):
    def __init__(self):
        super().__init__('parallel_bias')
        root = Path.home() / 'datasets'
        root.mkdir(exist_ok=True)
        self.folder = Path(mkdtemp(prefix='parallel_bias_', dir=root))
        self.get_logger().info(f'记录目录 {self.folder}')
        self.stream = (self.folder / 'observations.csv').open('w', newline='', buffering=1)
        self.log = csv.writer(self.stream)
        self.log.writerow(['time_ns', 'vehicle_or_pair', 'signal', 'x_or_value', 'y', 'bias_y_m'])
        self.tracks = {(v, k): Track() for v in CARS for k in ('odom', *SOURCES)}
        self.diag_stream = (self.folder / 'window_diagnostics.csv').open(
            'w', newline='', buffering=1)
        self.diag = csv.writer(self.diag_stream)
        self.diag.writerow(['end_ns', 'vehicle', 'gps_used', 'scan_used', 'camera_used',
                            'gps_late', 'scan_late', 'camera_late',
                            'gps_overflow', 'scan_overflow', 'camera_overflow',
                            'camera_rejected', 'camera_points', 'wheel_source', 'speed_mps',
                            'gyro_radps', 'accel_mps2', 'decision', 'decision_ns', 'candidate',
                            'confirmations', 'downweighted_peer', 'peers', 'range_ns',
                            'state_offset_ns', 'weights'])
        self.cmd = {}
        self.gps = {}
        self.pending = {}
        self.gps_seen = set()
        self.biased = set()
        self.start = None
        self.done = False
        for v in CARS:
            self.cmd[v] = self.create_publisher(Twist, f'/{v}/cmd_vel', 10)
            self.gps[v] = self.create_publisher(Pose, f'/{v}/gps/local_pose', 10)
            self.create_subscription(Pose, f'/{v}/gps/unbiased_pose',
                                     partial(self.on_gps, v), 10)
            self.create_subscription(Odometry, f'/{v}/odom',
                                     partial(self.on_pose, v, 'odom'), qos_profile_sensor_data)
            for k in SOURCES:
                self.create_subscription(Pose, f'/{v}/pf/{k}', partial(self.on_pose, v, k), 20)
            self.create_subscription(PfWindowDiagnostics, f'/{v}/pf/window_diagnostics',
                                     partial(self.on_diagnostics, v), 20)
            self.create_subscription(UInt64, f'/{v}/pf/used_ranges',
                                     partial(self.on_count, v), 20)
        self.create_subscription(UwbRange, '/uwb/ranges', self.on_range, 100)
        self.create_timer(0.05, self.drive)

    def on_diagnostics(self, v, msg):
        # 单行对应本车一个窗口；最后四列按 peers 的顺序一一对应。
        end = msg.stamp.sec * SECOND + msg.stamp.nanosec
        self.diag.writerow([end, v, *msg.used, *msg.late, *msg.overflow,
                            msg.camera_rejected, msg.camera_points, msg.wheel_source, msg.speed_mps,
                            msg.gyro_radps, msg.accel_mps2, msg.decision,
                            msg.decision_ns, msg.candidate, msg.confirmations, msg.downweighted_peer,
                            *('|'.join(map(str, values)) for values in
                              (msg.peers, msg.range_ns, msg.state_offset_ns, msg.weights))])

    def on_count(self, v, msg):
        # UInt64 无消息时间戳，仅记接收时刻供诊断，不参与轨迹对齐。
        self.log.writerow([self.get_clock().now().nanoseconds, v, 'used_ranges_rx', msg.data, '', ''])

    def on_range(self, msg):
        t = msg.stamp.sec * SECOND + msg.stamp.nanosec
        self.log.writerow([t, msg.vehicle_a + '-' + msg.vehicle_b, 'uwb', msg.distance_m, '', ''])

    def on_pose(self, v, k, msg):
        self.tracks[v, k].add(msg)
        if k == 'odom' and v in self.pending:
            self.forward(v)

    def on_gps(self, v, msg):
        self.pending[v] = msg
        self.forward(v)

    def forward(self, v):
        msg = self.pending[v]
        t = stamp(msg)
        track = self.tracks[v, 'odom']
        if not track.times or track.times[-1] < t:
            return
        del self.pending[v]
        position = track.at(t, TRUTH_GAP)
        if position is None:
            self.get_logger().warn(f'{v} GPS 时间 {t} 缺少同步参考，跳过该帧')
            return
        # 保留原始 GPS 的时间戳、噪声和报告协方差，不向 PF 发送真值或退化标志。
        offset = bias_y(*position)
        p = msg.pose.pose.position
        if offset > 0.0:
            self.biased.add(v)
        p.y += offset
        self.gps[v].publish(msg)
        self.gps_seen.add(v)
        self.log.writerow([t, v, 'gps/local_pose', p.x, p.y, offset])

    def drive(self):
        now = self.get_clock().now().nanoseconds
        if self.start is None:
            if now > 60 * SECOND:
                raise RuntimeError("60 秒仿真时间内三车未就绪，停止等待")
            if len(self.gps_seen) < 3 or not all(tr.times for tr in self.tracks.values()):
                return
            if not all(pub.get_subscription_count() for pub in self.cmd.values()):
                return
            self.start = now
            self.get_logger().info('三车就绪，开始错位直行')
        elapsed = now - self.start
        cmd = Twist()
        if 0 <= elapsed < DRIVE:
            cmd.linear.x = 0.25
        for v, pub in self.cmd.items():
            pub.publish(cmd)
        self.log.writerow([now, 'all', 'cmd_vel', cmd.linear.x, '', ''])
        if elapsed < 0:
            raise RuntimeError('仿真时钟回退，终止本次记录')
        if elapsed >= DRIVE + PARK:
            self.done = True

    def save(self):
        self.stream.close()
        self.diag_stream.close()
        with (self.folder / 'tracks.csv').open('w', newline='') as stream:
            writer = csv.writer(stream)
            writer.writerow(['time_ns', 'vehicle', 'source', 'x_m', 'y_m'])
            for (v, k), tr in self.tracks.items():
                for t, (x, y) in zip(tr.times, tr.points):
                    writer.writerow([t, v, k, x, y])
        if not self.done:
            self.get_logger().warn('工况未完成，仅保存原始数据')
            return
        if self.biased != {'veh2'}:
            self.get_logger().warn(f'实际收到偏差的车辆为 {sorted(self.biased)}，请核对工况')
        self.evaluate()

    def evaluate(self):
        # 三车的窗口起点可能不同，以 veh2 的独立定位时间为共同采样时刻。
        # 阶段由 veh2 实际后轴位置划分。车辆停车后的记录单列，不混入行驶误差。
        groups = defaultdict(list)
        entered = False
        skipped = 0
        with (self.folder / 'errors.csv').open('w', newline='') as stream:
            writer = csv.writer(stream)
            writer.writerow(['time_ns', 'elapsed_s', 'stage', 'source', 'vehicle_or_pair',
                             'position_error_m', 'distance_error_m'])
            for t in self.tracks['veh2', 'pose'].times:
                elapsed = t - self.start
                if not 0 <= elapsed < DRIVE + PARK:
                    continue
                xy = {key: tr.at(t, TRUTH_GAP if key[1] == 'odom' else PF_GAP)
                      for key, tr in self.tracks.items()}
                if any(p is None for p in xy.values()):
                    skipped += 1
                    continue
                inside = in_zone(*xy['veh2', 'odom'])
                entered |= inside
                if elapsed >= DRIVE:
                    stage = 'stop_command'
                elif inside:
                    stage = 'degraded'
                else:
                    stage = 'recovery' if entered else 'normal'
                for k in SOURCES:
                    for v in CARS:
                        error = math.dist(xy[v, k], xy[v, 'odom'])
                        groups[stage, k, v, 'position'].append(error)
                        writer.writerow([t, elapsed / SECOND, stage, k, v, error, ''])
                    for a, b in combinations(CARS, 2):
                        pair = a + '-' + b
                        error = math.dist(xy[a, k], xy[b, k]) - math.dist(xy[a, 'odom'], xy[b, 'odom'])
                        groups[stage, k, pair, 'distance'].append(error)
                        writer.writerow([t, elapsed / SECOND, stage, k, pair, '', error])

        with (self.folder / 'metrics.csv').open('w', newline='') as stream:
            writer = csv.writer(stream)
            writer.writerow(['stage', 'source', 'vehicle_or_pair', 'samples',
                             'position_rmse_m', 'max_position_error_m', 'distance_rmse_m'])
            for (stage, k, target, kind), errors in groups.items():
                rmse = math.sqrt(sum(e * e for e in errors) / len(errors))
                values = [rmse, max(errors), ''] if kind == 'position' else ['', '', rmse]
                writer.writerow([stage, k, target, len(errors), *values])
        self.get_logger().info(f'已保存分段指标至 {self.folder}，跳过 {skipped} 个未对齐时刻')
        missing = {'normal', 'degraded', 'recovery'} - {key[0] for key in groups}
        if missing:
            self.get_logger().warn(f'缺少有效阶段 {sorted(missing)}，本次评价不完整')


def main():
    rclpy.init()
    node = ParallelBias()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.2)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            if rclpy.ok():
                for pub in node.cmd.values():
                    pub.publish(Twist())
            node.save()
        finally:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()


if __name__ == '__main__':
    main()
