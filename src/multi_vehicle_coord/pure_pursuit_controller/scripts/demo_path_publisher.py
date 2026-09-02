#!/usr/bin/env python3
"""发布用于论文演示的直线、圆弧或组合参考路径。"""

import math

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy


class DemoPathPublisher(Node):
    """以 odom 为坐标系周期发布固定参考路径。"""

    def __init__(self):
        super().__init__('demo_path_publisher')
        self.path_type = self.declare_parameter('path_type', 'combined').value
        qos = QoSProfile(depth=1)
        qos.reliability = ReliabilityPolicy.RELIABLE
        qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        self.publisher = self.create_publisher(Path, '/reference_path', qos)
        self.points = self._build_points(self.path_type)
        self.timer = self.create_timer(1.0, self._publish)
        self._publish()

    @staticmethod
    def _line(x0, y0, x1, y1, spacing=0.05):
        length = math.hypot(x1 - x0, y1 - y0)
        count = max(1, int(math.ceil(length / spacing)))
        return [
            (x0 + (x1 - x0) * index / count,
             y0 + (y1 - y0) * index / count)
            for index in range(count + 1)
        ]

    @staticmethod
    def _arc(cx, cy, radius, start_angle, end_angle, spacing=0.05):
        length = radius * abs(end_angle - start_angle)
        count = max(1, int(math.ceil(length / spacing)))
        return [
            (cx + radius * math.cos(start_angle + (end_angle - start_angle) * index / count),
             cy + radius * math.sin(start_angle + (end_angle - start_angle) * index / count))
            for index in range(count + 1)
        ]

    def _build_points(self, path_type):
        if path_type == 'straight':
            return self._line(0.0, 0.0, 4.0, 0.0)
        if path_type == 'arc':
            return self._arc(0.0, 1.0, 1.0, -math.pi / 2.0, 0.0)
        if path_type != 'combined':
            self.get_logger().warning('未知 path_type，使用 combined')
        first = self._line(0.0, 0.0, 2.0, 0.0)
        turn = self._arc(2.0, 1.0, 1.0, -math.pi / 2.0, 0.0)[1:]
        last = self._line(3.0, 1.0, 3.0, 2.5)[1:]
        return first + turn + last

    def _publish(self):
        message = Path()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = 'odom'
        for index, (x, y) in enumerate(self.points):
            if index + 1 < len(self.points):
                next_x, next_y = self.points[index + 1]
                yaw = math.atan2(next_y - y, next_x - x)
            elif index > 0:
                prev_x, prev_y = self.points[index - 1]
                yaw = math.atan2(y - prev_y, x - prev_x)
            else:
                yaw = 0.0
            pose = PoseStamped()
            pose.header = message.header
            pose.pose.position.x = x
            pose.pose.position.y = y
            pose.pose.orientation.z = math.sin(yaw / 2.0)
            pose.pose.orientation.w = math.cos(yaw / 2.0)
            message.poses.append(pose)
        self.publisher.publish(message)


def main(args=None):
    rclpy.init(args=args)
    node = DemoPathPublisher()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
