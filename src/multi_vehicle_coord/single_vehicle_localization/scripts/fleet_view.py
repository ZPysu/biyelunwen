#!/usr/bin/env python3
"""仅显示三车定位和测距。按地图占据格绘制障碍物，避开 WSLg 的索引纹理着色器。"""
from functools import partial
from itertools import combinations

import rclpy
from geometry_msgs.msg import Point, PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from veh_model_description.msg import UwbRange
from visualization_msgs.msg import Marker, MarkerArray


COLORS = {'veh1': (0.01, 0.36, 0.82), 'veh2': (0.88, 0.20, 0.05), 'veh3': (0.0, 0.53, 0.32)}
DARK = (0.09, 0.12, 0.20)


def marker(name, kind, color, size, x=0.0, y=0.0, z=0.0):
    m = Marker()
    m.header.frame_id = 'map'
    m.ns, m.type = name, kind
    m.pose.orientation.w = 1.0
    m.pose.position = Point(x=x, y=y, z=z)
    m.scale.x, m.scale.y, m.scale.z = size
    m.color.r, m.color.g, m.color.b = color
    m.color.a = 1.0
    return m


def label(name, text, x, y, color=DARK, size=0.28):
    m = marker(name, Marker.TEXT_VIEW_FACING, color, (0.0, 0.0, size), x, y, 0.6)
    m.text = text
    return m


class FleetView(Node):
    def __init__(self):
        super().__init__('fleet_view')
        static = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.grid = self.create_publisher(MarkerArray, 'fleet_map', static)
        self.dynamic = self.create_publisher(MarkerArray, 'fleet_view', 5)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, static)
        self.create_subscription(UwbRange, '/uwb/ranges', self.on_range, qos_profile_sensor_data)
        self.paths = {v: [] for v in COLORS}
        self.poses, self.ranges = {}, {}
        for v in COLORS:
            for source in ('pose', 'cooperative_pose'):
                self.create_subscription(PoseWithCovarianceStamped, f'/{v}/pf/{source}',
                                         partial(self.on_pose, v, source), 20)
        self.create_timer(0.1, self.draw)

    def on_map(self, msg):
        res = msg.info.resolution
        walls = marker('obstacles', Marker.CUBE_LIST, DARK, (res, res, 0.01))
        walls.pose = msg.info.origin
        for index, cell in enumerate(msg.data):
            if cell >= 65:
                row, col = divmod(index, msg.info.width)
                walls.points.append(Point(x=(col + 0.5)*res, y=(row + 0.5)*res))
        zone = marker('zone', Marker.CUBE, (1.0, 0.65, 0.05), (3.0, 1.0, 0.01), -3.0, 3.0, 0.02)
        zone.color.a = 0.42
        self.grid.publish(MarkerArray(markers=[walls, zone, label('zone_label', 'GNSS bias', -3.0, 3.9)]))

    def on_range(self, msg):
        if msg.valid:
            self.ranges[tuple(sorted((msg.vehicle_a, msg.vehicle_b)))] = msg

    def on_pose(self, v, source, msg):
        self.poses[v, source] = msg.pose.pose
        if source == 'cooperative_pose':
            self.paths[v].append(msg.pose.pose.position)

    def draw(self):
        items = []
        for v, color in COLORS.items():
            path = self.paths[v]
            if not path:
                continue
            pose = self.poses[v, 'cooperative_pose']
            p = pose.position
            if len(path) > 1:
                line = marker(v+'/track', Marker.LINE_STRIP, color, (0.055, 0.0, 0.0), z=0.08)
                line.points = path
                items.append(line)
            arrow = marker(v+'/arrow', Marker.ARROW, color, (0.62, 0.22, 0.16), p.x, p.y, 0.21)
            arrow.pose.orientation = pose.orientation
            items.extend([arrow, label(v+'/name', v, p.x, p.y + (0.5 if v == 'veh2' else -0.5), color)])
            if (v, 'pose') in self.poses:
                q = self.poses[v, 'pose'].position
                items.append(marker(v+'/solo', Marker.SPHERE, DARK, (0.12, 0.12, 0.06), q.x, q.y, 0.4))
        for a, b in combinations(COLORS, 2):
            if not self.paths[a] or not self.paths[b]:
                continue
            r = self.ranges.get((a, b))
            if r is None:
                continue
            p, q = self.paths[a][-1], self.paths[b][-1]
            edge = marker(a+b, Marker.LINE_STRIP, (0.34, 0.38, 0.48), (0.035, 0.0, 0.0), z=0.1)
            edge.points = [p, q]
            text = label(a+b+'/range', f'{r.distance_m:.2f} m', (p.x+q.x)/2, (p.y+q.y)/2+0.14)
            if self.get_clock().now().nanoseconds - (r.stamp.sec*10**9+r.stamp.nanosec) > 200000000:
                edge.action = text.action = Marker.DELETE
            items.extend([edge, text])
        self.dynamic.publish(MarkerArray(markers=items))


if __name__ == '__main__':
    rclpy.init()
    node = FleetView()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
