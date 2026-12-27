#!/usr/bin/env python3
"""
bcd_planner.py
--------------
ROS 2 node: reads the map, runs BCD (bcd_core.py) and publishes the coverage path.

Subscribes: /map                  nav_msgs/OccupancyGrid  (from nav2 map_server)
Publishes : /coverage_path        nav_msgs/Path           (z = survey altitude)
            /coverage_path_cells  std_msgs/Int32MultiArray (cell id of every waypoint)
            /bcd_cells            visualization_msgs/MarkerArray (RViz)
Writes    : waypoints.csv with columns seq, x_local_m, y_local_m, z_m, cell_id, kind

Everything is published "latched" (TRANSIENT_LOCAL), so a node that starts
later still receives the last path.
"""
import csv
import os

import rclpy
from geometry_msgs.msg import Point, PoseStamped
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile
from std_msgs.msg import ColorRGBA, Int32MultiArray
from visualization_msgs.msg import Marker, MarkerArray

from . import bcd_core as bc
from . import grid_utils as gu


class BCDPlanner(Node):
    def __init__(self):
        super().__init__('bcd_planner')
        # Shared parameters (come from config/params.yaml)
        self.declare_parameter('survey_altitude_m', 20.0)
        self.declare_parameter('side_overlap', 0.1)
        self.declare_parameter('image_width', 640)
        self.declare_parameter('image_height', 480)
        self.declare_parameter('hfov_deg', 60.0)
        # Planner-only parameters
        self.declare_parameter('lane_spacing_m', 0.0)       # 0 = compute from camera
        self.declare_parameter('inflate_m', 1.0)            # safety margin around obstacles
        self.declare_parameter('start_x', 0.0)              # take-off point in map frame
        self.declare_parameter('start_y', 0.0)
        self.declare_parameter('waypoint_file', '~/coverage_map/dt_waypoints.csv')

        gp = lambda n: self.get_parameter(n).value
        self.alt = float(gp('survey_altitude_m'))
        d = float(gp('lane_spacing_m'))
        if d <= 0.0:
            d = bc.lane_spacing_from_camera(self.alt, float(gp('hfov_deg')),
                                            int(gp('image_width')), int(gp('image_height')),
                                            float(gp('side_overlap')))
        self.d = d
        self.inflate_m = float(gp('inflate_m'))
        self.start = (float(gp('start_x')), float(gp('start_y')))
        self.csv_path = os.path.expanduser(str(gp('waypoint_file')))

        latched = QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
        self.path_pub = self.create_publisher(Path, '/coverage_path', latched)
        self.cells_pub = self.create_publisher(Int32MultiArray, '/coverage_path_cells', latched)
        self.marker_pub = self.create_publisher(MarkerArray, '/bcd_cells', latched)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, latched)
        self.done = False
        self.get_logger().info(
            f'BCD planner ready: altitude {self.alt:.1f} m, lane spacing d = {self.d:.2f} m. '
            'Waiting for /map ...')

    def on_map(self, msg: OccupancyGrid):
        if self.done:
            return
        self.done = True
        info = msg.info
        res, ox, oy = info.resolution, info.origin.position.x, info.origin.position.y
        free = gu.grid_from_occupancy(msg.data, info.width, info.height)
        free = gu.inflate(free, int(round(self.inflate_m / res)))
        wps, cells, order = bc.plan(free, res, ox, oy, self.d, self.start)
        if not wps:
            self.get_logger().error('No free space found: check the map image and yaml')
            return
        length = gu.path_length_m([(w['x'], w['y']) for w in wps])
        self.get_logger().info(
            f'Map {info.width}x{info.height} @ {res:.2f} m -> {len(cells)} cells, '
            f'{len(wps)} waypoints, path {length:.0f} m, cell order {order}')

        frame = msg.header.frame_id or 'map'
        path = Path()
        path.header.frame_id = frame
        path.header.stamp = self.get_clock().now().to_msg()
        for w in wps:
            ps = PoseStamped()
            ps.header = path.header
            ps.pose.position.x, ps.pose.position.y = float(w['x']), float(w['y'])
            ps.pose.position.z = self.alt
            ps.pose.orientation.w = 1.0
            path.poses.append(ps)
        self.path_pub.publish(path)
        self.cells_pub.publish(Int32MultiArray(data=[int(w['cell']) for w in wps]))
        self.marker_pub.publish(self.cell_markers(cells, res, ox, oy, frame))

        os.makedirs(os.path.dirname(self.csv_path) or '.', exist_ok=True)
        with open(self.csv_path, 'w', newline='') as f:
            wr = csv.writer(f)
            wr.writerow(['seq', 'x_local_m', 'y_local_m', 'z_m', 'cell_id', 'kind'])
            for i, w in enumerate(wps):
                wr.writerow([i, f"{w['x']:.3f}", f"{w['y']:.3f}", f'{self.alt:.1f}',
                             w['cell'], w['kind']])
        self.get_logger().info(f'Waypoints written to {self.csv_path}')

    def cell_markers(self, cells, res, ox, oy, frame):
        ma = MarkerArray()
        clear = Marker()
        clear.action = Marker.DELETEALL
        ma.markers.append(clear)
        for i, cell in enumerate(cells):
            hue = i / max(1, len(cells))
            color = ColorRGBA(r=abs(hue * 6 - 3) - 1, g=2 - abs(hue * 6 - 2),
                              b=2 - abs(hue * 6 - 4), a=0.35)
            color.r, color.g, color.b = (min(1.0, max(0.0, v)) for v in (color.r, color.g, color.b))
            m = Marker()
            m.header.frame_id = frame
            m.ns, m.id, m.type, m.action = 'bcd_cells', cell.id, Marker.LINE_LIST, Marker.ADD
            m.scale.x = res
            m.color = color
            m.pose.orientation.w = 1.0
            for col, (r1, r2) in sorted(cell.slices.items()):
                x, y1 = gu.cell_to_world(r1, col, res, ox, oy)
                _, y2 = gu.cell_to_world(r2, col, res, ox, oy)
                m.points.extend([Point(x=x, y=y1, z=0.05), Point(x=x, y=y2, z=0.05)])
            ma.markers.append(m)
            cols = sorted(cell.slices)
            mid = cols[len(cols) // 2]
            r1, r2 = cell.slices[mid]
            tx, ty = gu.cell_to_world((r1 + r2) // 2, mid, res, ox, oy)
            t = Marker()
            t.header.frame_id = frame
            t.ns, t.id, t.type, t.action = 'bcd_ids', 1000 + cell.id, Marker.TEXT_VIEW_FACING, Marker.ADD
            t.scale.z = 2.0
            t.color = ColorRGBA(r=1.0, g=1.0, b=1.0, a=1.0)
            t.pose.position.x, t.pose.position.y, t.pose.position.z = tx, ty, 1.0
            t.pose.orientation.w = 1.0
            t.text = str(cell.id)
            ma.markers.append(t)
        return ma


def main(args=None):
    rclpy.init(args=args)
    node = BCDPlanner()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
