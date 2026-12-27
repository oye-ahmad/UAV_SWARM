#!/usr/bin/env python3
"""
geotagger.py
------------
Turns a YOLO box (pixels) into a position on the ground (map metres, ENU:
x = East, y = North), using the drone's pose and a camera that looks
STRAIGHT DOWN, mounted so that the TOP of the image points to the drone's NOSE.

Assumptions (state them in the report):
  * flat ground at z = 0 (the take-off height)
  * camera exactly nadir; frames taken while the drone is tilted more than
    'max_tilt_deg' are skipped, because tilt moves the footprint
  * pinhole camera: focal length f = (W/2) / tan(HFOV/2)

Inputs : /yolo/detections (vision_msgs/Detection2DArray)
         pose topic, default /mavros/local_position/pose (geometry_msgs/PoseStamped)
Outputs: /yolo/geotagged (geometry_msgs/PointStamped, frame 'map') and an optional CSV
         /yolo/targets   (vision_msgs/Detection3DArray, frame 'map'): position + class + score
                         together, one message per camera frame (added for DT-BCD)
"""
import csv
import math
import os

import rclpy
from geometry_msgs.msg import PointStamped, PoseStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from vision_msgs.msg import (Detection2DArray, Detection3D, Detection3DArray,
                             ObjectHypothesisWithPose)


def quat_to_euler(q):
    """Quaternion -> roll, pitch, yaw (radians)."""
    roll = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))))
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    return roll, pitch, yaw


def pixel_to_ground(u, v, width, height, hfov_rad, altitude, x, y, yaw):
    """Pixel (u, v) -> ground (east, north) for a nadir camera, image top = drone nose."""
    f = (width / 2.0) / math.tan(hfov_rad / 2.0)   # focal length in pixels (square pixels)
    right = (u - width / 2.0) * altitude / f        # metres to the right of the drone
    forward = -(v - height / 2.0) * altitude / f    # metres in front (image v grows downwards)
    east = x + forward * math.cos(yaw) + right * math.sin(yaw)
    north = y + forward * math.sin(yaw) - right * math.cos(yaw)
    return east, north


class Geotagger(Node):
    def __init__(self):
        super().__init__('geotagger')
        self.declare_parameter('pose_topic', '/mavros/local_position/pose')
        self.declare_parameter('image_width', 640)
        self.declare_parameter('image_height', 480)
        self.declare_parameter('hfov_deg', 60.0)          # must match the camera in the SDF
        self.declare_parameter('min_altitude', 2.0)       # ignore detections during take-off
        self.declare_parameter('max_tilt_deg', 10.0)
        self.declare_parameter('min_score', 0.4)
        self.declare_parameter('csv_path', '')

        self.w = int(self.get_parameter('image_width').value)
        self.h = int(self.get_parameter('image_height').value)
        self.hfov = math.radians(float(self.get_parameter('hfov_deg').value))
        self.min_alt = float(self.get_parameter('min_altitude').value)
        self.max_tilt = math.radians(float(self.get_parameter('max_tilt_deg').value))
        self.min_score = float(self.get_parameter('min_score').value)
        csv_path = os.path.expanduser(str(self.get_parameter('csv_path').value))

        self.pose = None
        # MAVROS publishes pose with "sensor data" QoS (best effort), so we must match it
        self.create_subscription(PoseStamped, self.get_parameter('pose_topic').value,
                                 self.on_pose, qos_profile_sensor_data)
        self.create_subscription(Detection2DArray, '/yolo/detections', self.on_detections, 10)
        self.pub = self.create_publisher(PointStamped, '/yolo/geotagged', 10)
        # DT-BCD: class + score + ground position in one message
        self.targets_pub = self.create_publisher(Detection3DArray, '/yolo/targets', 10)

        self.writer = None
        if csv_path:
            os.makedirs(os.path.dirname(csv_path) or '.', exist_ok=True)
            self.csv_file = open(csv_path, 'w', newline='')
            self.writer = csv.writer(self.csv_file)
            self.writer.writerow(['stamp_s', 'class', 'score', 'east_m', 'north_m',
                                  'drone_x', 'drone_y', 'drone_z', 'yaw_deg'])
        self.get_logger().info('Geotagger ready (nadir camera, flat ground)')

    def on_pose(self, msg: PoseStamped):
        self.pose = msg

    def on_detections(self, msg: Detection2DArray):
        if self.pose is None or not msg.detections:
            return
        p = self.pose.pose.position
        roll, pitch, yaw = quat_to_euler(self.pose.pose.orientation)
        if p.z < self.min_alt or abs(roll) > self.max_tilt or abs(pitch) > self.max_tilt:
            return
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        targets = Detection3DArray()
        targets.header.stamp = msg.header.stamp
        targets.header.frame_id = 'map'
        for det in msg.detections:
            if not det.results or det.results[0].hypothesis.score < self.min_score:
                continue
            name = det.results[0].hypothesis.class_id
            score = det.results[0].hypothesis.score
            e, n = pixel_to_ground(det.bbox.center.position.x, det.bbox.center.position.y,
                                   self.w, self.h, self.hfov, p.z, p.x, p.y, yaw)
            pt = PointStamped()
            pt.header.stamp = msg.header.stamp
            pt.header.frame_id = 'map'
            pt.point.x, pt.point.y = e, n
            self.pub.publish(pt)

            # DT-BCD: same detection as a Detection3D (z = 0: flat ground)
            hyp = ObjectHypothesisWithPose()
            hyp.hypothesis.class_id = str(name)
            hyp.hypothesis.score = float(score)
            hyp.pose.pose.position.x, hyp.pose.pose.position.y = e, n
            hyp.pose.pose.orientation.w = 1.0
            d3 = Detection3D()
            d3.header = targets.header
            d3.results.append(hyp)
            d3.bbox.center.position.x, d3.bbox.center.position.y = e, n
            d3.bbox.center.orientation.w = 1.0
            targets.detections.append(d3)

            self.get_logger().info(f'{name} {score:.2f} at E={e:.1f} m, N={n:.1f} m '
                                   f'(drone at {p.x:.1f}, {p.y:.1f}, {p.z:.1f} m)')
            if self.writer:
                self.writer.writerow([f'{stamp:.3f}', name, f'{score:.3f}', f'{e:.2f}', f'{n:.2f}',
                                      f'{p.x:.2f}', f'{p.y:.2f}', f'{p.z:.2f}',
                                      f'{math.degrees(yaw):.1f}'])

        if targets.detections:
            self.targets_pub.publish(targets)

    def close(self):
        if self.writer:
            self.csv_file.close()


def main(args=None):
    rclpy.init(args=args)
    node = Geotagger()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
