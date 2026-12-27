#!/usr/bin/env python3
"""
target_map.py  (Day 1 version: a CHECKER)
-----------------------------------------
Day 1 job: prove that the geotagger now publishes class + score + ground position
together on /yolo/targets (vision_msgs/Detection3DArray).
It prints one line per geotagged detection.

Days 2-3: Member B turns this into the real target map (merge, confirm,
candidate, ignore).
"""
import rclpy
from rclpy.node import Node
from vision_msgs.msg import Detection3DArray


class TargetMap(Node):
    def __init__(self):
        super().__init__('target_map')
        self.declare_parameter('tau_accept', 0.6)
        self.declare_parameter('tau_reject', 0.25)
        self.declare_parameter('merge_radius_m', 2.0)
        self.get_logger().info(
            'Target map (checker) started. tau_accept=%.2f tau_reject=%.2f r_merge=%.1f m' % (
                self.get_parameter('tau_accept').value,
                self.get_parameter('tau_reject').value,
                self.get_parameter('merge_radius_m').value))
        self.count = 0
        self.create_subscription(Detection3DArray, '/yolo/targets', self.on_targets, 10)

    def on_targets(self, msg: Detection3DArray):
        for det in msg.detections:
            if not det.results:
                continue
            hyp = det.results[0]
            p = hyp.pose.pose.position
            self.count += 1
            self.get_logger().info(
                f'#{self.count} {hyp.hypothesis.class_id} score={hyp.hypothesis.score:.2f} '
                f'at E={p.x:.1f} m, N={p.y:.1f} m')


def main(args=None):
    rclpy.init(args=args)
    node = TargetMap()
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
