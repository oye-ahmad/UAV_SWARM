#!/usr/bin/env python3
"""
executor.py  (Day 1 version: a CHECKER, it does not fly yet)
-----------------------------------------------------------
Day 1 job: prove that the BCD planner now sends a cell id for every waypoint.
It subscribes to:
  /coverage_path        nav_msgs/Path               (from bcd_coverage_node)
  /coverage_path_cells  std_msgs/Int32MultiArray    (NEW: one cell id per waypoint)
and prints how many waypoints belong to each cell.

Days 2-3: Member A turns this node into the real executor that flies the
waypoints through MAVROS and can insert detours.
"""
from collections import Counter

import rclpy
from nav_msgs.msg import Path
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile
from std_msgs.msg import Int32MultiArray


class Executor(Node):
    def __init__(self):
        super().__init__('executor')
        # Read two parameters from params.yaml, only to prove the file is loaded.
        self.declare_parameter('rule1_enabled', False)
        self.declare_parameter('rule2_enabled', False)
        r1 = self.get_parameter('rule1_enabled').value
        r2 = self.get_parameter('rule2_enabled').value
        self.get_logger().info(f'Executor (checker) started. rule1={r1} rule2={r2}')

        # The planner publishes with TRANSIENT_LOCAL ("latched"), so we must match it
        # to receive a path that was published before this node started.
        latched = QoSProfile(depth=10, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
        self.path = None
        self.cells = None
        self.reported = False
        self.create_subscription(Path, '/coverage_path', self.on_path, latched)
        self.create_subscription(Int32MultiArray, '/coverage_path_cells', self.on_cells, latched)

    def on_path(self, msg: Path):
        self.path = msg
        self.check()

    def on_cells(self, msg: Int32MultiArray):
        self.cells = list(msg.data)
        self.check()

    def check(self):
        if self.reported or self.path is None or self.cells is None:
            return
        n_wp = len(self.path.poses)
        if n_wp != len(self.cells):
            self.get_logger().error(
                f'MISMATCH: {n_wp} waypoints but {len(self.cells)} cell ids')
            return
        per_cell = Counter(self.cells)
        order = list(dict.fromkeys(self.cells))   # cells in flight order, no repeats
        self.get_logger().info(f'OK: {n_wp} waypoints, {len(per_cell)} cells')
        self.get_logger().info(f'Cell flight order: {order}')
        for cid in order:
            self.get_logger().info(f'  cell {cid}: {per_cell[cid]} waypoints')
        self.reported = True


def main(args=None):
    rclpy.init(args=args)
    node = Executor()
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
