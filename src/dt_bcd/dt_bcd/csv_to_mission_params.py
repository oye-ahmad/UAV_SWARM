#!/usr/bin/env python3
"""
csv_to_mission_params.py
------------------------
Converts the BCD planner's waypoints.csv into a ROS 2 parameter file that the
existing drone_mission/mission_controller understands (waypoints_x/_y/_z).
We use it on Day 1 to fly the plain BCD path once as a reference flight.

usage:
  ros2 run dt_bcd csv_to_mission_params ~/coverage_map/waypoints.csv ~/coverage_map/mission_params.yaml
"""
import csv
import os
import sys


def main(args=None):
    argv = sys.argv[1:]
    if len(argv) != 2:
        print(__doc__)
        return 1
    src = os.path.expanduser(argv[0])
    dst = os.path.expanduser(argv[1])
    xs, ys, zs = [], [], []
    with open(src, newline='') as f:
        for row in csv.DictReader(f):
            xs.append(float(row['x_local_m']))
            ys.append(float(row['y_local_m']))
            zs.append(float(row['z_m']))
    if not xs:
        print(f'No waypoints found in {src}')
        return 1

    def fmt(values):
        return '[' + ', '.join(f'{v:.3f}' for v in values) + ']'

    with open(dst, 'w') as f:
        f.write('mission_controller:\n')
        f.write('  ros__parameters:\n')
        f.write(f'    takeoff_altitude: {zs[0]:.1f}\n')
        f.write(f'    waypoints_x: {fmt(xs)}\n')
        f.write(f'    waypoints_y: {fmt(ys)}\n')
        f.write(f'    waypoints_z: {fmt(zs)}\n')
    print(f'Wrote {len(xs)} waypoints to {dst}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
