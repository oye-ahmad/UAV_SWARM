#!/usr/bin/env python3
"""
make_map.py
-----------
Writes a map (PGM image + YAML) for nav2 map_server, with rectangular obstacles.
The map is centred on the take-off point (0, 0), like the team's coverage_map.

usage:
  ros2 run dt_bcd make_map --size 60 --res 0.2 --out ~/dt_maps/W1
  ros2 run dt_bcd make_map --size 60 --res 0.2 --out ~/dt_maps/test_obstacle \
      --box -5 5 -10 10            # one box: x_min x_max y_min y_max (metres)
  (repeat --box for more obstacles)
The same box numbers must be used for the Gazebo world (Day 4).
"""
import argparse
import os

import numpy as np


def main(args=None):
    ap = argparse.ArgumentParser(description='Make a map_server map with box obstacles')
    ap.add_argument('--size', type=float, default=60.0, help='square side in metres')
    ap.add_argument('--res', type=float, default=0.2, help='metres per pixel')
    ap.add_argument('--out', required=True, help='output path without extension')
    ap.add_argument('--box', type=float, nargs=4, action='append', default=[],
                    metavar=('XMIN', 'XMAX', 'YMIN', 'YMAX'))
    a = ap.parse_args(args)

    n = int(round(a.size / a.res))
    half = a.size / 2.0
    # 254 = free (white), 0 = occupied (black): map_server convention
    img = np.full((n, n), 254, dtype=np.uint8)
    img[0, :] = img[-1, :] = img[:, 0] = img[:, -1] = 0          # border wall
    for xmin, xmax, ymin, ymax in a.box:
        c0, c1 = int((xmin + half) / a.res), int((xmax + half) / a.res)
        r0, r1 = int((ymin + half) / a.res), int((ymax + half) / a.res)
        # image row 0 is the TOP of the map (largest y), so flip rows
        img[n - r1:n - r0, max(0, c0):min(n, c1)] = 0

    out = os.path.expanduser(a.out)
    os.makedirs(os.path.dirname(out) or '.', exist_ok=True)
    pgm = out + '.pgm'
    with open(pgm, 'wb') as f:                                   # binary PGM (P5)
        f.write(f'P5\n{n} {n}\n255\n'.encode())
        f.write(img.tobytes())
    with open(out + '.yaml', 'w') as f:
        f.write(f'image: {os.path.basename(pgm)}\n')
        f.write(f'resolution: {a.res}\n')
        f.write(f'origin: [{-half}, {-half}, 0.0]\n')
        f.write('negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n')
    print(f'Wrote {pgm} and {out}.yaml: {n}x{n} px, {len(a.box)} obstacle(s)')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
