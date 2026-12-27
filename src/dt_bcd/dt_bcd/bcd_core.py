#!/usr/bin/env python3
"""
bcd_core.py
-----------
Boustrophedon Cellular Decomposition (Choset & Pignon, 1998) on an occupancy
grid, plus the coverage path. No ROS here, so it can be tested with plain Python.

How it works (sweep line moving left -> right, one grid column at a time):
  1. In each column, find the free vertical segments.
  2. Compare with the previous column. A segment CONTINUES a cell only if it
     overlaps exactly one previous segment AND that previous segment overlaps
     only it. Any split (one becomes two) or merge (two become one) is a
     "critical point": the old cells close and new cells open.
     -> every cell has exactly ONE free segment per column (it is x-monotone),
        so a vertical lane inside a cell never crosses an obstacle.
  3. Inside each cell, fly vertical lanes (parallel to the sweep line), spaced
     by the lane spacing d, alternating up and down. That is the boustrophedon.
  4. Order the cells greedily (nearest next cell). Lane-to-lane and
     cell-to-cell moves use A*, so no move crosses an obstacle.

Note: the team's FYP planner (coverage_planner/bcd_coverage_node.py) continues
a cell through splits and flies horizontal rows, so with an obstacle in the
middle its rows can cross the obstacle. This file is the corrected version for
the DT-BCD side project; the FYP file is left unchanged.
"""
import math
from dataclasses import dataclass, field
from typing import Dict, List, Tuple

from . import grid_utils as gu


@dataclass
class Cell:
    id: int
    slices: Dict[int, Tuple[int, int]] = field(default_factory=dict)  # col -> (r1, r2)

    @property
    def min_col(self):
        return min(self.slices)

    @property
    def max_col(self):
        return max(self.slices)

    def area_cells(self):
        return sum(r2 - r1 + 1 for r1, r2 in self.slices.values())


def column_segments(free_col):
    """Free runs in one column -> list of (r1, r2) inclusive."""
    segs, r, h = [], 0, len(free_col)
    while r < h:
        if free_col[r]:
            r1 = r
            while r < h and free_col[r]:
                r += 1
            segs.append((r1, r - 1))
        else:
            r += 1
    return segs


def _overlap(a, b):
    return min(a[1], b[1]) - max(a[0], b[0]) + 1 > 0


def decompose(free) -> List[Cell]:
    """Proper BCD: new cells at every split and merge."""
    h, w = free.shape
    cells: List[Cell] = []
    prev = []          # list of ((r1, r2), cell_id) for the previous column
    for c in range(w):
        curr_segs = column_segments(free[:, c])
        curr = []
        for seg in curr_segs:
            prev_hits = [i for i, (ps, _) in enumerate(prev) if _overlap(seg, ps)]
            cid = None
            if len(prev_hits) == 1:
                ps = prev[prev_hits[0]][0]
                curr_hits = [s for s in curr_segs if _overlap(s, ps)]
                if len(curr_hits) == 1:
                    cid = prev[prev_hits[0]][1]        # simple continuation
            if cid is None:                             # critical point -> new cell
                cid = len(cells)
                cells.append(Cell(id=cid))
            cells[cid].slices[c] = seg
            curr.append((seg, cid))
        prev = curr
    return [cell for cell in cells if cell.slices]


def lane_columns(cell: Cell, lane_spacing_cells: float) -> List[int]:
    """Evenly spaced lane columns so that no gap is wider than the lane spacing."""
    width = cell.max_col - cell.min_col + 1
    n = max(1, int(math.ceil(width / lane_spacing_cells)))
    cols = []
    for i in range(n):
        col = cell.min_col + int(round((i + 0.5) * width / n - 0.5))
        col = min(max(col, cell.min_col), cell.max_col)
        if col not in cols:
            cols.append(col)
    return cols


def cell_lanes(cell: Cell, lane_spacing_cells: float, left_to_right=True, start_up=True):
    """Ordered lane endpoints [(r, c), ...] for one cell in one of 4 variants."""
    cols = lane_columns(cell, lane_spacing_cells)
    if not left_to_right:
        cols = cols[::-1]
    pts, up = [], start_up
    for col in cols:
        r1, r2 = cell.slices[col]
        pts.extend([(r1, col), (r2, col)] if up else [(r2, col), (r1, col)])
        up = not up
    return pts


def _connect(free, a, b):
    """A* + smoothing between two grid cells. Returns intermediate cells (without a, with b)."""
    if a == b:
        return []
    if gu.line_free(free, a, b):
        return [b]
    path = gu.astar(free, a, b)
    if path is None:
        return [b]   # should not happen in a connected map; fly straight as a last resort
    return gu.smooth(free, path)[1:]


def plan(free, res, ox, oy, lane_spacing_m, start_xy=(0.0, 0.0), min_cell_area_m2=1.0):
    """
    Returns (waypoints, cells, order)
      waypoints: list of dicts {x, y, cell, kind}  kind = 'lane' | 'transit'
      cells:     list of Cell
      order:     cell ids in flight order
    """
    cells = decompose(free)
    min_cells = min_cell_area_m2 / (res * res)
    cells = [c for c in cells if c.area_cells() >= min_cells]
    by_id = {c.id: c for c in cells}
    spacing_cells = max(1.0, lane_spacing_m / res)

    sr, sc = gu.world_to_cell(start_xy[0], start_xy[1], res, ox, oy)
    start = gu.nearest_free(free, sr, sc) or (0, 0)

    waypoints, order = [], []
    cur = start
    remaining = set(by_id)
    while remaining:
        # Greedy: the cell (and lane variant) whose first point is nearest.
        best = None
        for cid in remaining:
            for ltr in (True, False):
                for up in (True, False):
                    lanes = cell_lanes(by_id[cid], spacing_cells, ltr, up)
                    d = math.hypot(lanes[0][0] - cur[0], lanes[0][1] - cur[1])
                    if best is None or d < best[0]:
                        best = (d, cid, lanes)
        _, cid, lanes = best
        remaining.remove(cid)
        order.append(cid)
        for p in _connect(free, cur, lanes[0])[:-1]:
            waypoints.append(('transit', cid, p))
        waypoints.append(('lane', cid, lanes[0]))
        for i in range(1, len(lanes)):
            hop = _connect(free, lanes[i - 1], lanes[i])
            kind = 'lane' if i % 2 == 1 else 'transit'   # odd = along a lane, even = lane-to-lane hop
            for p in hop[:-1]:
                waypoints.append((kind, cid, p))
            waypoints.append(('lane', cid, lanes[i]))
        cur = lanes[-1]

    out = []
    for kind, cid, (r, c) in waypoints:
        x, y = gu.cell_to_world(r, c, res, ox, oy)
        out.append({'x': x, 'y': y, 'cell': cid, 'kind': kind})
    return out, cells, order


def lane_spacing_from_camera(altitude_m, hfov_deg, image_w, image_h, overlap):
    """d = smaller footprint side x (1 - overlap). The smaller side is used because
    the drone's yaw may not line up with the lanes."""
    width = 2.0 * altitude_m * math.tan(math.radians(hfov_deg) / 2.0)
    height = width * image_h / image_w
    return min(width, height) * (1.0 - overlap)
