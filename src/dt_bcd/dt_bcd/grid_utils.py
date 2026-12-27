#!/usr/bin/env python3
"""
grid_utils.py
-------------
Small helpers for working on an occupancy grid. No ROS here, so they can be
tested with plain Python.

Grid convention (same as nav_msgs/OccupancyGrid):
  free[r, c] is True when the cell is free.
  r = row  (grows with y / North), c = column (grows with x / East)
  world x = origin_x + (c + 0.5) * res
  world y = origin_y + (r + 0.5) * res

Used by:
  bcd_core.py   -> A* transitions between lanes and cells (Day 1)
  executor.py   -> A* verification detours for Rule 1 (Day 4)
"""
import heapq
import math

import numpy as np


def grid_from_occupancy(data, width, height):
    """OccupancyGrid.data (row-major, -1/0/100) -> boolean free array (h, w).
    Unknown (-1) is treated as NOT free, so we never plan into unknown space."""
    arr = np.asarray(data, dtype=np.int16).reshape(height, width)
    return arr == 0


def inflate(free, n_cells):
    """Grow every obstacle by n_cells in all directions (a safety margin)."""
    if n_cells <= 0:
        return free.copy()
    occ = ~free
    h, w = occ.shape
    grown = occ.copy()
    for dr in range(-n_cells, n_cells + 1):
        for dc in range(-n_cells, n_cells + 1):
            src_r0, src_r1 = max(0, -dr), min(h, h - dr)
            src_c0, src_c1 = max(0, -dc), min(w, w - dc)
            grown[src_r0 + dr:src_r1 + dr, src_c0 + dc:src_c1 + dc] |= \
                occ[src_r0:src_r1, src_c0:src_c1]
    return ~grown


def world_to_cell(x, y, res, ox, oy):
    return int(math.floor((y - oy) / res)), int(math.floor((x - ox) / res))


def cell_to_world(r, c, res, ox, oy):
    return ox + (c + 0.5) * res, oy + (r + 0.5) * res


def nearest_free(free, r, c, max_radius=50):
    """If (r, c) is blocked, return the closest free cell (searching outwards)."""
    h, w = free.shape
    if 0 <= r < h and 0 <= c < w and free[r, c]:
        return r, c
    for rad in range(1, max_radius + 1):
        for dr in range(-rad, rad + 1):
            for dc in (-rad, rad) if abs(dr) != rad else range(-rad, rad + 1):
                rr, cc = r + dr, c + dc
                if 0 <= rr < h and 0 <= cc < w and free[rr, cc]:
                    return rr, cc
    return None


def line_free(free, a, b):
    """True if the straight line between grid cells a=(r,c) and b=(r,c) stays in free space."""
    (r0, c0), (r1, c1) = a, b
    n = max(abs(r1 - r0), abs(c1 - c0)) * 2 + 1
    for i in range(n + 1):
        t = i / n
        r = int(round(r0 + (r1 - r0) * t))
        c = int(round(c0 + (c1 - c0) * t))
        if not free[r, c]:
            return False
    return True


def astar(free, start, goal):
    """8-connected A* from start=(r,c) to goal=(r,c). Returns a list of cells, or None.
    Diagonal moves are not allowed to cut an obstacle corner."""
    h, w = free.shape
    if not (free[start] and free[goal]):
        return None
    if start == goal:
        return [start]
    sq2 = math.sqrt(2.0)
    moves = [(-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
             (-1, -1, sq2), (-1, 1, sq2), (1, -1, sq2), (1, 1, sq2)]

    def heuristic(r, c):   # octile distance: exact on an empty 8-connected grid
        dr, dc = abs(r - goal[0]), abs(c - goal[1])
        return (dr + dc) + (sq2 - 2.0) * min(dr, dc)

    g = {start: 0.0}
    parent = {start: None}
    heap = [(heuristic(*start), 0.0, start)]
    closed = set()
    while heap:
        _, gc, cur = heapq.heappop(heap)
        if cur in closed:
            continue
        if cur == goal:
            path = []
            while cur is not None:
                path.append(cur)
                cur = parent[cur]
            return path[::-1]
        closed.add(cur)
        r, c = cur
        for dr, dc, cost in moves:
            nr, nc = r + dr, c + dc
            if not (0 <= nr < h and 0 <= nc < w) or not free[nr, nc]:
                continue
            if dr and dc and not (free[r + dr, c] and free[r, c + dc]):
                continue   # no corner cutting
            ng = gc + cost
            if ng < g.get((nr, nc), float('inf')):
                g[(nr, nc)] = ng
                parent[(nr, nc)] = cur
                heapq.heappush(heap, (ng + heuristic(nr, nc), ng, (nr, nc)))
    return None


def smooth(free, path):
    """Remove waypoints that are not needed: keep a point only if the straight
    line from the last kept point to the next point would hit an obstacle."""
    if not path or len(path) <= 2:
        return list(path or [])
    out = [path[0]]
    i = 0
    while i < len(path) - 1:
        j = len(path) - 1
        while j > i + 1 and not line_free(free, path[i], path[j]):
            j -= 1
        out.append(path[j])
        i = j
    return out


def path_length_m(points_xy):
    return sum(math.hypot(x2 - x1, y2 - y1)
               for (x1, y1), (x2, y2) in zip(points_xy, points_xy[1:]))
