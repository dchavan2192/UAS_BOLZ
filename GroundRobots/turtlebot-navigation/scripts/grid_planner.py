#!/usr/bin/env python3
"""
grid_planner.py - A* path planning on an occupancy grid (plain Python, no ROS).

Used by click_to_go.py. The grid has the same layout as a ROS nav_msgs/OccupancyGrid,
so it works the same whether the map comes from the simulator's world file today or
from a lidar map (slam_toolbox, map_server) later:

  data[row * width + col], row 0 at the map origin, values 0..100 (occupied >= 50),
  -1 unknown. Cell (col, row) has its centre at
  origin + ((col + 0.5) * resolution, (row + 0.5) * resolution), in the map frame.

How a plan is made:
  1. Clearance: distance from every cell to the nearest occupied cell (capped).
  2. Cells closer than inflation_radius (robot radius + margin) are forbidden.
  3. A* (8-connected). Steps near obstacles cost extra (cost_radius, cost_weight),
     so the path keeps away from walls when there is room.
  4. The jagged grid path is shortened with straight lines, but only where the
     shortcut keeps at least as much clearance as the A* path it replaces.
  5. Resampled every `spacing` metres for the pure pursuit follower.
"""

import heapq
import math

SQRT2 = math.sqrt(2.0)


class GridMap:
    """An occupancy grid plus the clearance field that planning needs."""

    def __init__(self, width, height, resolution, origin_x, origin_y, data,
                 inflation_radius=0.22, cost_radius=0.5, occupied_threshold=50,
                 unknown_is_free=True, origin_yaw=0.0):
        if len(data) != width * height:
            raise ValueError(f'grid data has {len(data)} cells, expected {width * height}')
        self.width = width
        self.height = height
        self.resolution = resolution
        self.origin_x = origin_x
        self.origin_y = origin_y
        self.origin_yaw = origin_yaw
        self.inflation_radius = inflation_radius
        self.cost_radius = max(cost_radius, inflation_radius)
        self.occupied = bytearray(
            1 if (v >= occupied_threshold or (v < 0 and not unknown_is_free)) else 0
            for v in data)
        self.clearance = self._clearance_field()

    # ----- coordinates -----
    def world_to_cell(self, x, y):
        dx, dy = x - self.origin_x, y - self.origin_y
        if self.origin_yaw:
            c, s = math.cos(self.origin_yaw), math.sin(self.origin_yaw)
            dx, dy = c * dx + s * dy, -s * dx + c * dy
        return int(math.floor(dx / self.resolution)), int(math.floor(dy / self.resolution))

    def cell_to_world(self, col, row):
        lx, ly = (col + 0.5) * self.resolution, (row + 0.5) * self.resolution
        if self.origin_yaw:
            c, s = math.cos(self.origin_yaw), math.sin(self.origin_yaw)
            lx, ly = c * lx - s * ly, s * lx + c * ly
        return self.origin_x + lx, self.origin_y + ly

    def in_bounds(self, col, row):
        return 0 <= col < self.width and 0 <= row < self.height

    def clearance_at(self, x, y):
        """Distance (m) from (x, y) to the nearest obstacle, capped at cost_radius.
        Points off the map count as 0 (unplannable)."""
        col, row = self.world_to_cell(x, y)
        if not self.in_bounds(col, row):
            return 0.0
        return self.clearance[row * self.width + col]

    def is_free(self, x, y):
        return self.clearance_at(x, y) >= self.inflation_radius

    # ----- clearance field -----
    def _clearance_field(self):
        """Distance from each cell centre to the nearest occupied cell, capped at
        cost_radius. Stamps a disc around every occupied cell that borders a
        non-occupied one (interior cells can't be the nearest)."""
        w, h, res = self.width, self.height, self.resolution
        cap = self.cost_radius
        clear = [cap] * (w * h)
        occ = self.occupied
        r_cells = int(math.ceil(cap / res))
        disc = []
        for dr in range(-r_cells, r_cells + 1):
            for dc in range(-r_cells, r_cells + 1):
                d = math.hypot(dc, dr) * res
                if d < cap:
                    disc.append((dc, dr, d))
        for row in range(h):
            base = row * w
            for col in range(w):
                if not occ[base + col]:
                    continue
                border = False
                for nc, nr in ((col + 1, row), (col - 1, row), (col, row + 1), (col, row - 1)):
                    if 0 <= nc < w and 0 <= nr < h and not occ[nr * w + nc]:
                        border = True
                        break
                if not border:
                    clear[base + col] = 0.0
                    continue
                for dc, dr, d in disc:
                    c2, r2 = col + dc, row + dr
                    if 0 <= c2 < w and 0 <= r2 < h:
                        i = r2 * w + c2
                        if d < clear[i]:
                            clear[i] = d
        return clear

    def inflated_grid(self):
        """OccupancyGrid-style data for display: 100 forbidden, 1..60 near obstacles, 0 free."""
        out = []
        span = self.cost_radius - self.inflation_radius
        for c in self.clearance:
            if c < self.inflation_radius:
                out.append(100)
            elif span > 0 and c < self.cost_radius:
                out.append(int(1 + 59 * (self.cost_radius - c) / span))
            else:
                out.append(0)
        return out


class PlanError(Exception):
    pass


def _step_cost(grid, idx, length, cost_weight):
    c = grid.clearance[idx]
    span = grid.cost_radius - grid.inflation_radius
    if span <= 0 or c >= grid.cost_radius:
        return length
    return length * (1.0 + cost_weight * (grid.cost_radius - c) / span)


def _nearest_free_cell(grid, col, row, max_dist):
    """Breadth-first search for the closest plannable cell within max_dist metres."""
    w = grid.width
    max_cells = int(math.ceil(max_dist / grid.resolution))
    best = None
    for radius in range(1, max_cells + 1):
        for dr in range(-radius, radius + 1):
            for dc in range(-radius, radius + 1):
                if max(abs(dc), abs(dr)) != radius:
                    continue
                c2, r2 = col + dc, row + dr
                if not grid.in_bounds(c2, r2):
                    continue
                if grid.clearance[r2 * w + c2] >= grid.inflation_radius:
                    d = math.hypot(dc, dr)
                    if d * grid.resolution <= max_dist and (best is None or d < best[0]):
                        best = (d, c2, r2)
        if best is not None:
            return best[1], best[2]
    return None


def astar_cells(grid, start, goal, cost_weight=3.0):
    """A* between two cells (col, row). Returns a list of cells, or None."""
    w = grid.width
    free = grid.inflation_radius
    sc, sr = start
    gc, gr = goal
    s_idx, g_idx = sr * w + sc, gr * w + gc
    moves = ((1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
             (1, 1, SQRT2), (1, -1, SQRT2), (-1, 1, SQRT2), (-1, -1, SQRT2))
    g_cost = {s_idx: 0.0}
    parent = {s_idx: None}
    closed = set()
    heap = [(math.hypot(gc - sc, gr - sr), 0.0, s_idx)]
    while heap:
        _, g, idx = heapq.heappop(heap)
        if idx in closed:
            continue
        if idx == g_idx:
            cells = []
            while idx is not None:
                cells.append((idx % w, idx // w))
                idx = parent[idx]
            return cells[::-1]
        closed.add(idx)
        col, row = idx % w, idx // w
        for dc, dr, length in moves:
            c2, r2 = col + dc, row + dr
            if not (0 <= c2 < w and 0 <= r2 < grid.height):
                continue
            n = r2 * w + c2
            if n in closed or grid.clearance[n] < free:
                continue
            if dc and dr and (grid.clearance[row * w + c2] < free or
                              grid.clearance[r2 * w + col] < free):
                continue  # don't cut a forbidden corner diagonally
            ng = g + _step_cost(grid, n, length, cost_weight)
            if ng < g_cost.get(n, math.inf):
                g_cost[n] = ng
                parent[n] = idx
                heapq.heappush(heap, (ng + math.hypot(gc - c2, gr - r2), ng, n))
    return None


def _line_min_clearance(grid, a, b):
    """Smallest clearance along the straight line between two world points."""
    d = math.hypot(b[0] - a[0], b[1] - a[1])
    n = max(1, int(math.ceil(d / (grid.resolution * 0.5))))
    best = math.inf
    for i in range(1, n + 1):   # the start point itself was checked by the caller
        t = i / n
        best = min(best, grid.clearance_at(a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])))
    return best


def shortcut(grid, pts):
    """Replace runs of the grid path with straight lines where the line keeps at
    least as much clearance as the part of the path it replaces."""
    if len(pts) <= 2:
        return list(pts)
    clear = [grid.clearance_at(x, y) for x, y in pts]
    out = [pts[0]]
    i = 0
    while i < len(pts) - 1:
        best_j = i + 1
        run_min = clear[i + 1]
        for j in range(i + 2, len(pts)):
            run_min = min(run_min, clear[j])
            if _line_min_clearance(grid, pts[i], pts[j]) >= min(run_min, grid.cost_radius) - 1e-9:
                best_j = j
        out.append(pts[best_j])
        i = best_j
    return out


def resample(pts, spacing):
    out = [tuple(pts[0])]
    for a, b in zip(pts, pts[1:]):
        seg = math.hypot(b[0] - a[0], b[1] - a[1])
        n = max(1, int(math.ceil(seg / spacing)))
        for k in range(1, n + 1):
            t = k / n
            out.append((a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])))
    return out


def plan_segment(grid, start, goal, cost_weight=3.0, snap_distance=0.3):
    """A* from start to goal (world (x, y) in the map frame). Returns a list of
    (x, y) corner points including the exact start and goal. Raises PlanError."""
    sc = grid.world_to_cell(*start)
    gc = grid.world_to_cell(*goal)
    if not grid.in_bounds(*gc):
        raise PlanError(f'goal ({goal[0]:.2f}, {goal[1]:.2f}) is outside the map')
    if not grid.in_bounds(*sc):
        raise PlanError(f'robot ({start[0]:.2f}, {start[1]:.2f}) is outside the map')

    prefix, suffix = [tuple(start)], [tuple(goal)]
    w = grid.width
    if grid.clearance[sc[1] * w + sc[0]] < grid.inflation_radius:
        # Robot is already too close to something (e.g. an obstacle appeared next to
        # it): first back out to the nearest cell with enough clearance.
        free = _nearest_free_cell(grid, sc[0], sc[1], max(snap_distance, grid.inflation_radius * 2))
        if free is None:
            raise PlanError('robot is boxed in by obstacles')
        sc = free
    if grid.clearance[gc[1] * w + gc[0]] < grid.inflation_radius:
        free = _nearest_free_cell(grid, gc[0], gc[1], snap_distance)
        if free is None:
            raise PlanError(f'goal ({goal[0]:.2f}, {goal[1]:.2f}) is on or too close to an obstacle')
        gc = free
        suffix = [grid.cell_to_world(*gc)]   # stop at the free cell, not in the obstacle

    cells = astar_cells(grid, sc, gc, cost_weight)
    if cells is None:
        raise PlanError(f'no collision-free path to ({goal[0]:.2f}, {goal[1]:.2f})')
    mid = [grid.cell_to_world(c, r) for c, r in cells[1:-1]]
    pts = prefix + mid + suffix
    # The exact start/goal may sit off the cell centres; keep them as path ends.
    return shortcut(grid, pts)


def plan_route(grid, start, waypoints, spacing=0.05, cost_weight=3.0, snap_distance=0.3):
    """Plans start -> waypoints[0] -> ... -> waypoints[-1].

    Returns (path, ends): path is (x, y) sampled every `spacing` metres, and ends[k]
    is the index in path where the segment to waypoints[k] finishes.
    """
    path = [tuple(start)]
    ends = []
    prev = tuple(start)
    for wp in waypoints:
        corners = plan_segment(grid, prev, wp, cost_weight, snap_distance)
        seg = resample(corners, spacing)
        path.extend(seg[1:])
        ends.append(len(path) - 1)
        prev = path[-1]
    return path, ends


def path_clearance(grid, path):
    return [grid.clearance_at(x, y) for x, y in path]


def first_blocked_index(grid, path, start_idx=0, baseline=None):
    """Index of the first path point (from start_idx) that is now closer than
    inflation_radius to an obstacle, or None if the rest of the path is clear.

    baseline: clearances from path_clearance() when the path was planned. A point
    only counts as blocked if it got worse since then, so a path that starts close
    to a wall (allowed, the robot backs out) doesn't trigger endless replanning.
    """
    need = grid.inflation_radius
    for i in range(start_idx, len(path)):
        c = grid.clearance_at(*path[i])
        if c < need and (baseline is None or i >= len(baseline) or c < baseline[i] - 1e-6):
            return i
    return None
