"""Unit tests for A* on the simulator's map (no ROS needed)."""
import math
import os
import sys

import pytest

HERE = os.path.dirname(__file__)
sys.path.insert(0, os.path.join(HERE, '..'))
sys.path.insert(0, os.path.join(HERE, '..', '..', 'scripts'))
from fake_kobuki import map_bounds, rasterize, load_world, collides, KOBUKI_RADIUS  # noqa: E402
from grid_planner import (GridMap, PlanError, plan_route, path_clearance,  # noqa: E402
                          first_blocked_index)

RES = 0.05


def make_grid(obstacles, bounds=None, **kw):
    bounds = bounds or map_bounds(obstacles)
    w, h, data = rasterize(obstacles, bounds, RES)
    return GridMap(w, h, RES, bounds[0], bounds[1], data, **kw)


def assert_collision_free(path, obstacles, radius=KOBUKI_RADIUS):
    for x, y in path:
        assert not collides(x, y, radius, obstacles), f'path hits an obstacle at ({x:.2f}, {y:.2f})'


def length(path):
    return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(path, path[1:]))


def test_rasterize_thin_wall_has_no_gaps():
    wall = [{'type': 'box', 'x': 0.0, 'y': 0.0, 'w': 0.02, 'h': 2.0}]
    bounds = (-1.0, -1.5, 1.0, 1.5)
    w, h, data = rasterize(wall, bounds, RES)
    for row in range(h):
        y = bounds[1] + (row + 0.5) * RES
        if abs(y) < 0.95:
            assert any(data[row * w + c] for c in range(w)), f'gap in wall at y={y:.2f}'


def test_empty_map_gives_straight_line():
    g = make_grid([], bounds=(-3, -3, 3, 3))
    path, ends = plan_route(g, (0.0, 0.0), [(2.0, 1.0)])
    assert path[0] == (0.0, 0.0) and path[-1] == (2.0, 1.0)
    assert ends == [len(path) - 1]
    assert math.isclose(length(path), math.hypot(2, 1), rel_tol=1e-6)
    assert all(math.hypot(b[0] - a[0], b[1] - a[1]) <= 0.05 + 1e-9 for a, b in zip(path, path[1:]))


def test_goes_around_obstacle_in_the_way():
    obs = [{'type': 'circle', 'x': 1.5, 'y': 0.0, 'r': 0.15}]
    g = make_grid(obs)
    path, _ = plan_route(g, (0.0, 0.0), [(3.0, 0.0)])
    assert path[-1] == (3.0, 0.0)
    assert_collision_free(path, obs)
    assert min(g.clearance_at(*p) for p in path) >= g.inflation_radius - RES
    assert length(path) < 3.6   # a detour, not a wander


def test_example_world_routes():
    obs = load_world(os.path.join(HERE, '..', 'worlds', 'example.yaml'))
    g = make_grid(obs)
    for goal in [(3.0, 0.0), (2.5, 1.7), (4.5, -1.5), (0.0, 1.5)]:
        path, _ = plan_route(g, (0.0, 0.0), [goal])
        assert_collision_free(path, obs)
        assert math.hypot(path[-1][0] - goal[0], path[-1][1] - goal[1]) < 0.3


def test_waypoints_are_visited_in_order():
    obs = [{'type': 'circle', 'x': 1.0, 'y': 0.0, 'r': 0.15}]
    g = make_grid(obs, bounds=(-2, -2, 3, 3))
    wps = [(1.0, 1.0), (2.0, 0.0)]
    path, ends = plan_route(g, (0.0, 0.0), wps)
    assert len(ends) == 2 and ends[1] == len(path) - 1
    assert path[ends[0]] == wps[0]


def test_goal_inside_obstacle_snaps_or_fails():
    obs = [{'type': 'circle', 'x': 1.5, 'y': 0.0, 'r': 0.1}]
    g = make_grid(obs)
    path, _ = plan_route(g, (0.0, 0.0), [(1.5, 0.0)])     # snaps to the nearest free spot
    assert_collision_free(path, obs)
    assert math.hypot(path[-1][0] - 1.5, path[-1][1]) < 0.3 + 0.1 + RES
    big = [{'type': 'box', 'x': 2.0, 'y': 0.0, 'w': 1.5, 'h': 1.5}]
    with pytest.raises(PlanError):
        plan_route(make_grid(big), (0.0, 0.0), [(2.0, 0.0)])


def test_no_way_through_raises():
    # Robot inside a closed box.
    walls = [{'type': 'box', 'x': 0.0, 'y': 1.0, 'w': 2.0, 'h': 0.05},
             {'type': 'box', 'x': 0.0, 'y': -1.0, 'w': 2.0, 'h': 0.05},
             {'type': 'box', 'x': 1.0, 'y': 0.0, 'w': 0.05, 'h': 2.0},
             {'type': 'box', 'x': -1.0, 'y': 0.0, 'w': 0.05, 'h': 2.0}]
    g = make_grid(walls)
    with pytest.raises(PlanError):
        plan_route(g, (0.0, 0.0), [(1.5, 0.0)])


def test_goal_off_map_raises():
    g = make_grid([], bounds=(-1, -1, 1, 1))
    with pytest.raises(PlanError):
        plan_route(g, (0.0, 0.0), [(5.0, 0.0)])


def test_new_obstacle_blocks_path_and_replan_avoids_it():
    world = [{'type': 'box', 'x': 2.0, 'y': 2.0, 'w': 6.0, 'h': 0.05}]
    bounds = map_bounds(world)
    g0 = make_grid(world, bounds)
    path, _ = plan_route(g0, (0.0, 0.0), [(3.0, 0.0)])
    base = path_clearance(g0, path)
    assert first_blocked_index(g0, path, 0, base) is None

    new = world + [{'type': 'circle', 'x': 1.5, 'y': 0.0, 'r': 0.15}]
    g1 = make_grid(new, bounds)
    i = first_blocked_index(g1, path, 0, base)
    assert i is not None and abs(path[i][0] - 1.5) < 0.5
    # Already past the obstacle: nothing to replan.
    past = next(k for k, p in enumerate(path) if p[0] > 2.0)
    assert first_blocked_index(g1, path, past, base) is None

    path2, _ = plan_route(g1, path[5], [(3.0, 0.0)])
    assert_collision_free(path2, new)


def test_start_close_to_wall_backs_out_without_replanning_forever():
    wall = [{'type': 'box', 'x': 0.0, 'y': 0.3, 'w': 3.0, 'h': 0.05}]   # 0.27 m from robot centre
    g = make_grid(wall, bounds=(-2, -2, 2, 2), inflation_radius=0.3)
    path, _ = plan_route(g, (0.0, 0.0), [(1.0, -1.0)])
    assert path[-1] == (1.0, -1.0)
    base = path_clearance(g, path)
    assert first_blocked_index(g, path, 0, base) is None
