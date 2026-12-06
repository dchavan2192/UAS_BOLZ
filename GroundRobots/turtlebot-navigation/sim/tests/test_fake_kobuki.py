"""Unit tests for the simulator's kinematics and geometry (no ROS needed)."""
import math
import os
import random
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from fake_kobuki import (SimBase, unicycle_step, collides, ray_distance, load_world,  # noqa: E402
                         KOBUKI_MAX_LINEAR, KOBUKI_MAX_ANGULAR)

DT = 0.02


def run(sim, v, w, seconds):
    for _ in range(int(round(seconds / DT))):
        sim.set_cmd(v, w)
        sim.step(DT)


def test_straight_line():
    sim = SimBase()
    run(sim, 0.2, 0.0, 2.0)
    x, y, yaw = sim.odom_pose
    assert math.isclose(x, 0.4, abs_tol=1e-6) and abs(y) < 1e-9 and abs(yaw) < 1e-9


def test_full_circle_returns_to_start():
    sim = SimBase()
    w = 2 * math.pi / 12.0   # one full turn in exactly 600 steps
    run(sim, 0.2, w, 12.0)
    x, y, yaw = sim.odom_pose
    assert math.hypot(x, y) < 1e-3 and abs(yaw) < 1e-3


def test_turn_in_place():
    sim = SimBase()
    run(sim, 0.0, math.pi / 2, 1.0)
    x, y, yaw = sim.odom_pose
    assert math.hypot(x, y) < 1e-9 and math.isclose(yaw, math.pi / 2, abs_tol=1e-3)


def test_exact_integration_matches_arc():
    x, y, yaw = unicycle_step(0, 0, 0, 1.0, math.pi / 2, 1.0)  # quarter circle radius 2/pi
    r = 2 / math.pi
    assert math.isclose(x, r, abs_tol=1e-9) and math.isclose(y, r, abs_tol=1e-9)


def test_speed_limits():
    sim = SimBase()
    sim.set_cmd(5.0, -10.0)
    assert sim.cmd == (KOBUKI_MAX_LINEAR, -KOBUKI_MAX_ANGULAR)


def test_cmd_timeout_stops_robot():
    sim = SimBase(cmd_timeout=0.6)
    sim.set_cmd(0.2, 0.0)
    for _ in range(int(2.0 / DT)):  # no new commands for 2 s
        sim.step(DT)
    assert sim.v == 0.0
    assert math.isclose(sim.odom_pose[0], 0.2 * 0.6, abs_tol=0.2 * DT + 1e-9)


def test_accel_limit():
    sim = SimBase(max_linear_accel=0.5)
    sim.set_cmd(0.4, 0.0)
    sim.step(0.1)
    assert math.isclose(sim.v, 0.05)
    run(sim, 0.4, 0.0, 1.0)
    assert math.isclose(sim.v, 0.4)


def test_noise_makes_odom_drift_but_not_truth():
    sim = SimBase(noise_linear=0.05, noise_angular=0.1, rng=random.Random(1))
    run(sim, 0.2, 0.3, 10.0)
    clean = SimBase()
    run(clean, 0.2, 0.3, 10.0)
    assert sim.true_pose == clean.true_pose
    assert math.hypot(sim.odom_pose[0] - clean.odom_pose[0],
                      sim.odom_pose[1] - clean.odom_pose[1]) > 1e-3


def test_bumper_stops_at_obstacle():
    obs = [{'type': 'circle', 'x': 1.0, 'y': 0.0, 'r': 0.1}]
    sim = SimBase(obstacles=obs)
    run(sim, 0.3, 0.0, 10.0)
    assert sim.bumped
    x = sim.true_pose[0]
    assert 1.0 - 0.1 - sim.radius - 0.02 < x < 1.0 - 0.1 - sim.radius


def test_collides_box():
    box = [{'type': 'box', 'x': 0.0, 'y': 0.0, 'w': 1.0, 'h': 1.0}]
    assert collides(0.6, 0.0, 0.2, box)
    assert not collides(0.8, 0.0, 0.2, box)
    assert collides(0.0, 0.0, 0.01, box)


def test_ray_distance():
    obs = [{'type': 'circle', 'x': 2.0, 'y': 0.0, 'r': 0.5},
           {'type': 'box', 'x': 0.0, 'y': 3.0, 'w': 2.0, 'h': 1.0}]
    assert math.isclose(ray_distance(0, 0, 0.0, obs, 10), 1.5)
    assert math.isclose(ray_distance(0, 0, math.pi / 2, obs, 10), 2.5)
    assert ray_distance(0, 0, math.pi, obs, 10) == math.inf
    assert ray_distance(0, 0, 0.0, obs, 1.0) == math.inf   # beyond max range


def test_load_example_world():
    path = os.path.join(os.path.dirname(__file__), '..', 'worlds', 'example.yaml')
    obs = load_world(path)
    assert len(obs) == 6
    assert not collides(0.0, 0.0, 0.177, obs)  # robot starts in free space


def test_load_lab_world():
    path = os.path.join(os.path.dirname(__file__), '..', 'worlds', 'lab.yaml')
    obs = load_world(path)
    assert len(obs) >= 4
    assert not collides(0.0, 0.0, 0.177, obs)  # robot starts in free space


def test_robot_model_fits_the_kobuki():
    sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', '..', 'scripts'))
    from robot_model import turtlebot2_parts
    parts = turtlebot2_parts()
    for p in parts:
        r = math.hypot(abs(p['x']) + p['sx'] / 2, abs(p['y']) + p['sy'] / 2) if p['type'] == 'box' \
            else math.hypot(p['x'], p['y']) + p['sx'] / 2
        assert r <= 0.19, p          # nothing sticks out past the bumper
        assert p['z'] - p['sz'] / 2 >= 0.0
    assert max(p['z'] + p['sz'] / 2 for p in parts) < 0.45
