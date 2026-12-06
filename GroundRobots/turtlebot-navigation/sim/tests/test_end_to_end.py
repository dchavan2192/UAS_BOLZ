"""End-to-end: fake_kobuki + the real click_to_go.py, send a goal, check it arrives,
including A* around obstacles and replanning when an obstacle appears mid-drive.

Needs ROS 2 Jazzy (run with ./run.sh --test). Skipped elsewhere.
"""
import math
import os
import signal
import subprocess
import time

import pytest

rclpy = pytest.importorskip('rclpy')

HERE = os.path.dirname(os.path.abspath(__file__))
NAV = os.path.abspath(os.path.join(HERE, '..', '..'))


def _spawn(*cmd):
    return subprocess.Popen(cmd, cwd=NAV, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                            text=True, start_new_session=True)


def _stop(proc):
    if proc.poll() is None:
        os.killpg(proc.pid, signal.SIGINT)
        try:
            proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            os.killpg(proc.pid, signal.SIGKILL)
    return proc.stdout.read() if proc.stdout else ''


@pytest.fixture
def stack():
    os.environ.setdefault('ROS_DOMAIN_ID', '42')  # keep test traffic separate
    sim = _spawn('python3', 'sim/fake_kobuki.py')
    planner = _spawn('python3', 'scripts/click_to_go.py')
    yield
    logs = _stop(planner) + _stop(sim)
    print(logs)


def test_click_to_go_reaches_goal(stack):
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import Odometry
    from tf2_ros import Buffer, TransformListener

    rclpy.init()
    node = rclpy.create_node('e2e_test')
    pose = {}

    def on_odom(msg):
        q = msg.pose.pose.orientation
        pose['frame'] = (msg.header.frame_id, msg.child_frame_id)
        pose['xyyaw'] = (msg.pose.pose.position.x, msg.pose.pose.position.y,
                         math.atan2(2 * q.w * q.z, 1 - 2 * q.z * q.z))

    node.create_subscription(Odometry, '/odom', on_odom, 10)
    goal_pub = node.create_publisher(PoseStamped, '/goal_pose', 10)
    tf_buffer = Buffer()
    TransformListener(tf_buffer, node)

    try:
        # Wait for odometry and for click_to_go to subscribe to goals.
        deadline = time.time() + 20
        while time.time() < deadline and ('xyyaw' not in pose or goal_pub.get_subscription_count() == 0):
            rclpy.spin_once(node, timeout_sec=0.1)
        assert 'xyyaw' in pose, 'no /odom from fake_kobuki'
        assert pose['frame'] == ('odom', 'base_footprint')
        assert goal_pub.get_subscription_count() > 0, 'click_to_go did not subscribe'

        goal = PoseStamped()
        goal.header.frame_id = 'odom'
        goal.pose.position.x, goal.pose.position.y = 1.0, 0.5
        goal.pose.orientation.z, goal.pose.orientation.w = math.sin(math.pi / 4), math.cos(math.pi / 4)
        # click_to_go ignores goals until it has odometry, so give discovery a moment
        # and resend the goal until the robot starts moving.
        deadline = time.time() + 40
        reached = False
        next_send = 0.0
        while time.time() < deadline:
            if pose['xyyaw'][:2] == (0.0, 0.0) and time.time() > next_send:
                goal_pub.publish(goal)
                next_send = time.time() + 2.0
            rclpy.spin_once(node, timeout_sec=0.1)
            x, y, yaw = pose['xyyaw']
            if math.hypot(x - 1.0, y - 0.5) < 0.1 and abs(yaw - math.pi / 2) < 0.15:
                reached = True
                break
        assert reached, f'robot ended at {pose["xyyaw"]}'

        t = tf_buffer.lookup_transform('odom', 'base_footprint', rclpy.time.Time())
        assert math.hypot(t.transform.translation.x - 1.0, t.transform.translation.y - 0.5) < 0.15
    finally:
        node.destroy_node()
        rclpy.shutdown()


# ---------------------------------------------------------------------------
# A* around obstacles, and replanning when one appears mid-drive
# ---------------------------------------------------------------------------

ROBOT_R = 0.177


@pytest.fixture
def stack_world(tmp_path):
    """Starts fake_kobuki (optionally with a world) + click_to_go; returns a starter."""
    os.environ.setdefault('ROS_DOMAIN_ID', '42')
    procs = []

    def start(world_yaml=None):
        sim_cmd = ['python3', 'sim/fake_kobuki.py']
        if world_yaml:
            wf = tmp_path / 'world.yaml'
            wf.write_text(world_yaml)
            sim_cmd += ['--ros-args', '-p', f'world:={wf}']
        procs.append(_spawn(*sim_cmd))
        procs.append(_spawn('python3', 'scripts/click_to_go.py'))

    yield start
    logs = ''.join(_stop(p) for p in reversed(procs))
    print(logs)


def _drive(goal_xy, timeout=60.0, on_tick=None):
    """Sends a goal to click_to_go and runs until the robot is there.

    Returns (reached, truth_trail, n_paths): the true poses seen on
    /sim/ground_truth, and how many /planned_path messages arrived."""
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import Path, OccupancyGrid
    from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy

    rclpy.init()
    node = rclpy.create_node('e2e_astar_test')
    truth, paths, state = [], [], {}
    node.create_subscription(PoseStamped, '/sim/ground_truth',
                             lambda m: truth.append((m.pose.position.x, m.pose.position.y)), 50)
    node.create_subscription(Path, '/planned_path', lambda m: paths.append(len(m.poses)), 10)
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
    node.create_subscription(OccupancyGrid, '/planner_costmap',
                             lambda m: state.__setitem__('costmap', True), latched)
    goal_pub = node.create_publisher(PoseStamped, '/goal_pose', 10)
    try:
        # Wait until the sim runs and click_to_go has the map (it republishes it
        # as /planner_costmap once it has built the inflated grid).
        deadline = time.time() + 30
        while time.time() < deadline and not (truth and state.get('costmap')
                                               and goal_pub.get_subscription_count()):
            rclpy.spin_once(node, timeout_sec=0.1)
        assert truth, 'no /sim/ground_truth from fake_kobuki'
        assert state.get('costmap'), 'click_to_go never published /planner_costmap (no map?)'

        goal = PoseStamped()
        goal.header.frame_id = 'odom'
        goal.pose.position.x, goal.pose.position.y = goal_xy
        goal.pose.orientation.w = 1.0
        deadline = time.time() + timeout
        next_send = 0.0
        while time.time() < deadline:
            if not paths and time.time() > next_send:
                goal_pub.publish(goal)
                next_send = time.time() + 2.0
            rclpy.spin_once(node, timeout_sec=0.05)
            if on_tick:
                on_tick(node, truth[-1])
            x, y = truth[-1]
            if math.hypot(x - goal_xy[0], y - goal_xy[1]) < 0.1:
                # Let it settle (final yaw alignment) before reporting.
                end = time.time() + 1.0
                while time.time() < end:
                    rclpy.spin_once(node, timeout_sec=0.05)
                return True, truth, len(paths)
        return False, truth, len(paths)
    finally:
        node.destroy_node()
        rclpy.shutdown()


def _min_gap(trail, ox, oy, r):
    return min(math.hypot(x - ox, y - oy) - r - ROBOT_R for x, y in trail)


def test_astar_drives_around_obstacle(stack_world):
    # A chair leg right on the straight line to the goal, and a wall behind it.
    stack_world("""
obstacles:
  - {type: circle, x: 1.2, y: 0.0, r: 0.15}
  - {type: box, x: 1.2, y: 1.0, w: 0.4, h: 0.4}
""")
    reached, trail, _ = _drive((2.4, 0.0))
    assert reached, f'robot ended at {trail[-1]}'
    gap = _min_gap(trail, 1.2, 0.0, 0.15)
    assert gap > 0.0, f'robot touched the obstacle (gap {gap:.3f} m)'


def test_replans_when_obstacle_appears(stack_world):
    from geometry_msgs.msg import PointStamped

    stack_world()
    obstacle = (1.6, 0.0)
    sent = {}

    def drop_obstacle(node, pose):
        # Once the robot is under way on its straight path, drop an object in front.
        if 'pub' not in sent:
            sent['pub'] = node.create_publisher(PointStamped, '/sim/add_obstacle', 10)
        if pose[0] > 0.5 and not sent.get('done'):
            p = PointStamped()
            p.header.frame_id = 'odom'
            p.point.x, p.point.y = obstacle
            sent['pub'].publish(p)
            sent['done'] = True

    reached, trail, n_paths = _drive((2.8, 0.0), on_tick=drop_obstacle)
    assert sent.get('done'), 'robot never started moving'
    assert reached, f'robot ended at {trail[-1]}'
    assert n_paths >= 2, 'planner never replanned'
    gap = _min_gap(trail, obstacle[0], obstacle[1], 0.15)
    assert gap > 0.0, f'robot touched the new obstacle (gap {gap:.3f} m)'


# ---------------------------------------------------------------------------
# The real-robot setup: map_publisher.py provides /map instead of the sim
# ---------------------------------------------------------------------------


@pytest.fixture
def stack_map_publisher():
    os.environ.setdefault('ROS_DOMAIN_ID', '42')
    procs = [_spawn('python3', 'sim/fake_kobuki.py', '--ros-args', '-p', 'publish_map:=false'),
             _spawn('python3', 'scripts/map_publisher.py'),
             _spawn('python3', 'scripts/click_to_go.py')]
    yield
    print(''.join(_stop(p) for p in reversed(procs)))


def test_map_publisher_obstacle_is_avoided(stack_map_publisher):
    from geometry_msgs.msg import PointStamped

    obstacle = (1.5, 0.0)
    sent = {}

    def add_before_start(node, _pose):
        # Add an obstacle through map_publisher before the goal is sent.
        if 'pub' not in sent:
            sent['pub'] = node.create_publisher(PointStamped, '/add_obstacle', 10)
            sent['t'] = time.time()
        if not sent.get('done') and sent['pub'].get_subscription_count() and time.time() - sent['t'] > 1:
            p = PointStamped()
            p.header.frame_id = 'odom'
            p.point.x, p.point.y = obstacle
            sent['pub'].publish(p)
            sent['done'] = True

    reached, trail, n_paths = _drive((3.0, 0.0), on_tick=add_before_start)
    assert sent.get('done')
    assert reached, f'robot ended at {trail[-1]}'
    gap = _min_gap(trail, obstacle[0], obstacle[1], 0.15)
    assert gap > 0.0, f'robot touched the obstacle (gap {gap:.3f} m)'
