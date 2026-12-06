"""End-to-end: lidar SLAM (slam_toolbox) on the fake lidar.

1. Map the lab world with slam_toolbox and save the map.
2. Put the robot down somewhere else, with odometry noise on, localise on the
   saved map from a rough "2D pose estimate" guess, and drive to a goal given in
   the map frame. The robot must end up at the goal in the real world.

Needs ROS 2 Jazzy and slam_toolbox (run with ./run.sh --test). Skipped elsewhere.
"""
import math
import os
import shutil
import subprocess
import time

import pytest

try:
    import rclpy
    HAVE_SLAM = subprocess.run(['ros2', 'pkg', 'prefix', 'slam_toolbox'],
                               capture_output=True).returncode == 0
except ImportError:
    rclpy, HAVE_SLAM = None, False
# A mark, not a module-level pytest.skip(): with ROS's launch_testing pytest plugin
# loaded, a module-level skip here stopped every other test file from being collected.
pytestmark = pytest.mark.skipif(not HAVE_SLAM, reason='needs ROS 2 and slam_toolbox')

if HAVE_SLAM:
    from test_end_to_end import _spawn, _stop  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
NAV = os.path.abspath(os.path.join(HERE, '..', '..'))
WORLD = 'sim/worlds/lab.yaml'
SIM = ['python3', 'sim/fake_kobuki.py', '--ros-args', '-p', f'world:={WORLD}',
       '-p', 'enable_scan:=true', '-p', 'publish_map:=false', '-p', 'world_frame:=map']


def _yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def _wait(node, cond, timeout):
    deadline = time.time() + timeout
    while time.time() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
        if cond():
            return True
    return False


def test_map_then_localise_and_drive(tmp_path):
    os.environ['ROS_DOMAIN_ID'] = '43'
    map_file = str(tmp_path / 'lab')

    from nav_msgs.msg import OccupancyGrid
    from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
    from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
    from tf2_ros import Buffer, TransformListener

    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)

    # ---------- 1. mapping ----------
    procs = [_spawn(*SIM),
             _spawn('ros2', 'launch', 'slam_toolbox', 'online_async_launch.py',
                    'slam_params_file:=' + os.path.join(NAV, 'sim/slam/mapping.yaml'))]
    rclpy.init()
    node = rclpy.create_node('slam_test_mapping')
    maps = []
    node.create_subscription(OccupancyGrid, '/map', maps.append, latched)
    try:
        assert _wait(node, lambda: maps, 30), 'slam_toolbox published no /map'
        m = maps[-1]
        assert m.header.frame_id == 'map'
        # The lab is 6 x 5 m: the map should be about that big.
        w, h = m.info.width * m.info.resolution, m.info.height * m.info.resolution
        assert 5.5 < w < 7.0 and 4.5 < h < 6.0, (w, h)
        r = subprocess.run(['ros2', 'service', 'call', '/slam_toolbox/serialize_map',
                            'slam_toolbox/srv/SerializePoseGraph', f"{{filename: '{map_file}'}}"],
                           capture_output=True, text=True, timeout=30)
        assert 'result=0' in r.stdout, r.stdout + r.stderr
        assert os.path.exists(map_file + '.posegraph')
    finally:
        node.destroy_node()
        rclpy.shutdown()
        print(''.join(_stop(p) for p in reversed(procs)))
    time.sleep(2)

    # ---------- 2. localisation from a rough guess, with odometry noise ----------
    true_start = (3.0, 1.0, math.pi / 2)
    params = tmp_path / 'localization.yaml'
    shutil.copy(os.path.join(NAV, 'sim/slam/localization.yaml'), params)
    with open(params, 'a') as f:
        f.write(f'    map_file_name: {map_file}\n    map_start_pose: [0.0, 0.0, 0.0]\n')
    procs = [_spawn(*SIM, '-p', f'start_x:={true_start[0]}', '-p', f'start_y:={true_start[1]}',
                    '-p', f'start_yaw:={true_start[2]}', '-p', 'noise_linear:=0.05',
                    '-p', 'noise_angular:=0.1', '-p', 'seed:=3'),
             _spawn('ros2', 'launch', 'slam_toolbox', 'localization_launch.py',
                    f'slam_params_file:={params}'),
             _spawn('python3', 'scripts/click_to_go.py')]
    rclpy.init()
    node = rclpy.create_node('slam_test_localise')
    truth = []
    node.create_subscription(PoseStamped, '/sim/ground_truth',
                             lambda m: truth.append((m.pose.position.x, m.pose.position.y)), 50)
    init_pub = node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
    goal_pub = node.create_publisher(PoseStamped, '/goal_pose', 10)
    tfb = Buffer()
    TransformListener(tfb, node)

    def robot_in_map():
        try:
            t = tfb.lookup_transform('map', 'base_footprint', rclpy.time.Time())
        except Exception:  # noqa: BLE001
            return None
        return (t.transform.translation.x, t.transform.translation.y, _yaw(t.transform.rotation))

    try:
        assert _wait(node, lambda: truth and robot_in_map() and init_pub.get_subscription_count()
                     and goal_pub.get_subscription_count(), 40), 'localisation stack did not start'
        # Rough guess, ~15 cm and 4 degrees off, like a click in Foxglove.
        guess = PoseWithCovarianceStamped()
        guess.header.frame_id = 'map'
        guess.pose.pose.position.x, guess.pose.pose.position.y = 2.9, 1.1
        guess.pose.pose.orientation.z, guess.pose.pose.orientation.w = math.sin(0.75), math.cos(0.75)
        init_pub.publish(guess)

        def localised():
            p = robot_in_map()
            return p and math.hypot(p[0] - true_start[0], p[1] - true_start[1]) < 0.08 and \
                abs(math.atan2(math.sin(p[2] - true_start[2]), math.cos(p[2] - true_start[2]))) < 0.08
        assert _wait(node, localised, 15), f'not localised: map pose {robot_in_map()}'

        goal_xy = (0.5, -1.5)
        goal = PoseStamped()
        goal.header.frame_id = 'map'
        goal.pose.position.x, goal.pose.position.y = goal_xy
        goal.pose.orientation.w = 1.0
        goal_pub.publish(goal)
        reached = _wait(node, lambda: math.hypot(truth[-1][0] - goal_xy[0],
                                                 truth[-1][1] - goal_xy[1]) < 0.12, 90)
        assert reached, f'robot really ended at {truth[-1]}, map pose {robot_in_map()}'
    finally:
        node.destroy_node()
        rclpy.shutdown()
        print(''.join(_stop(p) for p in reversed(procs)))
