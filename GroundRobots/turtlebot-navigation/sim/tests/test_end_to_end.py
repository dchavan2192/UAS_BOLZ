"""End-to-end: fake_kobuki + the real click_to_go.py, send a goal, check it arrives.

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
