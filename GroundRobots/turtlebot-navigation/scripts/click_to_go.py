#!/usr/bin/env python3
"""
click_to_go.py - click a goal in Foxglove, the Kobuki plans a path and drives there.

Lightweight replacement for Nav2:

  Foxglove 3D panel "Publish pose"  -> /move_base_simple/goal or /goal_pose
  Foxglove 3D panel "Publish point" -> /clicked_point   (adds a waypoint)

  plan:   with a map on /map (nav_msgs/OccupancyGrid): A* around obstacles,
          inflated by the robot radius (see grid_planner.py). Without a map:
          straight-line segments, as before. Through any waypoints to the goal,
          sampled every 5 cm, published as nav_msgs/Path on /planned_path
  replan: whenever the map changes (e.g. a new object shows up) and the rest of
          the path is now blocked, it plans again from where the robot is. If
          there is no way through, it stops and keeps retrying for a while.
  follow: pure pursuit on /odom, Twist on /commands/velocity, with speed and
          acceleration limits; stops on arrival, on a new goal, on stale odom,
          and on Ctrl-C

Extra topics for display: /planned_goal (PoseStamped), /robot_trail (Path of where
the robot actually drove), /planner_costmap (OccupancyGrid: the map as the planner
sees it, inflated). Send anything on /cancel_goal (std_msgs/Empty) to stop.

The map can come from anything that publishes an OccupancyGrid: the simulator
(sim/fake_kobuki.py) today, a lidar map (slam_toolbox / map_server) later. If the
map's frame isn't the odometry frame, a TF between them is needed.

Run (no colcon build needed):
  source /opt/ros/jazzy/setup.bash
  python3 click_to_go.py
  python3 click_to_go.py --ros-args -p max_linear:=0.15     # slower

Later, with Marvelmind running, point it at the fused odometry instead:
  python3 click_to_go.py --ros-args -p odom_topic:=/marvelmind_odom
"""

import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from grid_planner import (GridMap, PlanError, plan_route, path_clearance,  # noqa: E402
                          first_blocked_index)

# ---------------------------------------------------------------------------
# Pure geometry / control (no ROS imports, so it can be unit-tested anywhere)
# ---------------------------------------------------------------------------


def wrap_angle(a):
    return math.atan2(math.sin(a), math.cos(a))


def yaw_from_quat(x, y, z, w):
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def plan_polyline(start, waypoints, spacing=0.05):
    """Straight-line path start -> waypoints[0] -> ... -> waypoints[-1].

    start and waypoints are (x, y). Returns a list of (x, y) sampled every
    `spacing` metres, always including the exact end points.
    """
    pts = [tuple(start)]
    prev = tuple(start)
    for wp in waypoints:
        wp = tuple(wp)
        seg = math.hypot(wp[0] - prev[0], wp[1] - prev[1])
        n = max(1, int(math.ceil(seg / spacing)))
        for i in range(1, n + 1):
            t = i / n
            pts.append((prev[0] + t * (wp[0] - prev[0]), prev[1] + t * (wp[1] - prev[1])))
        prev = wp
    return pts


class PurePursuit:
    """Pure-pursuit path follower for a differential-drive robot."""

    def __init__(self, lookahead=0.30, max_linear=0.20, max_angular=0.8,
                 goal_tolerance=0.08, yaw_tolerance=0.10, turn_in_place_angle=0.6,
                 align_final_yaw=True):
        self.lookahead = lookahead
        self.max_linear = max_linear
        self.max_angular = max_angular
        self.goal_tolerance = goal_tolerance
        self.yaw_tolerance = yaw_tolerance
        self.turn_in_place_angle = turn_in_place_angle
        self.align_final_yaw = align_final_yaw
        self.path = []
        self.goal_yaw = None
        self.idx = 0          # index of the closest path point (only moves forward)
        self.state = 'idle'   # idle | follow | align | done

    def set_path(self, path, goal_yaw=None):
        self.path = list(path)
        self.goal_yaw = goal_yaw
        self.idx = 0
        self.state = 'follow' if len(self.path) >= 2 else 'idle'

    def cancel(self):
        self.path = []
        self.state = 'idle'

    def _advance_closest(self, x, y):
        # Search a window ahead of the last closest point so the robot can't
        # jump to a later part of the path that happens to pass nearby.
        best_i, best_d = self.idx, float('inf')
        end = min(len(self.path), self.idx + 40)
        for i in range(self.idx, end):
            d = math.hypot(self.path[i][0] - x, self.path[i][1] - y)
            if d < best_d:
                best_i, best_d = i, d
        self.idx = best_i

    def _lookahead_point(self, x, y):
        for i in range(self.idx, len(self.path)):
            px, py = self.path[i]
            if math.hypot(px - x, py - y) >= self.lookahead:
                return px, py
        return self.path[-1]

    def compute(self, x, y, yaw):
        """Returns (linear, angular) command. Updates self.state."""
        if self.state in ('idle', 'done'):
            return 0.0, 0.0

        gx, gy = self.path[-1]
        dist_goal = math.hypot(gx - x, gy - y)

        if self.state == 'follow':
            if dist_goal < self.goal_tolerance:
                if self.align_final_yaw and self.goal_yaw is not None:
                    self.state = 'align'
                else:
                    self.state = 'done'
                    return 0.0, 0.0
            else:
                self._advance_closest(x, y)
                tx, ty = self._lookahead_point(x, y)
                heading_err = wrap_angle(math.atan2(ty - y, tx - x) - yaw)

                if abs(heading_err) > self.turn_in_place_angle:
                    ang = max(-self.max_angular, min(self.max_angular, 1.5 * heading_err))
                    return 0.0, ang

                # Pure pursuit curvature: k = 2 sin(alpha) / L
                ld = max(math.hypot(tx - x, ty - y), 1e-3)
                curvature = 2.0 * math.sin(heading_err) / ld
                # Slow down near the goal and in tight turns.
                lin = min(self.max_linear, 0.6 * dist_goal + 0.03)
                lin *= max(0.3, 1.0 - abs(heading_err) / self.turn_in_place_angle)
                ang = lin * curvature
                if abs(ang) > self.max_angular:
                    scale = self.max_angular / abs(ang)
                    ang *= scale
                    lin *= scale
                return lin, ang

        if self.state == 'align':
            err = wrap_angle(self.goal_yaw - yaw)
            if abs(err) < self.yaw_tolerance:
                self.state = 'done'
                return 0.0, 0.0
            ang = max(-self.max_angular, min(self.max_angular, 1.5 * err))
            if abs(ang) < 0.25:  # Kobuki stalls on very small turn rates
                ang = math.copysign(0.25, err)
            return 0.0, ang

        return 0.0, 0.0


def apply_tf2d(tf, x, y):
    """tf = (tx, ty, yaw): rotate by yaw then translate."""
    tx, ty, yaw = tf
    c, s = math.cos(yaw), math.sin(yaw)
    return tx + c * x - s * y, ty + s * x + c * y


def invert_tf2d(tf):
    tx, ty, yaw = tf
    c, s = math.cos(yaw), math.sin(yaw)
    return -(c * tx + s * ty), -(-s * tx + c * ty), -yaw


def rate_limit(current, target, max_step):
    if target > current + max_step:
        return current + max_step
    if target < current - max_step:
        return current - max_step
    return target


# ---------------------------------------------------------------------------
# ROS 2 node
# ---------------------------------------------------------------------------


def main(args=None):
    import rclpy
    from rclpy.node import Node
    from rclpy.duration import Duration
    from rclpy.time import Time
    from geometry_msgs.msg import Twist, PoseStamped, PointStamped
    from nav_msgs.msg import Odometry, Path, OccupancyGrid
    from std_msgs.msg import Empty
    from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
    from rclpy.executors import ExternalShutdownException
    from rclpy.signals import SignalHandlerOptions
    import tf2_ros

    class ClickToGo(Node):
        def __init__(self):
            super().__init__('click_to_go')
            p = self.declare_parameter
            self.odom_topic = p('odom_topic', '/odom').value
            self.cmd_topic = p('cmd_topic', '/commands/velocity').value
            self.rate_hz = float(p('rate_hz', 20.0).value)
            self.max_accel = float(p('max_linear_accel', 0.4).value)     # m/s^2
            self.max_ang_accel = float(p('max_angular_accel', 2.0).value)  # rad/s^2
            self.odom_timeout = float(p('odom_timeout', 0.5).value)
            self.max_goal_distance = float(p('max_goal_distance', 6.0).value)
            # Map / A* settings.
            self.use_map = bool(p('use_map', True).value)
            self.map_topic = p('map_topic', '/map').value
            self.inflation_radius = float(p('inflation_radius', 0.22).value)  # robot 0.177 + margin
            self.cost_radius = float(p('cost_radius', 0.5).value)
            self.cost_weight = float(p('cost_weight', 3.0).value)
            self.unknown_is_free = bool(p('unknown_is_free', True).value)
            self.goal_snap = float(p('goal_snap_distance', 0.3).value)
            self.blocked_timeout = float(p('blocked_timeout', 15.0).value)
            self.follower = PurePursuit(
                lookahead=float(p('lookahead', 0.30).value),
                max_linear=float(p('max_linear', 0.20).value),
                max_angular=float(p('max_angular', 0.8).value),
                goal_tolerance=float(p('goal_tolerance', 0.08).value),
                yaw_tolerance=float(p('yaw_tolerance', 0.10).value),
                align_final_yaw=bool(p('align_final_yaw', True).value),
            )

            self.pose = None          # (x, y, yaw) in odom frame
            self.frame = 'odom'       # taken from the odometry header
            self.last_odom_time = None
            self.waypoints = []       # queued /clicked_point waypoints
            self.cmd_lin = 0.0
            self.cmd_ang = 0.0
            self.trail = []
            self.prev_state = 'idle'
            self.grid = None          # GridMap built from the latest /map
            self.grid_frame = None
            self.goals = []           # remaining (x, y) goals of the active route, odom frame
            self.goal_yaw = None
            self.plan_tf = None       # map -> odom used for the active plan
            self.goals_map = []       # remaining goals in the map frame
            self.goal_yaw_map = None
            self.goal_ends = []       # path index where each goal's segment ends
            self.path_map = []        # active path in the map frame (for blocked checks)
            self.path_baseline = []   # its clearance when planned
            self.blocked_since = None  # time a route became impassable

            self.tf_buffer = tf2_ros.Buffer()
            self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

            self.cmd_pub = self.create_publisher(Twist, self.cmd_topic, 10)
            self.path_pub = self.create_publisher(Path, '/planned_path', 10)
            self.goal_pub = self.create_publisher(PoseStamped, '/planned_goal', 10)
            self.trail_pub = self.create_publisher(Path, '/robot_trail', 10)
            latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                 reliability=ReliabilityPolicy.RELIABLE)
            self.costmap_pub = self.create_publisher(OccupancyGrid, '/planner_costmap', latched)
            if self.use_map:
                self.create_subscription(OccupancyGrid, self.map_topic, self.on_map, latched)

            self.create_subscription(Odometry, self.odom_topic, self.on_odom, 20)
            self.create_subscription(PoseStamped, '/move_base_simple/goal', self.on_goal, 10)
            self.create_subscription(PoseStamped, '/goal_pose', self.on_goal, 10)
            self.create_subscription(PointStamped, '/clicked_point', self.on_point, 10)
            self.create_subscription(Empty, '/cancel_goal', self.on_cancel, 10)
            self.create_timer(1.0 / self.rate_hz, self.control_loop)
            self.create_timer(0.5, self.publish_trail)
            self.create_timer(0.25, self.check_path)

            self.get_logger().info(
                f'click_to_go ready. odom={self.odom_topic} cmd={self.cmd_topic} '
                f'max_linear={self.follower.max_linear} m/s, '
                + (f'A* on {self.map_topic} once a map arrives (straight lines until then). '
                   if self.use_map else 'straight-line planning (use_map off). ')
                + 'Click a pose in Foxglove (topic /move_base_simple/goal or /goal_pose).')

        # ---------------- inputs ----------------
        def on_odom(self, msg):
            q = msg.pose.pose.orientation
            self.pose = (msg.pose.pose.position.x, msg.pose.pose.position.y,
                         yaw_from_quat(q.x, q.y, q.z, q.w))
            if msg.header.frame_id:
                self.frame = msg.header.frame_id.lstrip('/')
            self.last_odom_time = self.get_clock().now()
            if not self.trail or math.hypot(self.trail[-1][0] - self.pose[0],
                                            self.trail[-1][1] - self.pose[1]) > 0.03:
                self.trail.append(self.pose[:2])
                if len(self.trail) > 3000:
                    self.trail = self.trail[-3000:]

        def on_map(self, msg):
            info = msg.info
            q = info.origin.orientation
            first = self.grid is None
            try:
                grid = GridMap(info.width, info.height, info.resolution,
                               info.origin.position.x, info.origin.position.y, msg.data,
                               inflation_radius=self.inflation_radius,
                               cost_radius=self.cost_radius,
                               unknown_is_free=self.unknown_is_free,
                               origin_yaw=yaw_from_quat(q.x, q.y, q.z, q.w))
            except ValueError as e:
                self.get_logger().error(f'Bad map on {self.map_topic}: {e}')
                return
            self.grid = grid
            self.grid_frame = (msg.header.frame_id or self.frame).lstrip('/')
            if first:
                self.get_logger().info(
                    f'Map received: {info.width}x{info.height} cells at {info.resolution:.3f} m '
                    f'in frame "{self.grid_frame}". Planning with A* from now on.')
            cm = OccupancyGrid()
            cm.header = msg.header
            cm.info = msg.info
            cm.data = grid.inflated_grid()
            self.costmap_pub.publish(cm)
            self.check_path()

        def odom_to_map_tf(self):
            """2D transform taking odom-frame points into the map frame, or None."""
            if self.grid_frame == self.frame:
                return (0.0, 0.0, 0.0)
            try:
                t = self.tf_buffer.lookup_transform(self.grid_frame, self.frame, Time(),
                                                    timeout=Duration(seconds=0.2))
            except Exception as e:  # noqa: BLE001
                self.get_logger().error(
                    f'Map is in frame "{self.grid_frame}" but there is no TF to "{self.frame}" '
                    f'({e}). Planning without the map.', throttle_duration_sec=5.0)
                return None
            tr, rq = t.transform.translation, t.transform.rotation
            return (tr.x, tr.y, yaw_from_quat(rq.x, rq.y, rq.z, rq.w))

        def to_odom_frame(self, frame_id, x, y, yaw=None):
            """Transform a 2D point/pose into the odometry frame. None on failure."""
            frame_id = (frame_id or self.frame).lstrip('/')
            if frame_id == self.frame:
                return x, y, yaw
            try:
                t = self.tf_buffer.lookup_transform(self.frame, frame_id, Time(),
                                                    timeout=Duration(seconds=0.2))
            except Exception as e:  # noqa: BLE001
                self.get_logger().error(
                    f'Goal is in frame "{frame_id}" but no TF to "{self.frame}" ({e}). '
                    f'Set the Foxglove 3D panel Display frame to "{self.frame}".')
                return None
            tr, rq = t.transform.translation, t.transform.rotation
            tyaw = yaw_from_quat(rq.x, rq.y, rq.z, rq.w)
            ox = tr.x + math.cos(tyaw) * x - math.sin(tyaw) * y
            oy = tr.y + math.sin(tyaw) * x + math.cos(tyaw) * y
            return ox, oy, (None if yaw is None else wrap_angle(yaw + tyaw))

        def check_reachable(self, x, y):
            if self.pose is None:
                self.get_logger().warn(f'No odometry on {self.odom_topic} yet - is the Kobuki driver running?')
                return False
            d = math.hypot(x - self.pose[0], y - self.pose[1])
            if d > self.max_goal_distance:
                self.get_logger().error(
                    f'Goal is {d:.1f} m away (> max_goal_distance {self.max_goal_distance} m). Ignored.')
                return False
            return True

        def on_goal(self, msg):
            q = msg.pose.orientation
            yaw = yaw_from_quat(q.x, q.y, q.z, q.w)
            res = self.to_odom_frame(msg.header.frame_id, msg.pose.position.x,
                                     msg.pose.position.y, yaw)
            if res is None:
                return
            gx, gy, gyaw = res
            if not self.check_reachable(gx, gy):
                return
            wps = self.waypoints + [(gx, gy)]
            self.waypoints = []
            self.start_path(wps, gyaw)

        def on_point(self, msg):
            res = self.to_odom_frame(msg.header.frame_id, msg.point.x, msg.point.y)
            if res is None:
                return
            px, py, _ = res
            if not self.check_reachable(px, py):
                return
            self.waypoints.append((px, py))
            self.get_logger().info(
                f'Waypoint {len(self.waypoints)} queued at ({px:.2f}, {py:.2f}). '
                'Publish a pose to set the final goal and go.')
            # Preview the queued route without moving.
            try:
                preview, _, _, _, _ = self.plan(self.waypoints)
            except PlanError as e:
                self.get_logger().warn(f'Can\'t plan to that waypoint yet: {e}')
                return
            self.publish_path(preview)

        def on_cancel(self, _msg):
            self.follower.cancel()
            self.waypoints = []
            self.clear_route()
            self.get_logger().info('Goal cancelled, stopping.')
            self.hard_stop()

        # ---------------- planning ----------------
        def plan(self, goals):
            """Plans from the robot through goals (odom frame).

            Returns (path_odom, ends, path_map, baseline, tf). Uses A* when there is
            a map, straight lines otherwise (then path_map is empty and tf None).
            Raises PlanError if A* finds no way."""
            start = self.pose[:2]
            tf = self.odom_to_map_tf() if self.grid is not None else None
            if tf is None:
                path = plan_polyline(start, goals)
                ends, n = [], 0
                for a, b in zip([start] + goals[:-1], goals):
                    n += max(1, int(math.ceil(math.hypot(b[0] - a[0], b[1] - a[1]) / 0.05)))
                    ends.append(n)
                return path, ends, [], [], None
            m_start = apply_tf2d(tf, *start)
            m_goals = [apply_tf2d(tf, *g) for g in goals]
            path_map, ends = plan_route(self.grid, m_start, m_goals, spacing=0.05,
                                        cost_weight=self.cost_weight,
                                        snap_distance=self.goal_snap)
            inv = invert_tf2d(tf)
            path = [apply_tf2d(inv, *pt) for pt in path_map]
            return path, ends, path_map, path_clearance(self.grid, path_map), tf

        def clear_route(self):
            self.goals, self.goal_ends = [], []
            self.path_map, self.path_baseline = [], []
            self.plan_tf, self.goals_map, self.goal_yaw_map = None, [], None
            self.blocked_since = None

        def follow(self, goals, goal_yaw):
            """Plans and starts following. Returns the path, or raises PlanError."""
            path, ends, path_map, baseline, tf = self.plan(goals)
            self.goals, self.goal_yaw, self.goal_ends = list(goals), goal_yaw, ends
            self.path_map, self.path_baseline = path_map, baseline
            # Keep the route in the map frame too, so it can follow localisation
            # corrections (see sync_to_map).
            self.plan_tf = tf
            self.goals_map = [apply_tf2d(tf, *g) for g in goals] if tf else []
            self.goal_yaw_map = (wrap_angle(goal_yaw + tf[2])
                                 if tf and goal_yaw is not None else None)
            self.blocked_since = None
            self.follower.set_path(path, goal_yaw)
            if path_map:
                self.publish_path(path_map, self.grid_frame)
            else:
                self.publish_path(path)
            return path

        def sync_to_map(self):
            """When a localiser (lidar SLAM, ...) corrects map -> odom, the route,
            which is fixed in the map, moves in the odom frame the follower drives
            in. Re-express the path and goals in odom so the robot ends up at the
            right place in the room, not where odometry alone thinks it is."""
            if not self.path_map or self.plan_tf is None or self.grid_frame == self.frame:
                return
            try:
                t = self.tf_buffer.lookup_transform(self.grid_frame, self.frame, Time())
            except Exception:  # noqa: BLE001
                return
            tr, rq = t.transform.translation, t.transform.rotation
            tf = (tr.x, tr.y, yaw_from_quat(rq.x, rq.y, rq.z, rq.w))
            old = self.plan_tf
            if (math.hypot(tf[0] - old[0], tf[1] - old[1]) < 0.01 and
                    abs(wrap_angle(tf[2] - old[2])) < 0.005):
                return
            inv = invert_tf2d(tf)
            f = self.follower
            f.path = [apply_tf2d(inv, *p) for p in self.path_map]
            self.goals = [apply_tf2d(inv, *g) for g in self.goals_map]
            if self.goal_yaw_map is not None:
                self.goal_yaw = wrap_angle(self.goal_yaw_map - tf[2])
                f.goal_yaw = self.goal_yaw
            self.plan_tf = tf

        def check_path(self):
            """Replans if the map changed and the rest of the path is now blocked,
            and retries a route that had no way through."""
            if self.grid is None or not self.goals or self.pose is None:
                return
            self.sync_to_map()
            f = self.follower
            if self.blocked_since is None:
                if f.state != 'follow' or not self.path_map:
                    return
                # Drop waypoints the robot has already passed.
                while len(self.goal_ends) > 1 and f.idx >= self.goal_ends[0]:
                    self.goals.pop(0)
                    self.goal_ends.pop(0)
                    if self.goals_map:
                        self.goals_map.pop(0)
                i = first_blocked_index(self.grid, self.path_map, f.idx, self.path_baseline)
                if i is None:
                    return
                bx, by = self.path_map[i]
                self.get_logger().warn(
                    f'Path is blocked near ({bx:.2f}, {by:.2f}), replanning.')
            try:
                path = self.follow(self.goals, self.goal_yaw)
            except PlanError as e:
                now = self.get_clock().now()
                if self.blocked_since is None:
                    self.blocked_since = now
                    f.cancel()
                    self.hard_stop()
                    self.publish_path([])
                    self.get_logger().error(
                        f'{e}. Stopped; will keep retrying for {self.blocked_timeout:.0f} s.')
                elif (now - self.blocked_since).nanoseconds * 1e-9 > self.blocked_timeout:
                    self.get_logger().error('Still no way through, giving up on this goal.')
                    self.clear_route()
                return
            length = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(path, path[1:]))
            self.get_logger().info(f'Replanned: path {length:.2f} m.')

        def start_path(self, waypoints, goal_yaw):
            # A new goal always interrupts the old one: brake first.
            self.hard_stop()
            self.follower.cancel()
            self.clear_route()
            try:
                path = self.follow(waypoints, goal_yaw)
            except PlanError as e:
                self.get_logger().error(f'Can\'t plan a path: {e}. Goal ignored.')
                self.publish_path([])
                return
            # Show and log the goal in the map frame when there is one, else odom.
            if self.goals_map:
                (gx, gy), gframe = self.goals_map[-1], self.grid_frame
                gyaw = self.goal_yaw_map if self.goal_yaw_map is not None else 0.0
            else:
                (gx, gy), gframe = waypoints[-1], self.frame
                gyaw = goal_yaw if goal_yaw is not None else 0.0
            goal = PoseStamped()
            goal.header.frame_id = gframe
            goal.header.stamp = self.get_clock().now().to_msg()
            goal.pose.position.x, goal.pose.position.y = gx, gy
            goal.pose.orientation.z = math.sin(gyaw / 2.0)
            goal.pose.orientation.w = math.cos(gyaw / 2.0)
            self.goal_pub.publish(goal)
            length = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(path, path[1:]))
            self.get_logger().info(
                f'New goal ({gx:.2f}, {gy:.2f}, {math.degrees(gyaw):.0f} deg in {gframe}) via '
                f'{len(waypoints) - 1} waypoint(s), '
                f'{"A*" if self.path_map else "straight-line"} path {length:.2f} m.')

        def make_path_msg(self, pts, frame=None):
            msg = Path()
            msg.header.frame_id = frame or self.frame
            msg.header.stamp = self.get_clock().now().to_msg()
            for x, y in pts:
                ps = PoseStamped()
                ps.header = msg.header
                ps.pose.position.x, ps.pose.position.y = float(x), float(y)
                ps.pose.orientation.w = 1.0
                msg.poses.append(ps)
            return msg

        def publish_path(self, pts, frame=None):
            self.path_pub.publish(self.make_path_msg(pts, frame))

        def publish_trail(self):
            if self.trail:
                self.trail_pub.publish(self.make_path_msg(self.trail))

        # ---------------- control ----------------
        def hard_stop(self):
            self.cmd_lin = self.cmd_ang = 0.0
            self.cmd_pub.publish(Twist())

        def control_loop(self):
            f = self.follower
            if f.state in ('idle', 'done'):
                if self.prev_state not in ('idle', 'done'):
                    self.hard_stop()
                    if f.state == 'done':
                        self.get_logger().info('Goal reached.')
                        self.clear_route()
                self.prev_state = f.state
                return
            self.prev_state = f.state

            now = self.get_clock().now()
            if (self.pose is None or self.last_odom_time is None or
                    (now - self.last_odom_time).nanoseconds * 1e-9 > self.odom_timeout):
                self.get_logger().warn('Odometry is stale, holding still.', throttle_duration_sec=2.0)
                self.hard_stop()
                return

            lin, ang = f.compute(*self.pose)
            dt = 1.0 / self.rate_hz
            # Ramp up gently, but always allow braking to zero immediately.
            if lin == 0.0 and ang == 0.0:
                self.cmd_lin = self.cmd_ang = 0.0
            else:
                self.cmd_lin = rate_limit(self.cmd_lin, lin, self.max_accel * dt)
                self.cmd_ang = rate_limit(self.cmd_ang, ang, self.max_ang_accel * dt)
            cmd = Twist()
            cmd.linear.x = float(self.cmd_lin)
            cmd.angular.z = float(self.cmd_ang)
            self.cmd_pub.publish(cmd)

    # Handle Ctrl-C ourselves so the context is still alive to send a stop command.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = ClickToGo()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # Make sure the robot is not left driving.
        try:
            for _ in range(3):
                node.cmd_pub.publish(Twist())
        except Exception:  # noqa: BLE001
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main(sys.argv)
