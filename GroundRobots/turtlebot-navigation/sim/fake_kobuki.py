#!/usr/bin/env python3
"""
fake_kobuki.py - a stand-in for kobuki_node so navigation code can be developed
without the robot.

Same interface as the real driver:

  in:   /commands/velocity   geometry_msgs/Twist
  out:  /odom                nav_msgs/Odometry   (frame odom, child base_footprint)
        /tf                  odom -> base_footprint

It integrates unicycle kinematics at 50 Hz, clamps commands to the Kobuki's
limits, and stops if no command arrives for cmd_timeout seconds (like the real
base). Optional extras, all off by default:

  - accel limits (max_linear_accel, max_angular_accel)
  - odometry noise (noise_linear, noise_angular): the published /odom drifts
    away from the true pose, like real wheel odometry. The true pose is
    published on /sim/ground_truth so you can compare.
  - a world file with obstacles (world:=path/to/world.yaml). Obstacles are
    drawn on /sim/obstacles, the robot stops on contact (like the bumper),
    and with enable_scan:=true a fake 2D lidar is published on /scan.

It also publishes the obstacles as a map on /map (nav_msgs/OccupancyGrid,
latched), the same message a lidar map will provide later, so planners can
be built against it now. The map covers at least 12 x 12 m around the start.

Start pose: start_x, start_y, start_yaw put the robot somewhere else in the world
(odom still starts at 0, like the real driver). Use with world_frame:=map and a
localiser (run.sh --localize) to test "put the robot down anywhere".

Foreign objects (stand-in for the overhead camera spotting something new):
  /sim/add_obstacle     geometry_msgs/PointStamped  drops a circular obstacle
                        (radius added_obstacle_radius) there; /map, /scan and the
                        bumper all see it straight away
  /sim/clear_obstacles  std_msgs/Empty  removes the added ones

Run (inside the sim container, or anywhere with ROS 2 Jazzy):
  python3 fake_kobuki.py
  python3 fake_kobuki.py --ros-args -p world:=worlds/example.yaml -p enable_scan:=true
"""

import math
import random
import sys

# ---------------------------------------------------------------------------
# Pure kinematics / geometry (no ROS imports, so it can be unit-tested anywhere)
# ---------------------------------------------------------------------------

# Kobuki base limits (from the Kobuki user guide / kobuki_node defaults).
KOBUKI_MAX_LINEAR = 0.7          # m/s
KOBUKI_MAX_ANGULAR = math.pi     # rad/s (180 deg/s)
KOBUKI_RADIUS = 0.177            # m, footprint radius


def wrap_angle(a):
    return math.atan2(math.sin(a), math.cos(a))


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


def rate_limit(current, target, max_step):
    if max_step is None or max_step <= 0:
        return target
    return clamp(target, current - max_step, current + max_step)


def unicycle_step(x, y, yaw, v, w, dt):
    """Exact integration of a unicycle for constant (v, w) over dt."""
    if abs(w) < 1e-9:
        return x + v * math.cos(yaw) * dt, y + v * math.sin(yaw) * dt, yaw
    new_yaw = yaw + w * dt
    r = v / w
    return (x + r * (math.sin(new_yaw) - math.sin(yaw)),
            y - r * (math.cos(new_yaw) - math.cos(yaw)),
            wrap_angle(new_yaw))


def quat_from_yaw(yaw):
    """Returns (x, y, z, w)."""
    return 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)


# ----- obstacles (hook for A* / lidar work) -----
# An obstacle is a dict: {'type': 'circle', 'x', 'y', 'r'}
#                    or  {'type': 'box', 'x', 'y', 'w', 'h'}   (axis-aligned, centre + size)


def collides(x, y, radius, obstacles):
    for o in obstacles:
        if o['type'] == 'circle':
            if math.hypot(x - o['x'], y - o['y']) < radius + o['r']:
                return True
        elif o['type'] == 'box':
            dx = max(abs(x - o['x']) - o['w'] / 2.0, 0.0)
            dy = max(abs(y - o['y']) - o['h'] / 2.0, 0.0)
            if math.hypot(dx, dy) < radius:
                return True
    return False


def ray_distance(ox, oy, angle, obstacles, max_range):
    """Distance from (ox, oy) along `angle` to the nearest obstacle, or inf."""
    dx, dy = math.cos(angle), math.sin(angle)
    best = math.inf
    for o in obstacles:
        if o['type'] == 'circle':
            fx, fy = ox - o['x'], oy - o['y']
            b = fx * dx + fy * dy
            c = fx * fx + fy * fy - o['r'] ** 2
            disc = b * b - c
            if disc >= 0:
                s = math.sqrt(disc)
                for t in (-b - s, -b + s):
                    if t >= 0:
                        best = min(best, t)
                        break
        elif o['type'] == 'box':
            # Slab method.
            tmin, tmax = -math.inf, math.inf
            hit = True
            for p, d, lo, hi in ((ox, dx, o['x'] - o['w'] / 2, o['x'] + o['w'] / 2),
                                 (oy, dy, o['y'] - o['h'] / 2, o['y'] + o['h'] / 2)):
                if abs(d) < 1e-12:
                    if p < lo or p > hi:
                        hit = False
                        break
                else:
                    t1, t2 = (lo - p) / d, (hi - p) / d
                    tmin, tmax = max(tmin, min(t1, t2)), min(tmax, max(t1, t2))
            if hit and tmax >= max(tmin, 0.0):
                best = min(best, max(tmin, 0.0))
    return best if best <= max_range else math.inf


def map_bounds(obstacles, margin=1.0, half_size=6.0):
    """(xmin, ymin, xmax, ymax) of a map covering a +-half_size square around the
    start (click_to_go's max_goal_distance is 6 m) and all obstacles plus a margin."""
    xs, ys = [-half_size, half_size], [-half_size, half_size]
    for o in obstacles:
        hw = o['r'] if o['type'] == 'circle' else o['w'] / 2.0
        hh = o['r'] if o['type'] == 'circle' else o['h'] / 2.0
        xs += [o['x'] - hw, o['x'] + hw]
        ys += [o['y'] - hh, o['y'] + hh]
    return min(xs) - margin, min(ys) - margin, max(xs) + margin, max(ys) + margin


def rasterize(obstacles, bounds, resolution):
    """Occupancy grid of the obstacles: (width, height, data) in
    nav_msgs/OccupancyGrid layout (row-major from the (xmin, ymin) corner,
    100 = occupied, 0 = free). A cell is occupied if an obstacle comes within
    half a cell of its centre, so thin walls never fall between cells."""
    xmin, ymin, xmax, ymax = bounds
    width = int(math.ceil((xmax - xmin) / resolution))
    height = int(math.ceil((ymax - ymin) / resolution))
    data = [0] * (width * height)
    half = resolution / 2.0
    for o in obstacles:
        # Only visit cells under the obstacle's bounding box.
        hw = (o['r'] if o['type'] == 'circle' else o['w'] / 2.0) + resolution
        hh = (o['r'] if o['type'] == 'circle' else o['h'] / 2.0) + resolution
        c0 = max(0, int((o['x'] - hw - xmin) / resolution))
        c1 = min(width - 1, int((o['x'] + hw - xmin) / resolution))
        r0 = max(0, int((o['y'] - hh - ymin) / resolution))
        r1 = min(height - 1, int((o['y'] + hh - ymin) / resolution))
        for row in range(r0, r1 + 1):
            cy = ymin + (row + 0.5) * resolution
            for col in range(c0, c1 + 1):
                cx = xmin + (col + 0.5) * resolution
                if collides(cx, cy, half, [o]):
                    data[row * width + col] = 100
    return width, height, data


def load_world(path):
    """Loads obstacles from a YAML world file (see worlds/example.yaml)."""
    if not path:
        return []
    import yaml
    with open(path) as f:
        data = yaml.safe_load(f) or {}
    obstacles = []
    for o in data.get('obstacles', []) or []:
        t = o.get('type', 'circle')
        if t == 'circle':
            obstacles.append({'type': 'circle', 'x': float(o['x']), 'y': float(o['y']),
                              'r': float(o['r'])})
        elif t == 'box':
            obstacles.append({'type': 'box', 'x': float(o['x']), 'y': float(o['y']),
                              'w': float(o['w']), 'h': float(o['h'])})
        else:
            raise ValueError(f'Unknown obstacle type {t!r} in {path}')
    return obstacles


class SimBase:
    """Simulated Kobuki state: true pose, noisy odometry pose, current velocity."""

    def __init__(self, max_linear=KOBUKI_MAX_LINEAR, max_angular=KOBUKI_MAX_ANGULAR,
                 max_linear_accel=0.0, max_angular_accel=0.0, cmd_timeout=0.6,
                 noise_linear=0.0, noise_angular=0.0, radius=KOBUKI_RADIUS,
                 obstacles=None, rng=None, start_pose=(0.0, 0.0, 0.0)):
        self.max_linear = max_linear
        self.max_angular = max_angular
        self.max_linear_accel = max_linear_accel
        self.max_angular_accel = max_angular_accel
        self.cmd_timeout = cmd_timeout
        self.noise_linear = noise_linear      # fractional std dev on measured v
        self.noise_angular = noise_angular    # fractional std dev on measured w
        self.radius = radius
        self.obstacles = obstacles or []
        self.rng = rng or random.Random()
        # The robot starts at start_pose in the world (default: the origin facing +x).
        # Odom always starts at (0, 0, 0) wherever that is, like the real driver, so
        # world coordinates == odom coordinates only for the default start and until
        # noise makes odom drift.
        self.true_pose = tuple(float(v) for v in start_pose)
        self.odom_pose = (0.0, 0.0, 0.0)
        self.v = 0.0
        self.w = 0.0
        self.odom_v = 0.0
        self.odom_w = 0.0
        self.cmd = (0.0, 0.0)
        self.cmd_age = math.inf
        self.bumped = False

    def set_cmd(self, v, w):
        self.cmd = (clamp(v, -self.max_linear, self.max_linear),
                    clamp(w, -self.max_angular, self.max_angular))
        self.cmd_age = 0.0

    def step(self, dt):
        self.cmd_age += dt
        tv, tw = self.cmd if self.cmd_age <= self.cmd_timeout else (0.0, 0.0)
        self.v = rate_limit(self.v, tv, self.max_linear_accel * dt)
        self.w = rate_limit(self.w, tw, self.max_angular_accel * dt)

        x, y, yaw = self.true_pose
        nx, ny, nyaw = unicycle_step(x, y, yaw, self.v, self.w, dt)
        if self.obstacles and collides(nx, ny, self.radius, self.obstacles):
            # Like the bumper: stop translating, still allow turning on the spot.
            nx, ny = x, y
            self.v = 0.0
            self.bumped = True
        else:
            self.bumped = False
        self.true_pose = (nx, ny, nyaw)

        # Odometry sees the actual motion, corrupted by noise. Position in the odom
        # frame is relative to where the robot started, as on the real driver.
        mv = self.v * (1.0 + self.rng.gauss(0.0, self.noise_linear)) if self.noise_linear else self.v
        mw = self.w * (1.0 + self.rng.gauss(0.0, self.noise_angular)) if self.noise_angular else self.w
        self.odom_v, self.odom_w = mv, mw
        self.odom_pose = unicycle_step(*self.odom_pose, mv, mw, dt)


# ---------------------------------------------------------------------------
# ROS 2 node
# ---------------------------------------------------------------------------


def main(args=None):
    import rclpy
    from rclpy.node import Node
    from rclpy.executors import ExternalShutdownException
    from geometry_msgs.msg import Twist, TransformStamped, PoseStamped, PointStamped
    from nav_msgs.msg import Odometry, OccupancyGrid
    from std_msgs.msg import Empty
    from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
    from sensor_msgs.msg import LaserScan
    from visualization_msgs.msg import Marker, MarkerArray
    import tf2_ros

    class FakeKobuki(Node):
        def __init__(self):
            super().__init__('fake_kobuki')
            p = self.declare_parameter
            self.odom_frame = p('odom_frame', 'odom').value
            self.base_frame = p('base_frame', 'base_footprint').value
            self.rate_hz = float(p('rate_hz', 50.0).value)
            self.publish_tf = bool(p('publish_tf', True).value)
            world = p('world', '').value
            self.enable_scan = bool(p('enable_scan', False).value)
            self.scan_rate = float(p('scan_rate', 10.0).value)
            self.scan_samples = int(p('scan_samples', 360).value)
            self.scan_range_max = float(p('scan_range_max', 12.0).value)
            self.scan_noise = float(p('scan_noise', 0.0).value)   # m std dev
            self.publish_map = bool(p('publish_map', True).value)
            # Frame of the world: obstacles, ground truth and the sim's /map. Defaults to
            # odom (world == odom when the robot starts at the origin). With SLAM /
            # localisation running, set it to "map" so the true world is drawn where
            # the localiser should put it.
            self.world_frame = p('world_frame', self.odom_frame).value
            self.map_frame = p('map_frame', self.world_frame).value
            start = (float(p('start_x', 0.0).value), float(p('start_y', 0.0).value),
                     float(p('start_yaw', 0.0).value))
            self.map_resolution = float(p('map_resolution', 0.05).value)
            self.map_margin = float(p('map_margin', 1.0).value)
            self.added_radius = float(p('added_obstacle_radius', 0.15).value)

            obstacles = load_world(world)
            seed = int(p('seed', 0).value)
            self.sim = SimBase(
                max_linear=float(p('max_linear', KOBUKI_MAX_LINEAR).value),
                max_angular=float(p('max_angular', KOBUKI_MAX_ANGULAR).value),
                max_linear_accel=float(p('max_linear_accel', 0.0).value),
                max_angular_accel=float(p('max_angular_accel', 0.0).value),
                cmd_timeout=float(p('cmd_timeout', 0.6).value),
                noise_linear=float(p('noise_linear', 0.0).value),
                noise_angular=float(p('noise_angular', 0.0).value),
                obstacles=obstacles,
                rng=random.Random(seed) if seed else None,
                start_pose=start,
            )
            self.rng = random.Random(seed + 1) if seed else random.Random()
            self.was_bumped = False
            self.world_obstacles = list(obstacles)
            self.added = []
            self.map_bounds = map_bounds(obstacles, self.map_margin)

            self.odom_pub = self.create_publisher(Odometry, 'odom', 10)
            self.truth_pub = self.create_publisher(PoseStamped, '/sim/ground_truth', 10)
            self.marker_pub = self.create_publisher(Marker, '/sim/robot', 10)
            self.obstacle_pub = self.create_publisher(MarkerArray, '/sim/obstacles', 10)
            self.scan_pub = self.create_publisher(LaserScan, 'scan', 10) if self.enable_scan else None
            self.tf_pub = tf2_ros.TransformBroadcaster(self) if self.publish_tf else None
            self.create_subscription(Twist, 'commands/velocity', self.on_cmd, 10)
            self.create_subscription(PointStamped, '/sim/add_obstacle', self.on_add_obstacle, 10)
            self.create_subscription(Empty, '/sim/clear_obstacles', self.on_clear_obstacles, 10)
            latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                 reliability=ReliabilityPolicy.RELIABLE)
            self.map_pub = self.create_publisher(OccupancyGrid, '/map', latched) if self.publish_map else None

            self.create_timer(1.0 / self.rate_hz, self.tick)
            self.create_timer(1.0, self.publish_markers)
            if self.enable_scan:
                self.create_timer(1.0 / self.scan_rate, self.publish_scan)
            self.send_map()

            self.get_logger().info(
                f'fake_kobuki ready: {self.odom_frame} -> {self.base_frame} at {self.rate_hz:.0f} Hz, '
                f'{len(obstacles)} obstacle(s), scan={"on" if self.enable_scan else "off"}. '
                'Listening on /commands/velocity.')

        def on_cmd(self, msg):
            self.sim.set_cmd(msg.linear.x, msg.angular.z)

        def send_map(self):
            if not self.map_pub:
                return
            xmin, ymin, _, _ = self.map_bounds
            w, h, data = rasterize(self.sim.obstacles, self.map_bounds, self.map_resolution)
            m = OccupancyGrid()
            m.header.stamp = self.get_clock().now().to_msg()
            m.header.frame_id = self.map_frame
            m.info.map_load_time = m.header.stamp
            m.info.resolution = self.map_resolution
            m.info.width, m.info.height = w, h
            m.info.origin.position.x, m.info.origin.position.y = xmin, ymin
            m.info.origin.orientation.w = 1.0
            m.data = data
            self.map_pub.publish(m)

        def on_add_obstacle(self, msg):
            if msg.header.frame_id and msg.header.frame_id.lstrip('/') not in (self.world_frame, self.map_frame):
                self.get_logger().warn(
                    f'/sim/add_obstacle point is in frame "{msg.header.frame_id}"; '
                    f'treating it as "{self.world_frame}".')
            o = {'type': 'circle', 'x': msg.point.x, 'y': msg.point.y, 'r': self.added_radius}
            tx, ty, _ = self.sim.true_pose
            if collides(tx, ty, self.sim.radius, [o]):
                self.get_logger().warn('Not adding an obstacle on top of the robot.')
                return
            self.added.append(o)
            self.sim.obstacles = self.world_obstacles + self.added
            self.get_logger().info(
                f'Added obstacle at ({o["x"]:.2f}, {o["y"]:.2f}), r={o["r"]:.2f} m '
                f'({len(self.added)} added so far).')
            self.send_map()
            self.publish_markers()

        def on_clear_obstacles(self, _msg):
            n = len(self.added)
            self.added = []
            self.sim.obstacles = list(self.world_obstacles)
            self.get_logger().info(f'Removed {n} added obstacle(s).')
            self.send_map()
            self.publish_markers(clear=True)

        def tick(self):
            self.sim.step(1.0 / self.rate_hz)
            if self.sim.bumped and not self.was_bumped:
                self.get_logger().warn('Bumped into an obstacle, stopping.')
            self.was_bumped = self.sim.bumped

            now = self.get_clock().now().to_msg()
            x, y, yaw = self.sim.odom_pose
            qx, qy, qz, qw = quat_from_yaw(yaw)

            odom = Odometry()
            odom.header.stamp = now
            odom.header.frame_id = self.odom_frame
            odom.child_frame_id = self.base_frame
            odom.pose.pose.position.x = x
            odom.pose.pose.position.y = y
            odom.pose.pose.orientation.x = qx
            odom.pose.pose.orientation.y = qy
            odom.pose.pose.orientation.z = qz
            odom.pose.pose.orientation.w = qw
            odom.twist.twist.linear.x = self.sim.odom_v
            odom.twist.twist.angular.z = self.sim.odom_w
            # Same diagonal covariances the real kobuki_node uses.
            odom.pose.covariance[0] = 0.1
            odom.pose.covariance[7] = 0.1
            odom.pose.covariance[35] = 0.2
            odom.pose.covariance[14] = odom.pose.covariance[21] = odom.pose.covariance[28] = 1e10
            self.odom_pub.publish(odom)

            if self.tf_pub:
                t = TransformStamped()
                t.header.stamp = now
                t.header.frame_id = self.odom_frame
                t.child_frame_id = self.base_frame
                t.transform.translation.x = x
                t.transform.translation.y = y
                t.transform.rotation.x = qx
                t.transform.rotation.y = qy
                t.transform.rotation.z = qz
                t.transform.rotation.w = qw
                self.tf_pub.sendTransform(t)

            # Ground truth: where the robot really is (identical to /odom when noise is off).
            tx, ty, tyaw = self.sim.true_pose
            gt = PoseStamped()
            gt.header.stamp = now
            gt.header.frame_id = self.world_frame
            gt.pose.position.x, gt.pose.position.y = tx, ty
            _, _, gt.pose.orientation.z, gt.pose.orientation.w = quat_from_yaw(tyaw)
            self.truth_pub.publish(gt)

        def publish_markers(self, clear=False):
            m = Marker()
            m.header.frame_id = self.base_frame
            m.ns, m.id, m.type, m.action = 'robot', 0, Marker.CYLINDER, Marker.ADD
            m.frame_locked = True
            m.pose.position.z = 0.05
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = 2 * KOBUKI_RADIUS
            m.scale.z = 0.1
            m.color.r, m.color.g, m.color.b, m.color.a = 0.2, 0.2, 0.2, 0.8
            self.marker_pub.publish(m)

            arr = MarkerArray()
            if clear:
                d = Marker()
                d.header.frame_id = self.world_frame
                d.action = Marker.DELETEALL
                arr.markers.append(d)
            n_world = len(self.world_obstacles)
            for i, o in enumerate(self.sim.obstacles):
                om = Marker()
                om.header.frame_id = self.world_frame
                om.ns, om.id, om.action = 'obstacles', i, Marker.ADD
                om.pose.position.x, om.pose.position.y, om.pose.position.z = o['x'], o['y'], 0.15
                om.pose.orientation.w = 1.0
                if o['type'] == 'circle':
                    om.type = Marker.CYLINDER
                    om.scale.x = om.scale.y = 2 * o['r']
                else:
                    om.type = Marker.CUBE
                    om.scale.x, om.scale.y = o['w'], o['h']
                om.scale.z = 0.3
                if i < n_world:
                    om.color.r, om.color.g, om.color.b, om.color.a = 0.9, 0.3, 0.2, 0.9
                else:   # added mid-run: yellow
                    om.color.r, om.color.g, om.color.b, om.color.a = 1.0, 0.85, 0.1, 0.9
                arr.markers.append(om)
            if arr.markers:
                self.obstacle_pub.publish(arr)

        def publish_scan(self):
            # The scan is taken from the true pose (the world doesn't drift) but is
            # published in base_footprint, so it lines up with /odom only as well as
            # odometry does - like a real lidar.
            x, y, yaw = self.sim.true_pose
            n = self.scan_samples
            scan = LaserScan()
            scan.header.stamp = self.get_clock().now().to_msg()
            scan.header.frame_id = self.base_frame
            scan.angle_min = -math.pi
            scan.angle_increment = 2 * math.pi / n
            scan.angle_max = scan.angle_min + scan.angle_increment * (n - 1)
            scan.scan_time = 1.0 / self.scan_rate
            scan.range_min = 0.05
            scan.range_max = self.scan_range_max
            ranges = []
            for i in range(n):
                a = scan.angle_min + i * scan.angle_increment
                d = ray_distance(x, y, yaw + a, self.sim.obstacles, self.scan_range_max)
                if math.isfinite(d) and self.scan_noise > 0:
                    d = max(scan.range_min, d + self.rng.gauss(0.0, self.scan_noise))
                ranges.append(float(d))
            scan.ranges = ranges
            self.scan_pub.publish(scan)

    rclpy.init(args=args)
    node = FakeKobuki()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main(sys.argv)
