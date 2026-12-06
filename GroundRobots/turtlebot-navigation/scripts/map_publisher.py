#!/usr/bin/env python3
"""
map_publisher.py - publish a hand-made map of the room on /map, so click_to_go.py
plans around walls and furniture on the real robot (before there's a lidar).

The map comes from the same world file the simulator uses (sim/worlds/lab.yaml):
circles and boxes in metres. It is published latched on /map as a
nav_msgs/OccupancyGrid in the odom frame, exactly like the simulator does.

Because the robot has no localisation yet (wheel odometry only), odom (0, 0)
is wherever the robot was when the Kobuki driver started. So place the robot
at the world file's start pose (for lab.yaml: 0.5 m from the west wall,
centred, facing along the long wall) BEFORE starting the driver. Odometry
drift will slowly shift the map relative to the robot; restart the driver at
the start pose to reset it.

Extra obstacles (stand-in for the overhead camera until it exists):
  /add_obstacle     geometry_msgs/PointStamped  adds a circle (radius
                    added_obstacle_radius) to the map; click_to_go replans
  /clear_obstacles  std_msgs/Empty              removes the added ones

Run:
  source /opt/ros/jazzy/setup.bash
  python3 map_publisher.py                                  # lab.yaml
  python3 map_publisher.py --ros-args -p world:=/path/to/other.yaml
"""

import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'sim'))
from fake_kobuki import load_world, map_bounds, rasterize  # noqa: E402

DEFAULT_WORLD = os.path.join(HERE, '..', 'sim', 'worlds', 'lab.yaml')


def main(args=None):
    import rclpy
    from rclpy.node import Node
    from rclpy.executors import ExternalShutdownException
    from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
    from geometry_msgs.msg import PointStamped
    from nav_msgs.msg import OccupancyGrid
    from std_msgs.msg import Empty
    from visualization_msgs.msg import Marker, MarkerArray

    class MapPublisher(Node):
        def __init__(self):
            super().__init__('map_publisher')
            p = self.declare_parameter
            self.world_path = os.path.abspath(p('world', DEFAULT_WORLD).value)
            self.frame = p('frame', 'odom').value
            self.resolution = float(p('resolution', 0.05).value)
            self.margin = float(p('margin', 1.0).value)
            self.added_radius = float(p('added_obstacle_radius', 0.15).value)

            self.world = load_world(self.world_path)
            self.added = []
            self.bounds = map_bounds(self.world, self.margin)

            latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                 reliability=ReliabilityPolicy.RELIABLE)
            self.map_pub = self.create_publisher(OccupancyGrid, '/map', latched)
            self.marker_pub = self.create_publisher(MarkerArray, '/map_obstacles', latched)
            self.create_subscription(PointStamped, '/add_obstacle', self.on_add, 10)
            self.create_subscription(Empty, '/clear_obstacles', self.on_clear, 10)
            self.publish()
            self.get_logger().info(
                f'Publishing {self.world_path} on /map ({len(self.world)} obstacle(s), '
                f'frame {self.frame}). Robot must have been at the world start pose '
                'when the Kobuki driver started.')

        def obstacles(self):
            return self.world + self.added

        def publish(self):
            xmin, ymin, _, _ = self.bounds
            w, h, data = rasterize(self.obstacles(), self.bounds, self.resolution)
            m = OccupancyGrid()
            m.header.stamp = self.get_clock().now().to_msg()
            m.header.frame_id = self.frame
            m.info.map_load_time = m.header.stamp
            m.info.resolution = self.resolution
            m.info.width, m.info.height = w, h
            m.info.origin.position.x, m.info.origin.position.y = xmin, ymin
            m.info.origin.orientation.w = 1.0
            m.data = data
            self.map_pub.publish(m)

            arr = MarkerArray()
            d = Marker()
            d.header.frame_id = self.frame
            d.action = Marker.DELETEALL
            arr.markers.append(d)
            for i, o in enumerate(self.obstacles()):
                om = Marker()
                om.header.frame_id = self.frame
                om.ns, om.id, om.action = 'map_obstacles', i, Marker.ADD
                om.pose.position.x, om.pose.position.y, om.pose.position.z = o['x'], o['y'], 0.15
                om.pose.orientation.w = 1.0
                if o['type'] == 'circle':
                    om.type = Marker.CYLINDER
                    om.scale.x = om.scale.y = 2 * o['r']
                else:
                    om.type = Marker.CUBE
                    om.scale.x, om.scale.y = o['w'], o['h']
                om.scale.z = 0.3
                if i < len(self.world):
                    om.color.r, om.color.g, om.color.b, om.color.a = 0.9, 0.3, 0.2, 0.9
                else:
                    om.color.r, om.color.g, om.color.b, om.color.a = 1.0, 0.85, 0.1, 0.9
                arr.markers.append(om)
            self.marker_pub.publish(arr)

        def on_add(self, msg):
            o = {'type': 'circle', 'x': msg.point.x, 'y': msg.point.y, 'r': self.added_radius}
            self.added.append(o)
            self.get_logger().info(f'Added obstacle at ({o["x"]:.2f}, {o["y"]:.2f}), r={o["r"]:.2f} m.')
            self.publish()

        def on_clear(self, _msg):
            self.get_logger().info(f'Removed {len(self.added)} added obstacle(s).')
            self.added = []
            self.publish()

    rclpy.init(args=args)
    node = MapPublisher()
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
