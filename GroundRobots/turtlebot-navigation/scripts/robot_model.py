#!/usr/bin/env python3
"""
robot_model.py - a TurtleBot 2 look-alike for Foxglove, built from simple shapes:
Kobuki base, three plates on standoffs, and the Kinect at the front (so you can
see which way the robot faces).

Dimensions are approximate (Kobuki 0.35 m across, ~0.42 m tall overall); adjust
PARTS if your stack differs. The lidar will go on the top plate later.

The simulator (sim/fake_kobuki.py) draws it on /sim/robot. On the real robot run:
  source /opt/ros/jazzy/setup.bash
  python3 robot_model.py            # publishes /robot_model (MarkerArray, latched)
and turn on /robot_model in Foxglove. Markers are attached to base_footprint, so
they move with the robot's TF.
"""

import math
import sys

KOBUKI_RADIUS = 0.1757
BLACK = (0.10, 0.10, 0.11, 1.0)
PLATE = (0.16, 0.16, 0.17, 1.0)
SILVER = (0.75, 0.76, 0.78, 1.0)
KINECT = (0.05, 0.05, 0.05, 1.0)


def turtlebot2_parts():
    """List of shapes, each a dict: type ('cylinder' | 'box'), x, y, z (centre,
    metres, base_footprint frame), sx, sy, sz (size) and rgba."""
    parts = [
        # Kobuki base: dark puck, with a slightly lighter top deck.
        {'type': 'cylinder', 'x': 0.0, 'y': 0.0, 'z': 0.055,
         'sx': 2 * KOBUKI_RADIUS, 'sy': 2 * KOBUKI_RADIUS, 'sz': 0.09, 'rgba': BLACK},
        {'type': 'cylinder', 'x': 0.0, 'y': 0.0, 'z': 0.102,
         'sx': 0.33, 'sy': 0.33, 'sz': 0.006, 'rgba': PLATE},
    ]
    # Plates (bottom, middle, top).
    for z in (0.135, 0.26, 0.42):
        parts.append({'type': 'cylinder', 'x': 0.0, 'y': 0.0, 'z': z,
                      'sx': 0.34, 'sy': 0.34, 'sz': 0.008, 'rgba': PLATE})
    # Standoffs: short black ones between base and bottom plate and up to the
    # middle plate, long silver poles up to the top plate.
    for (z0, z1, r, rgba, radius) in ((0.105, 0.135, 0.12, BLACK, 0.006),
                                      (0.135, 0.26, 0.12, BLACK, 0.006),
                                      (0.26, 0.42, 0.15, SILVER, 0.007)):
        for k in range(4):
            a = math.pi / 4 + k * math.pi / 2
            parts.append({'type': 'cylinder', 'x': r * math.cos(a), 'y': r * math.sin(a),
                          'z': (z0 + z1) / 2, 'sx': 2 * radius, 'sy': 2 * radius,
                          'sz': z1 - z0, 'rgba': rgba})
    # Kinect on a short riser on the middle plate, at the front, facing +x.
    parts.append({'type': 'box', 'x': 0.02, 'y': 0.0, 'z': 0.285,
                  'sx': 0.03, 'sy': 0.03, 'sz': 0.04, 'rgba': KINECT})
    parts.append({'type': 'box', 'x': 0.03, 'y': 0.0, 'z': 0.325,
                  'sx': 0.065, 'sy': 0.28, 'sz': 0.04, 'rgba': KINECT})
    return parts


def to_markers(frame_id, ns='robot'):
    """visualization_msgs/Marker list for the parts (needs ROS)."""
    from visualization_msgs.msg import Marker
    out = []
    for i, p in enumerate(turtlebot2_parts()):
        m = Marker()
        m.header.frame_id = frame_id
        m.ns, m.id, m.action = ns, i, Marker.ADD
        m.type = Marker.CYLINDER if p['type'] == 'cylinder' else Marker.CUBE
        m.frame_locked = True
        m.pose.position.x, m.pose.position.y, m.pose.position.z = p['x'], p['y'], p['z']
        m.pose.orientation.w = 1.0
        m.scale.x, m.scale.y, m.scale.z = p['sx'], p['sy'], p['sz']
        m.color.r, m.color.g, m.color.b, m.color.a = p['rgba']
        out.append(m)
    return out


def main(args=None):
    import rclpy
    from rclpy.node import Node
    from rclpy.executors import ExternalShutdownException
    from rclpy.qos import QoSProfile, DurabilityPolicy
    from visualization_msgs.msg import MarkerArray

    rclpy.init(args=args)
    node = Node('robot_model')
    frame = node.declare_parameter('frame', 'base_footprint').value
    pub = node.create_publisher(MarkerArray, '/robot_model',
                                QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    arr = MarkerArray(markers=to_markers(frame))
    pub.publish(arr)
    node.create_timer(2.0, lambda: pub.publish(arr))
    node.get_logger().info(f'Publishing the TurtleBot 2 model on /robot_model (frame {frame}).')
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
