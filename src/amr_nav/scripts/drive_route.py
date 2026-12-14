#!/usr/bin/env python3
"""Drive the robot along a fixed route for SLAM mapping: turn in place, then drive.

Pose comes from TF map->base_footprint (SLAM-corrected); raw /odom drifts too much in turns.

Stops if anything is closer than SAFE_DIST in front. Exits 0 when the route is done, 1 on timeout.
"""
import math
import sys

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener

# World route through every aisle, shifted to the map frame (map origin = spawn at world x=-8, y=0).
WORLD_ROUTE = [(-7, 0), (5.5, 0), (5.5, 2.6), (-7, 2.6), (-7, 5.5), (8, 5.5), (8, -5.5),
               (-7, -5.5), (-7, -2.6), (5.5, -2.6), (5.5, 0), (-7, 0)]
ROUTE = [(x + 8.0, y) for x, y in WORLD_ROUTE]
SPEED, TURN, SAFE_DIST, TOL = 0.4, 0.6, 0.35, 0.15


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class Driver(Node):
    def __init__(self):
        super().__init__('drive_route')
        self.pose = None
        self.front = float('inf')
        self.i = 0
        self.pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.tf = Buffer()
        TransformListener(self.tf, self)
        self.create_subscription(LaserScan, 'scan', self.on_scan, 10)
        self.create_timer(0.05, self.step)

    def update_pose(self):
        try:
            t = self.tf.lookup_transform('map', 'base_footprint', rclpy.time.Time()).transform
        except Exception:  # map frame not published yet
            return
        q = t.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.pose = (t.translation.x, t.translation.y, yaw)

    def on_scan(self, m):
        # rays within +-30 deg of straight ahead
        front = [r for k, r in enumerate(m.ranges)
                 if abs(m.angle_min + k * m.angle_increment) < math.radians(30) and m.range_min < r < m.range_max]
        self.front = min(front) if front else float('inf')

    def step(self):
        self.update_pose()
        if self.pose is None or self.i >= len(ROUTE):
            return
        x, y, yaw = self.pose
        gx, gy = ROUTE[self.i]
        dist = math.hypot(gx - x, gy - y)
        cmd = Twist()
        if dist < TOL:
            self.get_logger().info(f'waypoint {self.i + 1}/{len(ROUTE)} reached')
            self.i += 1
        else:
            err = wrap(math.atan2(gy - y, gx - x) - yaw)
            if abs(err) > 0.15:
                cmd.angular.z = max(-TURN, min(TURN, 1.5 * err))
            elif self.front < SAFE_DIST:
                self.get_logger().warn(f'obstacle at {self.front:.2f} m, waiting', throttle_duration_sec=2.0)
            else:
                cmd.linear.x = min(SPEED, 0.8 * dist + 0.05)
                cmd.angular.z = 1.5 * err
        self.pub.publish(cmd)


def main():
    rclpy.init()
    node = Driver()
    timeout = node.get_clock().now().nanoseconds + int(900e9)  # 15 min sim time
    while rclpy.ok() and node.i < len(ROUTE):
        rclpy.spin_once(node, timeout_sec=0.1)
        if node.get_clock().now().nanoseconds > timeout:
            node.get_logger().error('route timeout')
            break
    node.pub.publish(Twist())
    done = node.i >= len(ROUTE)
    node.destroy_node()
    rclpy.shutdown()
    sys.exit(0 if done else 1)


if __name__ == '__main__':
    main()
