#!/usr/bin/env python3
"""Send the robot to a named station: ros2 run amr_nav go_to.py <station>  (list: go_to.py --list)."""
import math
import os
import sys
import time

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult


def load_stations():
    path = os.path.join(get_package_share_directory('amr_nav'), 'config', 'stations.yaml')
    with open(path) as f:
        return yaml.safe_load(f)


def station_pose(nav, s):
    p = PoseStamped()
    p.header.frame_id = 'map'
    p.header.stamp = nav.get_clock().now().to_msg()
    p.pose.position.x, p.pose.position.y = float(s['x']), float(s['y'])
    p.pose.orientation.z, p.pose.orientation.w = math.sin(s['yaw'] / 2), math.cos(s['yaw'] / 2)
    return p


def wait_ready(nav):
    # localizer='robot_localization' skips BasicNavigator's initial-pose step, which would
    # publish a zero pose and reset AMCL when the robot is not at home. AMCL starts from params.
    nav.waitUntilNav2Active(localizer='robot_localization')


def go(nav, name, stations):
    """Navigate to one station; returns (succeeded, seconds)."""
    nav.goToPose(station_pose(nav, stations[name]))
    t0 = time.monotonic()
    while not nav.isTaskComplete():
        rclpy.spin_once(nav, timeout_sec=0.1)
    return nav.getResult() == TaskResult.SUCCEEDED, time.monotonic() - t0


def main():
    stations = load_stations()
    if len(sys.argv) < 2 or sys.argv[1] == '--list' or sys.argv[1] not in stations:
        print('stations:', ', '.join(stations))
        return 0 if len(sys.argv) > 1 and sys.argv[1] == '--list' else 2
    rclpy.init()
    nav = BasicNavigator()
    wait_ready(nav)
    ok, secs = go(nav, sys.argv[1], stations)
    print(f"{sys.argv[1]}: {'reached' if ok else 'FAILED'} in {secs:.1f} s")
    rclpy.shutdown()
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
