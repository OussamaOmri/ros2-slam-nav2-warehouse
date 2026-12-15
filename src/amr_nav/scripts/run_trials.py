#!/usr/bin/env python3
"""Run N navigation goals cycling through stations; log success, time and chassis collisions.

ros2 run amr_nav run_trials.py <n_goals> <out.csv> [station ...]
In Gazebo it also records the final position and yaw error against ground truth (gz model pose).
A collision = any contact reported on the chassis contact sensor (/chassis_contacts) during a goal.
"""
import csv
import importlib.util
import math
import os
import re
import subprocess
import sys

import rclpy
from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import PoseWithCovarianceStamped
from ros_gz_interfaces.msg import Contacts

# reuse go_to.py (installed next to this script)
_spec = importlib.util.spec_from_file_location(
    'go_to', os.path.join(get_package_prefix('amr_nav'), 'lib', 'amr_nav', 'go_to.py'))
go_to = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(go_to)

# shortcut: map frame = Gazebo world shifted by the spawn point (-8, 0); change if the spawn moves.
SPAWN_X = -8.0


def truth_error(station):
    """Distance (m) and yaw error (deg) between the station and the robot's true pose in Gazebo."""
    out = subprocess.run(['gz', 'model', '-m', 'amr', '-p'], capture_output=True, text=True).stdout
    groups = re.findall(r'\[([-\d.e ]+)\]', out)
    if len(groups) < 2:
        return None, None  # not running in Gazebo
    x, y, _ = map(float, groups[-2].split())
    yaw = float(groups[-1].split()[2])
    dyaw = math.atan2(math.sin(yaw - station['yaw']), math.cos(yaw - station['yaw']))
    return round(math.hypot(x - SPAWN_X - station['x'], y - station['y']), 3), round(math.degrees(abs(dyaw)), 1)


def main():
    n, out = int(sys.argv[1]), sys.argv[2]
    stations = go_to.load_stations()
    order = sys.argv[3:] or ['loading', 'dropoff', 'charging', 'home']
    rclpy.init()
    nav = go_to.BasicNavigator()
    hits, path, trial = [], [], [0]
    nav.create_subscription(Contacts, 'chassis_contacts',
                            lambda m: hits.append(1) if m.contacts else None, 10)
    # AMCL publishes a pose every 0.25 m / 0.2 rad of motion: enough to draw each trial's path
    nav.create_subscription(PoseWithCovarianceStamped, 'amcl_pose', lambda m: path.append(
        (trial[0], round(m.pose.pose.position.x, 3), round(m.pose.pose.position.y, 3))), 10)
    go_to.wait_ready(nav)
    rows = []
    for k in range(n):
        name = order[k % len(order)]
        trial[0] = k + 1
        hits.clear()
        ok, secs = go_to.go(nav, name, stations)
        err_m, err_deg = truth_error(stations[name])
        rows.append({'trial': k + 1, 'goal': name, 'reached': ok,
                     'time_s': round(secs, 1), 'collision': bool(hits),
                     'true_err_m': err_m, 'true_yaw_err_deg': err_deg})
        print(rows[-1], flush=True)
    with open(out, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=rows[0].keys())
        w.writeheader()
        w.writerows(rows)
    with open(out.replace('.csv', '_paths.csv'), 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['trial', 'x', 'y'])
        w.writerows(path)
    good = sum(r['reached'] and not r['collision'] for r in rows)
    print(f'{good}/{n} goals reached without collision -> {out}')
    rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
