#!/usr/bin/env python3
"""
Record one real drive and report how well the robot held the lane centre.

It only listens and never sends drive commands. Start it before driving:
    ROS_DOMAIN_ID=42 python3 tools/drive_monitor.py [output.csv] [max wait in s]
"""

import csv
import sys
import time

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float32, String

PX_PER_M = 950.0  # 380 px across the 0.40 m lane
WHEEL_RADIUS = 0.03425
HALF_TRACK = 0.0865
FIELDS = ['t', 'state', 'detected', 'error_px', 'cmd_v', 'cmd_w', 'left_mps', 'right_mps',
          'odom_v', 'odom_w']


def report(rows):
    a = {k: np.array([float(r[i]) for r in rows]) for i, k in enumerate(FIELDS) if k != 'state'}
    drive = a['cmd_v'] > 0.05
    seen = drive & (a['detected'] > 0)
    if seen.sum() < 40:
        print('Too little driving with a visible lane to judge.')
        return
    err = a['error_px'][seen] / PX_PER_M * 100.0
    print(f'Drive time {drive.sum() / 20:.1f} s, lane visible {100 * seen.sum() / drive.sum():.0f}%')
    print(f'Speed: commanded {a["cmd_v"][drive].mean():.2f}, measured '
          f'{a["odom_v"][drive].mean():.2f}, top {a["odom_v"].max():.2f} m/s')
    print(f'Off centre: mean {err.mean():+.1f} cm (+ = lane is to the left), '
          f'typical {np.sqrt((err ** 2).mean()):.1f} cm, worst {np.abs(err).max():.1f} cm')
    crossings = int((np.diff(np.sign(err[np.abs(err) > 1.0])) != 0).sum())
    print(f'Side changes: {crossings} (many per second means it weaves)')
    for side, sign in (('left', -1.0), ('right', 1.0)):
        want = a['cmd_v'] + sign * HALF_TRACK * a['cmd_w']
        got = a[f'{side}_mps']
        fast = drive & (want > 0.3)
        if fast.any():
            print(f'{side} wheel: wanted {want[fast].mean():.2f}, got {got[fast].mean():.2f} m/s '
                  f'({100 * got[fast].mean() / want[fast].mean():.0f}%), top {got.max():.2f}')
    print(f'Turning: commanded {a["cmd_w"][seen].mean():+.3f}, '
          f'measured {a["odom_w"][seen].mean():+.3f} rad/s (+ = left)')


def main():
    path = sys.argv[1] if len(sys.argv) > 1 else 'drive.csv'
    max_wait = float(sys.argv[2]) if len(sys.argv) > 2 else 1800.0
    rclpy.init()
    node = rclpy.create_node('drive_monitor')
    now = dict.fromkeys(FIELDS, 0.0)
    now['state'] = ''

    def listen(topic, kind, update):
        node.create_subscription(
            kind, topic, lambda m: now.update(update(m)), qos_profile_sensor_data)

    def wheels(m):
        v = dict(zip(m.name, m.velocity))
        return {'left_mps': v.get('left_wheel_joint', 0.0) * WHEEL_RADIUS,
                'right_mps': v.get('right_wheel_joint', 0.0) * WHEEL_RADIUS}

    listen('/lane/detected', Bool, lambda m: {'detected': float(m.data)})
    listen('/lane/error_px', Float32, lambda m: {'error_px': m.data})
    listen('/lane_follower/state', String, lambda m: {'state': m.data})
    listen('/cmd_vel', Twist, lambda m: {'cmd_v': m.linear.x, 'cmd_w': m.angular.z})
    listen('/joint_states', JointState, wheels)
    listen('/odometry/filtered', Odometry, lambda m: {
        'odom_v': m.twist.twist.linear.x, 'odom_w': m.twist.twist.angular.z})

    rows = []
    start = time.monotonic()
    began = moved = None
    print('Waiting for the robot to drive...', flush=True)
    while time.monotonic() - start < max_wait:
        tick = time.monotonic()
        while time.monotonic() - tick < 0.05:
            rclpy.spin_once(node, timeout_sec=0.005)
        t = time.monotonic()
        if abs(now['cmd_v']) > 0.05 and max(now['left_mps'], now['right_mps']) > 0.02:
            began = began or t
            moved = t
        if began:
            now['t'] = round(t - began, 3)
            rows.append([now[k] for k in FIELDS])
            if t - moved > 4.0 or t - began > 120.0:
                break
    with open(path, 'w', newline='') as stream:
        csv.writer(stream).writerows([FIELDS, *rows])
    print(f'Saved {len(rows)} samples to {path}')
    if rows:
        report(rows)
    else:
        print('The robot did not drive.')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
