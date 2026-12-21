#!/usr/bin/env python3
"""Sample Linux CPU or passively observe an isolated, stationary ROS 2 trial."""
import argparse
import json
import math
import os
from pathlib import Path
import statistics
import time


def cpu(seconds):
    def snapshot():
        return [list(map(int, row.split()[1:9])) for row in Path('/proc/stat').read_text().splitlines()
                if row.startswith('cpu')]

    previous = snapshot()
    start = time.monotonic()
    samples = []
    for i in range(seconds):
        time.sleep(max(0, start + i + 1 - time.monotonic()))
        current = snapshot()
        if len(current) != len(previous):
            raise RuntimeError('CPU count changed during sampling')
        row = []
        for before, after in zip(previous, current):
            delta = [b - a for a, b in zip(before, after)]
            total = sum(delta)
            row.append(100 * (1 - (delta[3] + delta[4]) / total) if total else 0)
        samples.append(row)
        previous = current
    return dict(seconds=time.monotonic() - start,
                mean_pct=[round(statistics.mean(col), 2) for col in zip(*samples)],
                peak_pct=round(max(row[0] for row in samples), 2),
                total_pct=[round(row[0], 2) for row in samples])


def observe(seconds):
    if os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE') != 'LOCALHOST' or not os.getenv('ROS_DOMAIN_ID'):
        raise SystemExit('Set the isolated ROS_DOMAIN_ID and ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST.')
    import rclpy
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import Imu, LaserScan

    rclpy.init()
    node = rclpy.create_node('stationary_observer')
    qos = QoSProfile(depth=300, reliability=ReliabilityPolicy.BEST_EFFORT)
    stamps, arrivals, scans, commands = [], [], [], []
    poses = {'/odom_rf2o': [], '/odometry/filtered': []}

    def gyro(msg):
        stamps.append(msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec)
        arrivals.append(time.monotonic_ns())

    def pose(msg, key):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.z*q.z + q.y*q.y))
        poses[key].append((p.x, p.y, yaw))

    def spin(duration):
        end = time.monotonic() + duration
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=max(0, min(.05, end - time.monotonic())))

    def gaps(seq):
        intervals = [(b - a) / 1e6 for a, b in zip(seq, seq[1:])]
        return dict(count=len(seq), max_ms=max(intervals, default=None),
                    over_25ms=sum(d > 25 for d in intervals), nonpositive=sum(d <= 0 for d in intervals))

    try:
        node.create_subscription(Imu, '/camera/camera/gyro/sample', gyro, qos)
        node.create_subscription(LaserScan, '/scan_deskew', lambda m: scans.append(m.time_increment), qos)
        node.create_subscription(Twist, '/cmd_vel', lambda m: commands.append(
            max(abs(m.linear.x), abs(m.linear.y), abs(m.angular.z))), qos)
        for key in poses:
            node.create_subscription(Odometry, key, lambda m, k=key: pose(m, k), qos)
        spin(7)
        for series in [stamps, arrivals, scans, commands, *poses.values()]:
            series.clear()
        spin(seconds)
        result = dict(seconds=seconds, gyro=gaps(stamps), arrival=gaps(arrivals),
                      scans=len(scans), fallback=sum(dt != 0 for dt in scans),
                      cmd_count=len(commands), cmd_peak=max(commands, default=None))
        for key, series in poses.items():
            result[key] = dict(count=len(series))
            if series:
                x, y, yaw = series[0]
                result[key].update(
                    max_xy_mm=max(1000 * math.hypot(a-x, b-y) for a, b, _ in series),
                    max_yaw_deg=max(abs(math.degrees(math.remainder(c-yaw, math.tau))) for _, _, c in series))
        return result
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode', choices=['cpu', 'observe'])
    parser.add_argument('--seconds', type=int, default=30)
    args = parser.parse_args()
    if args.seconds <= 0:
        parser.error('seconds must be positive')
    data = (cpu if args.mode == 'cpu' else observe)(args.seconds)
    print(json.dumps(data, allow_nan=False))
    if args.mode == 'observe' and (not data['scans'] or data['gyro']['count'] < 2 or
                                   not data['/odom_rf2o']['count'] or not data['/odometry/filtered']['count']
                                   or data['cmd_peak']):
        raise SystemExit('Incomplete data or nonzero velocity command. Check the trial.')
