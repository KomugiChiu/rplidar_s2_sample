#!/usr/bin/env python3
"""One shared readiness deadline, after every static-demo launch was issued."""
import argparse
from collections import deque
import math
import os
from pathlib import Path
import time

import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from rosidl_runtime_py.utilities import get_message
from tf2_ros import Buffer, TransformListener


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--timeout', type=float, default=60)
    parser.add_argument('--pid-file', type=Path)
    parser.add_argument('--deskew', action='store_true')
    args = parser.parse_args()
    if not math.isfinite(args.timeout) or args.timeout <= 0:
        parser.error('--timeout must be positive and finite')

    processes = []
    if args.pid_file is not None:
        try:
            for line in args.pid_file.read_text().splitlines():
                if not line.strip():
                    continue
                pid_text, name = line.split(maxsplit=1)
                pid = int(pid_text)
                if pid <= 0:
                    raise ValueError('PIDs must be positive')
                processes.append((pid, name))
            if not processes:
                raise ValueError('PID file is empty')
        except (OSError, ValueError) as exc:
            print(f'[ready] NOT READY: cannot verify PID file {args.pid_file}: {exc}', flush=True)
            return 2

    topics = {
        '/scan': 'sensor_msgs/msg/LaserScan',
        '/odom_rf2o': 'nav_msgs/msg/Odometry',
        '/odometry/filtered': 'nav_msgs/msg/Odometry',
        '/map': 'nav_msgs/msg/OccupancyGrid',
        '/camera/camera/color/image_raw': 'sensor_msgs/msg/Image',
        '/camera/camera/aligned_depth_to_color/image_raw': 'sensor_msgs/msg/Image',
        '/camera/camera/gyro/sample': 'sensor_msgs/msg/Imu',
    }
    if args.deskew:
        topics['/scan_deskew'] = topics['/scan']
        topics['/camera/camera/depth/image_rect_raw'] = 'sensor_msgs/msg/Image'
    if os.environ.get('START_AI', '1') == '1':
        topics.update({
            '/person_infos': 'ai_human_detection/msg/PersonInfoArray',
            '/person_infos_stable': 'ai_human_detection/msg/PersonInfoArray',
            '/demo/person_markers': 'visualization_msgs/msg/MarkerArray',
            '/debug_image/compressed': 'sensor_msgs/msg/CompressedImage',
        })
    rclpy.init()
    node = rclpy.create_node('static_fast_readiness')
    buffer = Buffer()
    listener = TransformListener(buffer, node)
    stats = {topic: {'count': 0, 'stamps': set()} for topic in topics}
    errors, subscriptions = {}, {}
    recent_scans = deque(maxlen=5)

    def receive(topic):
        def callback(msg):
            # Receipt proves transport; reject empty sensor payloads too.
            if topic in ('/scan', '/scan_deskew'):
                if not msg.ranges or not any(math.isfinite(v) and v > 0 for v in msg.ranges):
                    return
                if topic == '/scan_deskew' and msg.time_increment != 0:
                    return  # raw fallback during missing IMU coverage
                if topic == ('/scan_deskew' if args.deskew else '/scan'):
                    recent_scans.append((Time.from_msg(msg.header.stamp), msg.header.frame_id))
            if topic == '/map' and (msg.info.width <= 0 or msg.info.height <= 0 or not msg.data):
                return
            if topic.endswith(('image_raw', 'image_rect_raw')) and (msg.width <= 0 or msg.height <= 0 or not msg.data):
                return
            if topic == '/debug_image/compressed' and not msg.data:
                return
            state = stats[topic]
            now = time.monotonic()
            state.setdefault('first', now)
            state['last'] = now
            state['count'] += 1
            if hasattr(msg, 'header'):
                state['stamps'].add((msg.header.stamp.sec, msg.header.stamp.nanosec))
        return callback

    for topic, type_name in topics.items():
        try:
            msg_type = get_message(type_name)
            qos = QoSProfile(
                depth=5,
                reliability=ReliabilityPolicy.RELIABLE if topic == '/map' else ReliabilityPolicy.BEST_EFFORT,
                durability=DurabilityPolicy.TRANSIENT_LOCAL if topic == '/map' else DurabilityPolicy.VOLATILE)
            subscriptions[topic] = node.create_subscription(msg_type, topic, receive(topic), qos)
        except (ImportError, AttributeError, RuntimeError) as exc:
            errors[topic] = str(exc)

    def has_data(topic):
        state = stats[topic]
        if topic == '/map':
            return state['count'] >= 1
        if args.deskew and topic == '/scan_deskew' and time.monotonic() - state.get('last', 0) > 1:
            return False
        return state['count'] >= 2 and (not state['stamps'] or len(state['stamps']) >= 2)

    def process_status(pid):
        try:
            os.kill(pid, 0)
            status = Path(f'/proc/{pid}/stat').read_text().rsplit(')', 1)[1].split()[0]
            return 'ZOMBIE' if status == 'Z' else 'RUNNING'
        except (ProcessLookupError, FileNotFoundError):
            return 'EXITED'
        except PermissionError:
            return 'UNREADABLE'

    def dead_processes():
        return [name for pid, name in processes if process_status(pid) != 'RUNNING']

    started = time.monotonic()
    deadline = started + args.timeout
    next_log = started
    required = {'amcl', 'CLaserOdometry2DNode'} if args.deskew else set()
    absent = required
    next_graph = next_check = started
    ready, tf_ok, dead = False, False, []
    try:
        while time.monotonic() < deadline and not errors:
            rclpy.spin_once(node, timeout_sec=0.1)
            # Poll at 10 Hz instead of walking /proc for every gyro sample.
            now = time.monotonic()
            if now < next_check:
                continue
            next_check = now + 0.1
            # Stop copying large images once each stream has been verified.
            if args.deskew:
                for topic in list(subscriptions):
                    if topics[topic] == 'sensor_msgs/msg/Image' and has_data(topic):
                        node.destroy_subscription(subscriptions.pop(topic))
            # A scan may arrive before the corresponding EKF transform. Require
            # timestamped lookups for two consecutive recent scans in deskew mode.
            if recent_scans:
                window = list(recent_scans)[-3:] if args.deskew else [recent_scans[-1]]
                if args.deskew and len(window) == 3:
                    window.pop()
                tf_ok = len(window) >= (2 if args.deskew else 1) and all(
                    (not args.deskew or 0 <= (node.get_clock().now() - stamp).nanoseconds < 1000000000)
                    and buffer.can_transform('map', 'base_link', stamp)
                    and buffer.can_transform('map', frame, stamp)
                    for stamp, frame in window)
            dead = dead_processes()
            if dead:
                break
            missing = [topic for topic in topics if not has_data(topic)]
            if required and time.monotonic() >= next_graph:
                endpoints = node.get_subscriptions_info_by_topic('/scan_deskew')
                absent = required - {info.node_name for info in endpoints}
                next_graph = time.monotonic() + 0.5
            missing.extend('subscriber ' + name for name in sorted(absent))
            if not missing and tf_ok:
                ready = True
                break
            now = time.monotonic()
            if now >= next_log:
                print(f'[ready] PID {len(processes)}/{len(processes)} running; waiting: '
                      + ', '.join(missing + ([] if tf_ok else ['TF map -> base_link/laser'])), flush=True)
                next_log = now + 5

        dead = dead_processes()
        ready = ready and not dead
        print(f'[ready] result={"READY" if ready else "NOT READY"} elapsed={time.monotonic() - started:.1f}s', flush=True)
        for pid, name in processes:
            status = process_status(pid)
            print(f'  {"OK" if status == "RUNNING" else "FAILED":7} PID {pid} {name}: {status}')
        for topic, state in stats.items():
            count = state['count']
            span = state.get('last', 0) - state.get('first', 0)
            hz = (count - 1) / span if count > 1 and span > 0 else 0
            rate = f', {hz:.1f} Hz' if span >= 1 else ''
            error = f' interface error: {errors[topic]}' if topic in errors else ''
            print(f'  {"OK" if has_data(topic) else "MISSING":7} {topic}: {count} messages{rate}{error}')
        print(f'  {"OK" if tf_ok else "MISSING":7} TF map -> base_link and laser at scan time')
        if required:
            print('  /scan_deskew subscribers:', 'missing ' + str(absent) if absent else 'OK AMCL + RF2O')
        if dead:
            print('  EXITED: ' + ', '.join(dead))
        # Event/command topics do not have to stream while the demo is idle.
        print('  Not readiness gates: /cmd_vel, /demo/state, /demo/selected_tracking_id (event/command topics).')
        return 0 if ready else 2
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
