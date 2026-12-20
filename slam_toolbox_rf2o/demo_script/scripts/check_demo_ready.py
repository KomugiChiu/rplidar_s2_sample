#!/usr/bin/env python3
"""One shared readiness deadline, after every static-demo launch was issued."""
import argparse
from collections import deque
import math
import os
from pathlib import Path
import time

import rclpy
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from rosidl_runtime_py.utilities import get_message
from tf2_ros import Buffer, TransformListener


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--timeout', type=float, default=60)
    parser.add_argument('--pid-file', type=Path)
    parser.add_argument('--deskew', action='store_true')
    parser.add_argument('--odom-fusion', action='store_true')
    parser.add_argument('--person-mask', action='store_true')
    parser.add_argument('--slam-map', '--localization', dest='slam_map', action='store_true')
    args = parser.parse_args()
    if (args.odom_fusion or args.person_mask) and (args.slam_map or not args.deskew):
        parser.error('odometry options require AMCL and --deskew')
    if args.person_mask and os.environ.get('START_AI', '1') != '1':
        parser.error('--person-mask requires AI')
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
    if args.deskew and args.slam_map:
        topics['/scan_mapping'] = topics['/scan']
    if args.odom_fusion:
        topics['/gyro_corrected'] = topics['/camera/camera/gyro/sample']
        topics['/odom_rf2o_cov'] = topics['/odom_rf2o']
    if args.person_mask:
        topics['/scan_static'] = topics['/scan']
    localization_scan = '/scan_deskew' if args.deskew else '/scan'
    if args.person_mask:
        localization_scan = '/scan_static'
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
            if args.person_mask and topic == '/person_infos' and (
                    msg.header.frame_id != 'ai_human_detection' or Time.from_msg(msg.header.stamp).nanoseconds == 0):
                return
            if topic == '/gyro_corrected' and (
                    msg.header.frame_id != 'camera_gyro_optical_frame'
                    or not math.isfinite(msg.angular_velocity.y)
                    or not msg.angular_velocity_covariance[4] > 0):
                return
            if topic == '/odom_rf2o_cov' and not all(msg.pose.covariance[i] > 0 for i in (0, 7, 35)):
                return
            if topic in ('/scan', '/scan_deskew', '/scan_mapping', '/scan_static'):
                if not msg.ranges or not any(math.isfinite(v) and v > 0 for v in msg.ranges):
                    return
                if topic in ('/scan_deskew', '/scan_static') and msg.time_increment != 0:
                    return  # raw fallback during missing IMU coverage
                if topic == localization_scan:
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
        if topic in ('/scan_deskew', '/scan_mapping', '/scan_static', '/gyro_corrected',
                     '/odom_rf2o_cov') and time.monotonic() - state.get('last', 0) > 1:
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
    absent = set()
    def missing_endpoints():
        missing = set()
        if args.slam_map:
            publishers = node.get_publishers_info_by_topic('/map')
            if not any(info.node_name == 'slam_toolbox' for info in publishers):
                missing.add('slam_toolbox publisher on /map')
        if args.deskew:
            required_inputs = {localization_scan: {'CLaserOdometry2DNode'}}
            if args.slam_map:
                required_inputs['/scan_mapping'] = {'slam_toolbox'}
            else:
                required_inputs[localization_scan].add('amcl')
            if args.person_mask:
                required_inputs['/person_infos'] = {'scan_deskew'}
                if not buffer.can_transform('laser', 'ai_human_detection', Time()):
                    missing.add('TF laser <- ai_human_detection')
            if args.odom_fusion:
                required_inputs['/gyro_corrected'] = {'ekf_filter_node'}
                required_inputs['/odom_rf2o_cov'] = {'ekf_filter_node'}
                required_inputs['/odom_rf2o'] = {'scan_deskew'}
                source = 'camera_gyro_optical_frame'
                if not buffer.can_transform('base_footprint', source, Time()):
                    missing.add('TF base_footprint <- ' + source)
                else:
                    q = buffer.lookup_transform('base_footprint', source, Time()).transform.rotation
                    if not 2 * (q.y*q.z + q.x*q.w) < -0.99:
                        missing.add('gyro optical -Y not aligned to chassis +Z')
            for topic, names in required_inputs.items():
                subscribers = node.get_subscriptions_info_by_topic(topic)
                for name in names - {info.node_name for info in subscribers}:
                    missing.add(f'{name} subscriber on {topic}')
        return missing

    # Poll without blocking scan, IMU or TF callbacks. Retry lost service replies.
    lifecycle = {name: node.create_client(GetState, f'/{name}/get_state')
                 for name in ('controller_server', 'planner_server', 'bt_navigator',
                              'velocity_smoother', 'collision_monitor')}
    requests = {}
    inactive = set(lifecycle)
    next_nav = started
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
            if now >= next_graph:
                absent = missing_endpoints()
                next_graph = now + 0.5
            missing.extend(sorted(absent))
            if has_data('/map') and now >= next_nav:
                next_nav = now + 1
                for name in list(inactive):
                    client = lifecycle[name]
                    previous = requests.pop(name, None)
                    if previous is not None:
                        if previous.done() and not previous.exception():
                            if previous.result().current_state.id == State.PRIMARY_STATE_ACTIVE:
                                inactive.remove(name)
                                continue
                        else:
                            previous.cancel()
                    if client.service_is_ready():
                        requests[name] = client.call_async(GetState.Request())
            missing.extend('inactive ' + name for name in sorted(inactive))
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
        print('  Nav2 lifecycle:', 'inactive ' + str(sorted(inactive)) if inactive else 'OK active')
        if args.slam_map:
            print('  /map publisher:', 'missing slam_toolbox' if 'slam_toolbox publisher on /map' in absent else 'OK slam_toolbox')
        if args.deskew:
            print('  Deskew endpoints:', ', '.join(sorted(absent)) if absent else 'OK')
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
