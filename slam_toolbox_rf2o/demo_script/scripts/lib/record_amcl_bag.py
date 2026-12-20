"""Record a bounded set of AMCL comparison topics. Never start or control the robot."""
import argparse
from datetime import datetime
import json
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import time

import yaml

CORE = ['/scan', '/camera/camera/gyro/sample', '/odom_rf2o', '/odometry/filtered',
        '/map', '/tf_static', '/tf', '/amcl_pose']
FEATURES = {'deskew': ['/scan_deskew'], 'ai': ['/person_infos'],
            'odom_fusion': ['/gyro_corrected', '/odom_rf2o_cov'], 'person_mask': ['/scan_static']}
OPTIONAL = ['/initialpose', '/goal_pose', '/cmd_vel', '/cmd_vel_smoothed',
            '/ultrasonic', '/raspbot/ultrasonic', '/diagnostics', '/clock']
TOPICS = CORE + [t for group in FEATURES.values() for t in group] + OPTIONAL
# Request retained samples even when recording starts after map and TF publication.
QOS = {t: dict(history='keep_last', depth=depth, reliability='reliable',
               durability='transient_local') for t, depth in [('/map', 1), ('/tf_static', 100)]}
RESERVE = 256 * 1024**2


def record(command, folder, seconds):
    stop = False

    def request_stop(*_):
        nonlocal stop
        stop = True

    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, request_stop)
    start = time.monotonic()
    child = subprocess.Popen(command, start_new_session=True)
    low_space = False
    try:
        while child.poll() is None:
            low_space = shutil.disk_usage(folder).free < RESERVE
            if stop or low_space or (seconds and time.monotonic() - start >= seconds):
                break
            time.sleep(0.5)
    finally:
        if child.poll() is None:
            child.send_signal(signal.SIGINT)
        code = child.wait()
    if low_space:
        print('Stopped early: less than 256 MiB available.', file=sys.stderr)
    return code == 0 and not low_space


def main():
    parser = argparse.ArgumentParser(prog='record_amcl_bag.sh', description=__doc__)
    parser.add_argument('--state', type=Path, required=True, help=argparse.SUPPRESS)
    parser.add_argument('--plan', action='store_true', help='list topics without recording')
    parser.add_argument('--label', default='route', help='trial name, e.g. straight_5m')
    parser.add_argument('--seconds', type=int, default=0, help='stop after N seconds (default: Ctrl+C)')
    parser.add_argument('--output', type=Path, default=Path.home() / 'amcl_bags', help='parent folder')
    parser.add_argument('--storage', choices=['mcap', 'sqlite3'], default='mcap')
    args = parser.parse_args()
    if args.seconds < 0 or not args.label or not all(c.isalnum() or c in '_-' for c in args.label):
        parser.error('Use nonnegative seconds and letters, digits, - or _ for the label.')
    if args.plan:
        print('ROS_DOMAIN_ID=' + os.environ['ROS_DOMAIN_ID'], *TOPICS, sep='\n')
        return
    if not args.state.is_file():
        parser.error(f'Missing {args.state}. Start the AMCL demo and wait for READY.')
    state = json.loads(args.state.read_text())
    if state.get('mode') != 'amcl' or state.get('status') != 'READY':
        parser.error('Start the AMCL demo and wait for READY.')
    active = [key for key in FEATURES if state.get(key)]
    required = CORE + [topic for key in active for topic in FEATURES[key]]
    if 'ai' in active:
        try:
            from ai_human_detection.msg import PersonInfoArray  # noqa: F401
        except ImportError:
            parser.error('Cannot load PersonInfoArray. Check AI_WS and the AI message overlay.')
    args.output.mkdir(parents=True, exist_ok=True)
    if shutil.disk_usage(args.output).free < RESERVE:
        parser.error('Less than 256 MiB available. Choose another --output folder.')
    profile = '_'.join(active) or 'plain'
    folder = args.output.resolve() / f'{datetime.now():%Y%m%d_%H%M%S_%f}_{profile}_{args.label}'
    folder.mkdir()
    qos = folder / 'qos.yaml'
    qos.write_text(yaml.safe_dump(QOS))
    bag = folder / 'bag'
    info = dict(demo=state, label=args.label, domain=os.environ['ROS_DOMAIN_ID'],
                required=required, requested=TOPICS, storage=args.storage)
    report = folder / 'trial.json'
    report.write_text(json.dumps(info, indent=2, ensure_ascii=False))
    print(f'Trial: {folder}\nWait for subscriptions. Ctrl+C to finish.', flush=True)
    command = ['ros2', 'bag', 'record', '-s', args.storage, '-o', str(bag),
               '--disable-keyboard-controls', '--qos-profile-overrides-path', str(qos),
               '--topics', *TOPICS]
    ok = record(command, folder, args.seconds)
    metadata = bag / 'metadata.yaml'
    if not metadata.is_file():
        sys.exit(f'No metadata. Check recorder output and storage plugin. Trial: {folder}')
    data = yaml.safe_load(metadata.read_text())['rosbag2_bagfile_information']
    counts = {t['topic_metadata']['name']: t['message_count'] for t in data['topics_with_message_count']}
    missing = [t for t in required if not counts.get(t)]
    info.update(counts=counts, missing=missing, recorder_ok=ok,
                duration_s=data['duration']['nanoseconds'] / 1e9)
    report.write_text(json.dumps(info, indent=2, ensure_ascii=False))
    print(f"Recorded {info['duration_s']:.1f} s. Share the full trial folder: {folder}")
    if missing:
        print('Missing or empty: ' + ', '.join(missing), file=sys.stderr)
    if not ok or missing:
        sys.exit('Incomplete trial. Inspect trial.json before repeating.')
    print('All required topics have messages.')


if __name__ == '__main__':
    main()
