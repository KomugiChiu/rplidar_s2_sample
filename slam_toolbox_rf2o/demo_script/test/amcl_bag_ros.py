"""Jazzy integration test with synthetic publishers and a real rosbag recorder."""
from collections import Counter
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time

import rclpy
import rosbag2_py
from ai_human_detection.msg import PersonInfoArray
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import Imu, LaserScan
from tf2_msgs.msg import TFMessage


def test(script, root):
    node = rclpy.create_node('test_amcl_bag')
    retained = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    # Only publish these once, before launching the recorder.
    static = [node.create_publisher(cls, topic, retained)
              for cls, topic in [(OccupancyGrid, '/map'), (TFMessage, '/tf_static')]]
    static[0].publish(OccupancyGrid())
    static[1].publish(TFMessage())
    streams = {'/scan': LaserScan, '/scan_deskew': LaserScan,
               '/camera/camera/gyro/sample': Imu, '/odom_rf2o': Odometry,
               '/odometry/filtered': Odometry, '/amcl_pose': PoseWithCovarianceStamped,
               '/tf': TFMessage, '/person_infos': PersonInfoArray}
    for case in ('baseline', 'missing', 'full'):
        if case == 'full':
            streams.update({'/scan_static': LaserScan, '/gyro_corrected': Imu, '/odom_rf2o_cov': Odometry})
        enabled = int(case != 'baseline')
        state = dict(status='READY', mode='amcl', ai=1, deskew=1,
                     person_mask=enabled, odom_fusion=enabled)
        (root / 'state.json').write_text(json.dumps(state))
        pubs = [(node.create_publisher(cls, topic, qos_profile_sensor_data), cls())
                for topic, cls in streams.items()]
        command = [script, '--label', case, '--output', str(root)]
        if case != 'baseline':
            command += ['--seconds', '4']
        child = subprocess.Popen(command, env=dict(os.environ, RUN_DIR=str(root)))
        start = time.monotonic()
        try:
            while child.poll() is None:
                for pub, msg in pubs:
                    pub.publish(msg)
                elapsed = time.monotonic() - start
                if case == 'baseline' and elapsed > 4 and all(p.get_subscription_count() for p, _ in pubs):
                    child.send_signal(signal.SIGINT)
                    child.wait(timeout=10)
                assert elapsed < 18, 'recorder timeout'
                time.sleep(.05)
        finally:
            if child.poll() is None:
                child.terminate()
                child.wait(timeout=10)
            for pub, _ in pubs:
                node.destroy_publisher(pub)
        report, = root.glob(f'*_{case}/trial.json')
        result = json.loads(report.read_text())
        assert result['recorder_ok'] and result['duration_s'] > 0, result
        assert all(result['counts'].get(t) for t in [*streams, '/map', '/tf_static']), result
        expected = {'/scan_static', '/gyro_corrected', '/odom_rf2o_cov'} if case == 'missing' else set()
        assert set(result['missing']) == expected and child.returncode == int(bool(expected)), result
        assert list((report.parent / 'bag').glob('*.mcap'))
        reader = rosbag2_py.SequentialReader()
        reader.open(rosbag2_py.StorageOptions(uri=str(report.parent / 'bag'), storage_id='mcap'),
                    rosbag2_py.ConverterOptions('', ''))
        counts = Counter()
        while reader.has_next():
            topic, payload, stamp = reader.read_next()
            assert payload and stamp > 0
            counts[topic] += 1
        assert counts == Counter(result['counts'])
        del reader
        print(case, 'passed', sum(counts.values()), 'messages', flush=True)
    node.destroy_node()


if __name__ == '__main__':
    os.environ.update(ROS_DOMAIN_ID='187', ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
    os.environ.pop('ROS_LOCALHOST_ONLY', None)
    rclpy.init()
    try:
        with tempfile.TemporaryDirectory() as tmp:
            test(sys.argv[1], Path(tmp))
    finally:
        rclpy.shutdown()
