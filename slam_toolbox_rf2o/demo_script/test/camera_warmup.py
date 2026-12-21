"""Run in Jazzy. Verify the cold start gate without a physical camera."""
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import time

import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import Imu


def verify(root):
    node = rclpy.create_node('warmup_test')
    gyro = node.create_publisher(Imu, '/camera/camera/gyro/sample', qos_profile_sensor_data)
    maps = node.create_publisher(OccupancyGrid, '/map',
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    log = root / 'camera.log'
    script = Path(__file__).resolve().parents[1] / 'scripts/lib/camera_ready.py'
    cmd = [sys.executable, str(script), str(os.getpid()), str(log), '--map']
    log.write_text('RealSense Node Is Up!\n')
    child = subprocess.Popen(cmd)
    try:
        end = time.monotonic() + 6
        while not gyro.get_subscription_count():
            assert time.monotonic() < end
            time.sleep(.05)

        def stream(duration, step):
            until = time.monotonic() + duration
            while time.monotonic() < until:
                msg = Imu()
                msg.header.frame_id = 'camera_gyro_optical_frame'
                msg.header.stamp = node.get_clock().now().to_msg()
                gyro.publish(msg)
                time.sleep(step)

        stream(.9, .005)
        assert child.poll() is None, 'missing map accepted'
        time.sleep(.15)
        grid = OccupancyGrid()
        grid.info.width = grid.info.height = 1
        grid.data = [0]
        maps.publish(grid)
        stream(.9, .05)
        assert child.poll() is None, 'discontinuous gyro accepted'
        stream(1.5, .005)
        assert child.wait(timeout=4) == 0
    finally:
        if child.poll() is None:
            child.terminate()
            child.wait(timeout=4)
        node.destroy_node()
    log.write_text('process has died [exit code -11]\n')
    assert subprocess.run(cmd, timeout=6).returncode == 1


if __name__ == '__main__':
    os.environ.update(ROS_DOMAIN_ID='173', ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
    os.environ.pop('ROS_LOCALHOST_ONLY', None)
    rclpy.init()
    try:
        with tempfile.TemporaryDirectory() as folder:
            verify(Path(folder))
    finally:
        rclpy.shutdown()
