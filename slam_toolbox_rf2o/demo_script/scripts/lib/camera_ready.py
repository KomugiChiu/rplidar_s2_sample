"""Wait for this camera launch and a continuous half-second of fresh gyro data."""
import math
import os
from pathlib import Path
import sys
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import Imu


def main(pid, log, wait_map):
    rclpy.init()
    node = rclpy.create_node('demo_camera_warmup')
    first = last = 0
    map_ready = not wait_map

    def on_map(msg):
        nonlocal map_ready
        map_ready = bool(msg.info.width and msg.info.height)

    if wait_map:
        node.create_subscription(OccupancyGrid, '/map', on_map,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def sample(msg):
        nonlocal first, last
        if msg.header.frame_id != 'camera_gyro_optical_frame' or not math.isfinite(msg.angular_velocity.y):
            return
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        if not 0 < stamp - last <= 25_000_000:
            first = stamp
        last = stamp

    node.create_subscription(Imu, '/camera/camera/gyro/sample', sample, qos_profile_sensor_data)
    deadline = time.monotonic() + 25
    started = False
    try:
        with log.open(errors='replace') as stream:
            while time.monotonic() < deadline:
                try:
                    os.kill(pid, 0)
                except ProcessLookupError:
                    return 1
                for line in stream:
                    if 'process has died' in line:
                        return 1
                    if 'RealSense Node Is Up!' in line:
                        started = True
                end = time.monotonic() + .1
                while time.monotonic() < end:
                    rclpy.spin_once(node, timeout_sec=.05)
                if (started and map_ready and last - first >= 500_000_000 and
                        abs(node.get_clock().now().nanoseconds - last) < 100_000_000):
                    return 0
        return 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main(int(sys.argv[1]), Path(sys.argv[2]), '--map' in sys.argv))
