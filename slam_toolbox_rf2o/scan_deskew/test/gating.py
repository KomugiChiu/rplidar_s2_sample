"""Run in an isolated domain with the node remapped to /trial/*."""
import math
import time
import rclpy
from sensor_msgs.msg import Imu, LaserScan

rclpy.init()
node = rclpy.create_node('check_deskew')
scan = node.create_publisher(LaserScan, '/trial/input', 5)
gyro = node.create_publisher(Imu, '/trial/gyro', 100)
odom, mapping = [], []
node.create_subscription(LaserScan, '/trial/odom', odom.append, 5)
node.create_subscription(LaserScan, '/trial/map', mapping.append, 5)


def spin(seconds):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.01)


spin(2)
assert scan.get_subscription_count() == gyro.get_subscription_count() == 1
for second, speed in enumerate([90, 180, -90, None, 0], 1):
    if speed is not None:
        for i in range(21):
            g = Imu()
            g.header.frame_id = 'camera_gyro_optical_frame'
            g.header.stamp.sec = second
            g.header.stamp.nanosec = i*5000000
            g.angular_velocity.y = -math.radians(speed)
            gyro.publish(g)
            time.sleep(0.002)
    spin(0.1)
    s = LaserScan()
    s.header.frame_id = 'laser'
    s.header.stamp.sec = second
    s.time_increment = 0.0001
    s.angle_increment = math.radians(0.359)
    s.ranges = [math.inf]*1001
    s.ranges[250] = 3.
    scan.publish(s)
    spin(0.3)
    assert len(odom) == second
    idx = odom[-1].ranges.index(3.)
    expected = round(250+(speed or 0)*0.025/0.359)
    assert idx == expected, (speed, idx, expected)
    assert (odom[-1].time_increment == 0) == (speed is not None)
    print(speed, idx, [m.header.stamp.sec for m in mapping])
assert [m.header.stamp.sec for m in mapping] == [1, 3, 5]
node.destroy_node()
rclpy.shutdown()
