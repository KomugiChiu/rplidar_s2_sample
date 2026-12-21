"""Run in an isolated domain with the node remapped to /trial/*."""
import math
import time
import rclpy
from sensor_msgs.msg import Imu, LaserScan

rclpy.init()
node = rclpy.create_node('check_deskew')
scan = node.create_publisher(LaserScan, '/trial/input', 5)
gyro = node.create_publisher(Imu, '/trial/gyro', 100)
odom, mapping, static = [], [], []
node.create_subscription(LaserScan, '/trial/odom', odom.append, 5)
node.create_subscription(LaserScan, '/trial/map', mapping.append, 5)
node.create_subscription(LaserScan, '/trial/static', static.append, 5)


def spin(seconds):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.01)


deadline = time.monotonic() + 8
while time.monotonic() < deadline:
    if scan.get_subscription_count() == gyro.get_subscription_count() == 1 and all(
        node.count_publishers(topic) == 1 for topic in ('/trial/odom', '/trial/map', '/trial/static')
    ):
        break
    spin(0.05)
else:
    raise AssertionError('Deskew input and output topics were not discovered')
for second, speed in enumerate([90, 180, -90, None, 0, 90], 1):
    internal_gap = second == 6
    if speed is not None:
        for i in range(21):
            if internal_gap and 6 <= i <= 10:  # 30 ms gap within otherwise covered scan.
                continue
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
    s.intensities = [0.]*1001
    s.intensities[250] = 12.
    scan.publish(s)
    spin(0.3)
    assert len(odom) == len(static) == second
    idx = odom[-1].ranges.index(3.)
    fallback = speed is None or internal_gap
    expected = 250 if fallback else round(250+speed*0.025/0.359)
    assert idx == expected, (speed, idx, expected)
    for published in (odom[-1], static[-1]):
        assert published.header.stamp.sec == second
        assert abs(published.header.stamp.nanosec - 50_000_000) <= 2
        if fallback:
            assert math.isclose(published.time_increment, s.time_increment, abs_tol=1e-11)
            assert published.ranges == s.ranges
            assert published.intensities == s.intensities
        else:
            assert published.time_increment == 0
    print(speed, idx, [m.header.stamp.sec for m in mapping])
assert [m.header.stamp.sec for m in mapping] == [1, 3, 5]
node.destroy_node()
rclpy.shutdown()
