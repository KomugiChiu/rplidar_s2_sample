"""Run with ROS Jazzy and ai_human_detection messages, without a vehicle."""
import math
import os
import signal
import subprocess
import sys
import time


import rclpy
from ai_human_detection.msg import PersonInfo, PersonInfoArray
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from rclpy.serialization import serialize_message
from sensor_msgs.msg import Imu, LaserScan
from tf2_ros import StaticTransformBroadcaster


def main():
    os.environ['ROS_DOMAIN_ID'] = '181'
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    os.environ.pop('ROS_LOCALHOST_ONLY', None)
    rclpy.init()
    node = rclpy.create_node('odometry_test')
    child = subprocess.Popen([sys.argv[1], '--ros-args', '-p', 'publish_corrected_gyro:=true',
                              '-p', 'person_mask:=true'])

    def wait_for(predicate, timeout=3):
        end = time.monotonic() + timeout
        while not predicate():
            assert child.poll() is None and time.monotonic() < end, 'ROS timeout or input node exited'
            rclpy.spin_once(node, timeout_sec=0.02)

    try:
        scans, poses = [], []
        plain = []
        lidar = node.create_publisher(LaserScan, '/scan', 3)
        gyro = node.create_publisher(Imu, '/camera/camera/gyro/sample', 50)
        node.create_subscription(LaserScan, '/scan_deskew', plain.append, 3)
        people = node.create_publisher(PersonInfoArray, '/person_infos', qos_profile_sensor_data)
        odom = node.create_publisher(Odometry, '/odom_rf2o', 10)
        node.create_subscription(LaserScan, '/scan_static', scans.append, 3)
        node.create_subscription(Odometry, '/odom_rf2o_cov', poses.append, 10)
        wait_for(lambda: all(p.get_subscription_count() for p in (lidar, people, odom, gyro))
                 and node.count_publishers('/scan_static') and node.count_publishers('/odom_rf2o_cov'), 8)
        msg = Odometry()
        msg.header.stamp.sec = 1
        msg.header.frame_id = 'odom'
        msg.child_frame_id = 'base_footprint'
        msg.pose.pose.orientation.w = 1.
        msg.pose.covariance[7] = .03
        msg.pose.pose.position.x = math.nan
        odom.publish(msg)
        msg.pose.pose.position.x = 1.
        odom.publish(msg)
        wait_for(lambda: poses)
        assert len(poses) == 1 and poses[0].pose.pose == msg.pose.pose
        cov = poses[0].pose.covariance
        assert cov[0] == .02**2 and cov[7] == .03 and cov[35] == .05**2
        assert poses[0].twist == msg.twist and poses[0].header == msg.header

        scan = LaserScan()
        scan.header.frame_id = 'laser'
        scan.range_min, scan.range_max = .1, 10.
        scan.angle_min, scan.angle_increment = -math.pi, math.pi/180
        scan.ranges, scan.intensities = [4.]*360, [10.]*360
        scan.ranges[0] = scan.ranges[359] = 2.
        scan.ranges[180] = 2.  # same depth, behind vehicle
        person = PersonInfo(is_tracked=True, confidence=.9)
        person.position.z = 2.
        detections = PersonInfoArray(persons=[person])
        detections.header.frame_id = 'ai_human_detection'

        def check(expect_mask=False, offset=0):
            scan.header.stamp.sec += 2
            detections.header.stamp.sec = scan.header.stamp.sec + offset
            fallback = scan.time_increment != 0
            if not fallback:
                scan.time_increment = .1/359
                imu = Imu()
                imu.header.frame_id = 'camera_gyro_optical_frame'
                imu.header.stamp.sec = scan.header.stamp.sec
                for i in range(22):
                    imu.header.stamp.nanosec = i * 5000000
                    gyro.publish(imu)
            people.publish(detections)
            time.sleep(.05)
            count = len(scans)
            lidar.publish(scan)
            wait_for(lambda: len(scans) > count and len(plain) > count)
            assert plain[-1].ranges == scan.ranges and plain[-1].intensities == scan.intensities
            assert (plain[-1].time_increment != 0) == fallback
            if not fallback:
                scan.time_increment = 0.
            result = scans[-1]
            if expect_mask:
                for i in (0, 359):
                    assert math.isinf(result.ranges[i]) and result.intensities[i] == 0
                    result.ranges[i], result.intensities[i] = scan.ranges[i], scan.intensities[i]
            # Compare at LaserScan's float32 wire precision.
            assert serialize_message(result) == serialize_message(plain[-1])

        check()  # missing TF
        tf = StaticTransformBroadcaster(node)
        ai, laser = TransformStamped(), TransformStamped()
        ai.header.frame_id = laser.header.frame_id = 'base_link'
        ai.child_frame_id, laser.child_frame_id = 'ai_human_detection', 'laser'
        q = ai.transform.rotation
        q.x, q.y, q.z, q.w = -.5, .5, -.5, .5
        laser.transform.rotation.z = 1.
        laser.transform.rotation.w = 0.
        tf.sendTransform([ai, laser])
        time.sleep(.3)
        check(True)
        check(offset=-1)
        check(offset=1)
        person.confidence = .1
        check()
        person.confidence = .9
        person.is_tracked = False
        check()
        person.is_tracked = True
        person.position.z = math.nan
        check()
        person.position.z = 2.
        scan.time_increment = .0001
        check()  # raw fallback
        scan.time_increment = 0.
        scan.angle_increment = .0001
        scan.ranges = [2.]*360
        check()  # reject a mask removing the whole scan
        print('RF2O covariance, TF, depth, wraparound, age, invalid detection and fallback checks passed')
    finally:
        if child.poll() is None:
            child.send_signal(signal.SIGINT)
            child.wait(timeout=5)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
