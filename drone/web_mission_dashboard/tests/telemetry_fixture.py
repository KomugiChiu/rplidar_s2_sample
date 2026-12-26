"""Synthetic ROS graph for tests/topics.cjs, only in an isolated test domain."""
import os
import rclpy
from nav_msgs.msg import Path, Odometry
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import BatteryState, Image, PointCloud2

assert os.environ["ROS_DOMAIN_ID"] == "107"
assert os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] == "LOCALHOST"
rclpy.init()
node = rclpy.create_node("topic_test_fixture")
odom = Odometry()
odom.header.frame_id = "odom"
odom.pose.pose.position.x = 4.
odom.pose.pose.position.y = 6.
odom.pose.pose.position.z = 1.25
odom.twist.twist.linear.x = 0.75
target = PoseStamped()
target.header.frame_id = "odom"
target.pose.position.x = 10.
target.pose.position.y = 2.
waypoints = Path()
waypoints.header.frame_id = "odom"
waypoints.poses = [PoseStamped(),target]
pairs = []
for topic, msg in [("/odom",odom),("/landing/target",target),("/plan",waypoints),
                   ("/local_plan",waypoints),("/battery",BatteryState(percentage=.75)),
                   ("/camera/image_raw",Image()),("/points",PointCloud2())]:
    pairs.append((node.create_publisher(type(msg), topic, 5),msg))


def publish():
    for pub, msg in pairs:
        pub.publish(msg)


node.create_timer(.05, publish)
rclpy.spin(node)
