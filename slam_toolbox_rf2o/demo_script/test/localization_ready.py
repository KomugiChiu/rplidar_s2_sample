"""Run after sourcing Jazzy, using a dedicated, local-only DDS domain."""
import os
from pathlib import Path
import subprocess
import sys
import time

import rclpy
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.qos import QoSProfile, DurabilityPolicy
from sensor_msgs.msg import Image, Imu, LaserScan
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster

if os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE') != 'LOCALHOST' or not os.environ.get('ROS_DOMAIN_ID'):
    sys.exit('Use a dedicated ROS_DOMAIN_ID and ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST')
check = Path(__file__).resolve().parents[1] / 'scripts/check_demo_ready.py'


def verify(name, expected, active=True):
    node = rclpy.create_node(name)
    def get_state(request, response):
        response.current_state.id = State.PRIMARY_STATE_ACTIVE if active else State.PRIMARY_STATE_INACTIVE
        return response
    for service in ('controller_server', 'planner_server', 'bt_navigator', 'velocity_smoother', 'collision_monitor'):
        node.create_service(GetState, f'/{service}/get_state', get_state)
    frames = StaticTransformBroadcaster(node)
    transforms = []
    for child in ['base_link', 'laser']:
        t = TransformStamped()
        t.header.frame_id = 'map'
        t.child_frame_id = child
        t.transform.rotation.w = 1.
        transforms.append(t)
    frames.sendTransform(transforms)
    grid = OccupancyGrid()
    grid.info.width = grid.info.height = 1
    grid.data = [0]
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    map_pub = node.create_publisher(OccupancyGrid, '/map', qos)
    map_pub.publish(grid)
    scan = LaserScan(ranges=[1.])
    scan.header.frame_id = 'laser'
    image = Image(width=1, height=1, data=[1])
    streams = {
        '/scan': scan, '/odom_rf2o': Odometry(), '/odometry/filtered': Odometry(),
        '/camera/camera/gyro/sample': Imu(), '/camera/camera/color/image_raw': image,
        '/camera/camera/aligned_depth_to_color/image_raw': image,
    }
    pubs = [(node.create_publisher(type(msg), topic, 5), msg) for topic, msg in streams.items()]
    child = subprocess.Popen([sys.executable, str(check), '--localization', '--timeout', '4'],
                             env=dict(os.environ, START_AI='0'), stdout=subprocess.PIPE, text=True)
    try:
        deadline = time.monotonic() + 10
        while child.poll() is None and time.monotonic() < deadline:
            for pub, msg in pubs:
                msg.header.stamp = node.get_clock().now().to_msg()
                pub.publish(msg)
            rclpy.spin_once(node, timeout_sec=0.05)
        output, _ = child.communicate(timeout=1)
        assert child.returncode == expected and 'OK TF map' in ' '.join(output.split()), output
        assert ('OK slam_toolbox' if name == 'slam_toolbox' else 'missing slam_toolbox') in output, output
        assert ('Nav2 lifecycle: OK active' in output) == active, output
        print(f'{name} map provider, active={active}: exit {child.returncode} as expected')
    finally:
        if child.poll() is None:
            child.kill()
            child.wait()
        node.destroy_node()


rclpy.init()
try:
    verify('unrelated_map_server', 2)
    verify('slam_toolbox', 2, False)
    verify('slam_toolbox', 0)
finally:
    rclpy.shutdown()
