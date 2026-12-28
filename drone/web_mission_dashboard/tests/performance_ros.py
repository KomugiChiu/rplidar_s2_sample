"""Run from dashboard root with Jazzy in unused LOCALHOST domain 154."""
import os
from array import array
import struct
import subprocess
import sys
import tempfile
import time
from pathlib import Path
from contextlib import ExitStack

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, OccupancyGrid
from sensor_msgs.msg import Image, Imu, LaserScan, PointCloud2, PointField, BatteryState
from diagnostic_msgs.msg import DiagnosticArray
from topics import Profile, TYPES, Binding
from camera_relay import CameraRelay

assert os.environ["ROS_DOMAIN_ID"] == "154"
assert os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] == "LOCALHOST"
rclpy.init()
node = rclpy.create_node("perf_fixture")
image = Image(width=320,height=240,step=960,encoding="rgb8",data=bytes([60,180,120])*(320*240))
depth = Image(width=8,height=8,step=16,encoding="16UC1",data=bytes([0,8])*64)
cloud = PointCloud2(width=512,height=1,point_step=12,row_step=512*12,
                     fields=[PointField(name=k,offset=i*4,datatype=7,count=1)
                             for i,k in enumerate("xyz")],
                     data=struct.pack("fff",1.,2.,3.)*512)
scan = LaserScan(angle_min=0.,angle_increment=.02, range_min=.2,range_max=8.,ranges=[2.]*315)
odom = Odometry()
odom.header.frame_id = "odom"
msgs = dict(camera=image,depth=depth,cloud=cloud,position=odom,scan=scan,imu=Imu(),
            battery=BatteryState(percentage=.5),map=OccupancyGrid(), diagnostics=DiagnosticArray(),
            target=PoseStamped())
pubs = {k:node.create_publisher(type(msg),"/camera/image_raw" if k=="camera" else "/perf/"+k,5) for k,msg in msgs.items()}
profile = Profile(version=1,frame="odom",bindings={
    k:dict(topic=pub.topic_name,type=TYPES[k][1 if k=="position" else 0]) for k,pub in pubs.items()})


relay = CameraRelay()
executor = rclpy.executors.SingleThreadedExecutor()
executor.add_node(node)
executor.add_node(relay)
profile.bindings["camera"] = Binding(topic=relay.output.topic_name,type=TYPES["camera"][1])


def publish():
    image.data[:960*20] = array("B", [(image.data[0]+20)%256])*(960*20)
    for key,pub in pubs.items():
        pub.publish(msgs[key])


def wait_for(keys):
    for _ in range(160):
        counts = {k:p.get_subscription_count() for k,p in pubs.items()}
        if all(n==int(k in keys) for k,n in counts.items()):
            return
        executor.spin_once(timeout_sec=.05)
    raise AssertionError((counts,keys))


node.create_timer(.05,publish)
with tempfile.TemporaryDirectory() as tmp, ExitStack() as cleanup:
    cleanup.callback(rclpy.try_shutdown)
    cleanup.callback(node.destroy_node)
    cleanup.callback(relay.destroy_node)
    cleanup.callback(executor.shutdown)
    path = Path(tmp)/"profile.json"
    path.write_text(profile.model_dump_json())
    server = subprocess.Popen([sys.executable,"server.py","--port","18154","--ros","--profile",str(path)])
    cleanup.callback(server.wait,timeout=10)
    cleanup.callback(server.terminate)
    wait_for({"battery","position"})
    observed = False
    test = subprocess.Popen(["node","tests/performance_ros.cjs",str(server.pid)])
    cleanup.callback(test.terminate)
    deadline = time.monotonic()+70
    while test.poll() is None:
        assert time.monotonic()<deadline
        executor.spin_once(timeout_sec=.05)
        count = pubs["camera"].get_subscription_count()
        assert count <= 1 and relay.output.get_subscription_count() <= 1, count
        observed |= count == 1
    assert test.returncode == 0 and observed
    wait_for({"battery","position"})
    print("DDS endpoints verified: only two core topics remain")
