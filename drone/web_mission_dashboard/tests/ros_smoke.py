"""Run only in isolated localhost domain 107 with a separate --ros server."""
import json
import os
import time
from urllib.request import Request, urlopen
from urllib.error import HTTPError
import rclpy
from rclpy.qos import qos_profile_sensor_data
from px4_msgs.msg import VehicleLocalPosition, VehicleStatus
from websockets.sync.client import connect

assert os.getenv("ROS_DOMAIN_ID") == "107"
assert os.getenv("ROS_AUTOMATIC_DISCOVERY_RANGE") == "LOCALHOST"
origin = "http://127.0.0.1:18081"
try:
    urlopen(Request(origin+"/api/start", method="POST", headers={"Origin":origin}))
    raise AssertionError("ROS must reject commands")
except HTTPError as error:
    assert error.code == 403
rclpy.init()
n = rclpy.create_node("synthetic_telemetry")


def publisher(cls, name):
    v = getattr(cls, "MESSAGE_VERSION", 0)
    topic = "/lab_x500/fmu/out/"+name+(f"_v{v}" if v else "")
    return n.create_publisher(cls, topic, qos_profile_sensor_data)


pos = publisher(VehicleLocalPosition, "vehicle_local_position")
nav = publisher(VehicleStatus, "vehicle_status")
with connect("ws://127.0.0.1:18081/ws", origin=origin) as ws:
    for _ in range(50):
        pos.publish(VehicleLocalPosition(x=3., y=2., z=-5., vx=3., vy=4.,
                    xy_valid=True,z_valid=True,v_xy_valid=True,v_z_valid=True))
        nav.publish(VehicleStatus(nav_state=14))
        d = json.loads(ws.recv(timeout=2))
        if d["pos"] and d["nav"] == 14:
            break
    assert "dashboard_bridge_node" in n.get_node_names()
    assert d["pos"] == [2,3,5] and d["speed"] == 5 and d["nav"] == 14, d
    for _ in range(20):
        d = json.loads(ws.recv(timeout=2))
    assert d["pos"] is None and d["nav"] is None and d["speed"] is None
n.destroy_node()
rclpy.shutdown()
print("ROS OK")
