"""Exercise a fresh --gazebo dashboard in an isolated test world."""
import json
import time
from urllib.request import Request, urlopen

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.qos import DurabilityPolicy, QoSProfile
from visualization_msgs.msg import MarkerArray
from websockets.sync.client import connect
from gz.transport13 import Node
from gz.msgs10.empty_pb2 import Empty
from gz.msgs10.scene_pb2 import Scene
from gz.msgs10.pose_v_pb2 import Pose_V

URL = "http://127.0.0.1:18082"
gz = Node()
live = {}


def receive(msg):
    global live
    live = {p.name:p for p in msg.pose if p.name.startswith("wmd_")}


gz.subscribe(Pose_V, "/world/warehouse/pose/info", receive)
rclpy.init()
probe = rclpy.create_node("warehouse_smoke")
markers, poses = [], []
probe.create_subscription(MarkerArray, "/warehouse/static", markers.append,
                          QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
probe.create_subscription(PoseStamped, "/warehouse/forklift/pose", poses.append, 5)


def post(op, payload=None):
    data = json.dumps(payload).encode()
    req = Request(URL+"/api/"+op, data=data, headers={
        "Origin": URL, "Content-Type": "application/json"})
    return json.load(urlopen(req, timeout=3))


def snapshot():
    with connect(URL.replace('http:', 'ws:')+'/ws', origin=URL) as ws:
        return json.loads(ws.recv(timeout=3))


def check(expected):
    end = time.monotonic()+6
    while time.monotonic()<end:
        for _ in range(7):
            rclpy.spin_once(probe, timeout_sec=.005)
        ok, info = gz.request('/world/warehouse/scene/info', Empty(), Empty, Scene, 1000)
        if not ok:
            continue
        world = {m.name: m for m in info.model if m.name.startswith("wmd_")}
        current = live
        if not world.keys() <= current.keys():
            continue
        for name, model in world.items():
            model.pose.CopyFrom(current[name])
        if markers and poses and expected(world):
            return world
        time.sleep(.05)
    raise AssertionError((snapshot().get("warehouse"),len(poses),len(markers),[(k,v.position) for k,v in live.items()],
                          [(m.name,m.pose.position) for m in info.model]))


def edit(d):
    return post("scene", {"scene":d["scene"], "revision":d["revision"]})


initial = check(lambda w: len(w)==5 and len(markers[-1].markers)==5)
names = set(probe.get_node_names())
assert {"scene_manager_node", "mission_manager_node", "precision_landing_node"} <= names
assert "obstacle_simulator_node" not in names
for topic in ("/warehouse/static", "/warehouse/forklift/pose", "/warehouse/forklift/marker"):
    assert [p.node_name for p in probe.get_publishers_info_by_topic(topic)] == ["scene_manager_node"]
assert not any("/fmu/in/" in name for name,_ in probe.get_topic_names_and_types())
d=snapshot()
assert d['warehouse']=='gazebo',d
d["scene"]["speed"]=1.
d["scene"]["obstacles"].append(dict(kind="wall", x=7, y=8))
d=edit(d)
name="wmd_wall_4"
check(lambda w: name in w and w[name].pose.position.x==7 and len(markers[-1].markers)==6)
d["scene"]["obstacles"][-1].update(x=8,y=5)
d=edit(d)
check(lambda w: name in w and w[name].pose.position.x==8)
d["scene"]["obstacles"][-1]["turned"]=True
d=edit(d)
check(lambda w: name in w and w[name].link[0].visual[0].geometry.box.size.y==4)
d["scene"]["obstacles"][-1].update(turned=False,width=1.5,depth=.5,height=3.5,z=.5,angle=60.)
d=edit(d)
check(lambda w: name in w and w[name].link[0].visual[0].geometry.box.size.z==3.5
      and abs(w[name].pose.position.z-2.25)<.001 and abs(w[name].pose.orientation.z-.5)<.001
      and abs(markers[-1].markers[-1].pose.orientation.z-.5)<.001)
d["scene"]["obstacles"].pop()
d=edit(d)
check(lambda w: len(w)==5 and name not in w and len(markers[-1].markers)==5)
post("start")
check(lambda w: w["wmd_forklift"].pose.position.y>2 and poses[-1].pose.position.y>2)
post("pause")
stopped=snapshot()["truck"]
check(lambda w: abs(w["wmd_forklift"].pose.position.y-stopped)<.001
      and abs(poses[-1].pose.position.y-stopped)<.001)
time.sleep(.25)
assert snapshot()["truck"]==stopped
post("reset")
check(lambda w: w["wmd_forklift"].pose.position.y==1.5)
print("Gazebo + ROS warehouse OK, paused y =",stopped)
probe.destroy_node()
rclpy.shutdown()
