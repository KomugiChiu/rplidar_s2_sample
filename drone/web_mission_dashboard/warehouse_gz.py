"""One-way mirror into the dedicated Harmonic warehouse world."""
import time
import math
from gz.transport13 import Node
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.empty_pb2 import Empty
from gz.msgs10.entity_factory_pb2 import EntityFactory
from gz.msgs10.entity_pb2 import Entity
from gz.msgs10.pose_pb2 import Pose
from gz.msgs10.scene_pb2 import Scene

from warehouse_nodes import RGB


def sdf(m):
    size = f"{m.w} {m.d} {2*(m.z-m.base)}"
    shape = f"<geometry><box><size>{size}</size></box></geometry>"
    rgb = " ".join(map(str, RGB[m.kind]))+" 1"
    return f"""<sdf version="1.9"><model name="{m.name}">
    <static>true</static><link name="body">
    <collision name="collision">{shape}</collision>
    <visual name="surface">{shape}<material><ambient>{rgb}</ambient>
    <diffuse>{rgb}</diffuse></material></visual></link></model></sdf>"""


class Mirror:
    def __init__(self):
        self.node = Node()
        self.last = {}
        self.check_at = 0.

    def request(self, service, req, reply=Boolean):
        ok, response = self.node.request("/world/warehouse/"+service,
                                         req, type(req), reply, 800)
        if not ok or (reply is Boolean and not response.data):
            self.check_at = 0.
            raise RuntimeError(f"Gazebo warehouse {service} unavailable or rejected")
        return response

    def sync(self, models):
        desired = {m.name: m for m in models}
        if time.monotonic() >= self.check_at:
            scene = self.request("scene/info", Empty(), Scene)
            known = {m.name: m for m in scene.model if m.name.startswith("wmd_")}
            # Dedicated world reserves wmd_ for this application. Rebuild stale geometry.
            self.last = {name: self.last.get(name) for name in known}
            self.check_at = time.monotonic()+1.
        for name, old in list(self.last.items()):
            m = desired.get(name)
            if not m or not old or (old.w,old.d,old.height) != (m.w,m.d,m.height):
                self.request("remove/blocking", Entity(name=name, type=Entity.MODEL))
                del self.last[name]
        for name, m in desired.items():
            if self.last.get(name) == m:
                continue
            pose = Pose(name=name)
            pose.position.x, pose.position.y, pose.position.z = m.x, m.y, m.z
            pose.orientation.w = math.cos(math.radians(m.angle)/2)
            pose.orientation.z = math.sin(math.radians(m.angle)/2)
            if name not in self.last:
                self.request("create/blocking", EntityFactory(name=name, sdf=sdf(m), pose=pose))
            else:
                self.request("set_pose/blocking", pose)
            self.last[name] = m
