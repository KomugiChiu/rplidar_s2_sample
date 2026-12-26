"""ROS 2 simulation nodes composed with the demo so the planner and the scene share one clock."""
import asyncio
import math
from dataclasses import dataclass

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from visualization_msgs.msg import Marker, MarkerArray

from mission import Forklift
from mission_nodes import MissionManager, PrecisionLanding

HEIGHT = {"wall": 3., "rack": 2.5, "box": 1., "forklift": 2.1}
RGB = {"wall": (.45,.54,.64), "rack": (.12,.36,.61),
       "box": (.7,.44,.18), "forklift": (1.,.45,.04)}


@dataclass(frozen=True)
class Model:
    name: str
    kind: str
    x: float
    y: float
    w: float
    d: float
    height: float | None = None
    base: float = 0.
    angle: float = 0.

    @property
    def z(self):
        return self.base+(self.height or HEIGHT[self.kind])/2

    def marker(self, stamp, index):
        m = Marker()
        m.header.frame_id = "warehouse"
        m.header.stamp = stamp
        m.ns, m.id, m.type = "warehouse", index, Marker.CUBE
        m.pose.position.x, m.pose.position.y, m.pose.position.z = self.x, self.y, self.z
        m.pose.orientation.w = math.cos(math.radians(self.angle)/2)
        m.pose.orientation.z = math.sin(math.radians(self.angle)/2)
        m.scale.x, m.scale.y, m.scale.z = self.w, self.d, 2*(self.z-self.base)
        m.color.r, m.color.g, m.color.b = RGB[self.kind]
        m.color.a = 1.
        return m


class ForkliftMarkers:
    def __init__(self, node):
        self.motion = Forklift()
        self.pose_pub = node.create_publisher(PoseStamped, "/warehouse/forklift/pose", 5)
        self.marker_pub = node.create_publisher(Marker, "/warehouse/forklift/marker", 5)

    def publish(self, stamp):
        model = Model("wmd_forklift", "forklift", 11., self.motion.y, 1.5, 2.5)
        m = model.marker(stamp, 100)
        self.marker_pub.publish(m)
        self.pose_pub.publish(PoseStamped(header=m.header, pose=m.pose))
        return model


class SceneManager(Node):
    def __init__(self):
        super().__init__("scene_manager_node")
        self.forklift = ForkliftMarkers(self)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(MarkerArray, "/warehouse/static", qos)
        self.revision = -1
        self.models = []

    def publish(self, demo):
        stamp = self.get_clock().now().to_msg()
        if self.revision != demo.revision:
            models = []
            for i, o in enumerate(demo.scene.obstacles):
                if o.kind == "zone":
                    continue
                models.append(Model(f"wmd_{o.kind}_{i}", o.kind, o.x, o.y, *o.dimensions(), o.height, o.z, o.angle))
            clear = Marker(action=Marker.DELETEALL)
            clear.header.frame_id = "warehouse"
            clear.header.stamp = stamp
            self.pub.publish(MarkerArray(markers=[
                clear, *(m.marker(stamp,i) for i,m in enumerate(models))]))
            self.models, self.revision = models, demo.revision
        return [*self.models, self.forklift.publish(stamp)]


class Warehouse:
    def __init__(self, gazebo=False):
        self.mirror = None
        if gazebo:
            from warehouse_gz import Mirror
            self.mirror = Mirror()
        rclpy.init(args=[])
        self.manager = SceneManager()
        self.mission = MissionManager(self.manager.forklift.motion)
        self.landing = PrecisionLanding()
        self.nodes = (self.manager, self.mission, self.landing)
        self.executor = SingleThreadedExecutor()
        for node in self.nodes:
            self.executor.add_node(node)
        self.status = "connecting" if gazebo else "ros"
        self.desired = self.manager.publish(self.mission.demo)

    def snapshot(self):
        return dict(self.mission.demo.snapshot(), warehouse=self.status)

    def action(self, op):
        self.mission.action(op)

    def edit(self, edit):
        self.mission.demo.edit(edit)

    async def sync(self):
        while True:
            try:
                await asyncio.to_thread(self.mirror.sync, self.desired)
                self.status = "gazebo"
            except RuntimeError as error:
                self.status = "offline"
                self.manager.get_logger().warning(str(error), throttle_duration_sec=5)
                await asyncio.sleep(1)
            await asyncio.sleep(.05)

    async def spin(self):
        task = asyncio.create_task(self.sync()) if self.mirror else None
        try:
            while rclpy.ok():
                for _ in range(4):
                    self.executor.spin_once(timeout_sec=0)
                self.mission.update()
                self.desired = self.manager.publish(self.mission.demo)
                await asyncio.sleep(.05)
        finally:
            if task:
                task.cancel()
                await asyncio.gather(task, return_exceptions=True)

    def close(self):
        self.executor.shutdown()
        for node in self.nodes:
            node.destroy_node()
        rclpy.try_shutdown()
