"""Read-only ROS graph discovery and adapters for the dashboard."""
import asyncio
import math
import time
from collections import deque
from typing import Literal

from fastapi import HTTPException
from pydantic import BaseModel, ConfigDict, Field, model_validator

PX = "px4_msgs/msg/VehicleLocalPosition"
STATUS = "px4_msgs/msg/VehicleStatus"
ODOM = "nav_msgs/msg/Odometry"
POSE = "geometry_msgs/msg/PoseStamped"
PATH = "nav_msgs/msg/Path"
BAT = "sensor_msgs/msg/BatteryState"
PXBAT = "px4_msgs/msg/BatteryStatus"
TYPES = {
    "position": [PX, ODOM, POSE],
    "status": [STATUS],
    "global_path": [PATH],
    "local_path": [PATH],
    "battery": [BAT, PXBAT],
    "camera": ["sensor_msgs/msg/Image", "sensor_msgs/msg/CompressedImage"],
    "cloud": ["sensor_msgs/msg/PointCloud2"],
    "target": [POSE],
}
TIMEOUT = dict(position=.3, status=1.5, global_path=10, local_path=2,
               battery=5, camera=2, cloud=2, target=1)


class Strict(BaseModel):
    model_config = ConfigDict(extra="forbid", strict=True)


class Binding(Strict):
    topic: str = Field(max_length=220, pattern=r"^(/[a-zA-Z_][a-zA-Z_0-9]*)+$")
    type: str


class Profile(Strict):
    version: Literal[1]
    frame: str = Field(pattern=r"^[a-zA-Z0-9_][a-zA-Z0-9_/.-]*$", max_length=100)
    bindings: dict[str, Binding]

    @model_validator(mode="after")
    def compatible(self):
        kinds = {}
        if "position" not in self.bindings:
            raise ValueError("position required")
        for key, value in self.bindings.items():
            if value.type not in TYPES.get(key, []):
                raise ValueError("unsupported binding")
            if kinds.setdefault(value.topic, value.type) != value.type:
                raise ValueError("conflicting topic types")
        return self


class Change(Strict):
    revision: int
    profile: Profile


def defaults(classes):
    if PX not in classes:
        return Profile(version=1, frame="odom", bindings={
            "position": Binding(topic="/odom", type=ODOM)})
    bindings = {}
    for key, name, kind in [("position","vehicle_local_position",PX),
                            ("status","vehicle_status",STATUS)]:
        version = getattr(classes[kind], "MESSAGE_VERSION", 0)
        topic = "/lab_x500/fmu/out/" + name + (f"_v{version}" if version else "")
        bindings[key] = Binding(topic=topic, type=kind)
    return Profile(version=1, frame="px4_local", bindings=bindings)


def xyz(p):
    values = [p.x, p.y, p.z]
    return values if all(map(math.isfinite, values)) else None


def convert(key, kind, msg, frame):
    if key in ("camera", "cloud"):
        return True
    if kind == STATUS:
        return msg.nav_state
    if key == "battery":
        level = msg.remaining if kind == PXBAT else msg.percentage
        return round(100*level, 1) if 0 <= level <= 1 else None
    if kind == PX:
        if not (msg.xy_valid and msg.z_valid and xyz(msg)):
            return None
        v = math.hypot(msg.vx, msg.vy, msg.vz)
        speed = v if msg.v_xy_valid and msg.v_z_valid and math.isfinite(v) else None
        return [msg.y, msg.x, -msg.z], speed
    if msg.header.frame_id != frame:
        return None
    if kind == PATH:
        points = []
        poses = msg.poses
        for pose in poses:
            if pose.header.frame_id not in ("", frame):
                return None
            point = xyz(pose.pose.position)
            if not point:
                return None
            points.append(point[:2])
        if len(points) > 300:
            return [points[round(i*(len(points)-1)/299)] for i in range(300)]
        return points
    if key == "target":
        return xyz(msg.pose.position)
    if kind == ODOM:
        pos = xyz(msg.pose.pose.position)
        vel = xyz(msg.twist.twist.linear)
        speed = math.hypot(*vel) if vel else None
        if speed is not None and not math.isfinite(speed):
            speed = None
    else:
        pos, speed = xyz(msg.pose.position), None
    return (pos, speed) if pos else None


class Feed:
    def __init__(self, key, binding, frame):
        self.key, self.binding, self.frame = key, binding, frame
        self.times = deque(maxlen=500)
        self.value = None

    def receive(self, msg):
        self.times.append(time.monotonic())
        self.value = convert(self.key, self.binding.type, msg, self.frame)

    def read(self, now):
        if not self.times:
            return None, {"state": "waiting", "hz": None}
        age = now-self.times[-1]
        while len(self.times)>2 and now-self.times[1]>2:
            self.times.popleft()
        duration = self.times[-1]-self.times[0]
        hz = round((len(self.times)-1)/duration, 1) if duration > 0 else None
        stale = age >= TIMEOUT[self.key]
        state = "stale" if stale else "invalid" if self.value is None else "ok"
        return (None if stale else self.value), dict(state=state, hz=0 if stale else hz)


class ReadOnly:
    def __init__(self, profile=None):
        import rclpy
        from rclpy.qos import qos_profile_sensor_data
        from rosidl_runtime_py.utilities import get_message
        self.classes = {}
        for kind in {k for kinds in TYPES.values() for k in kinds}:
            try:
                self.classes[kind] = get_message(kind)
            except (ImportError, AttributeError):
                continue
        self.ros = rclpy
        self.qos = qos_profile_sensor_data
        rclpy.init(args=[])
        self.node = rclpy.create_node("dashboard_bridge_node")
        self.spin_lock = asyncio.Lock()
        self.subs = []
        self.revision = 0
        self.apply(Change(revision=0, profile=profile or defaults(self.classes)))

    def graph(self):
        return dict(self.node.get_topic_names_and_types())

    def receiver(self, feed):
        loop = asyncio.get_running_loop()

        def receive(msg):
            # Keep all Feed reads and writes on the HTTP event loop.
            loop.call_soon_threadsafe(feed.receive, msg)
        return receive

    async def reconfigure(self, edit):
        # Never destroy subscriptions while the executor is waiting on them.
        async with self.spin_lock:
            self.apply(edit)

    def apply(self, edit):
        if edit.revision != self.revision:
            raise HTTPException(409, "其他分頁已變更設定，請重新掃描")
        graph = self.graph()
        feeds = {}
        for key, b in edit.profile.bindings.items():
            if b.type not in self.classes:
                raise HTTPException(422, f"本機缺少 {b.type}")
            if any(k != b.type for k in graph.get(b.topic, [])):
                raise HTTPException(422, f"{b.topic} 訊息型別衝突")
            feeds[key] = Feed(key, b, edit.profile.frame)
        new = []
        try:
            for key, feed in feeds.items():
                b = feed.binding
                new.append(self.node.create_subscription(
                    self.classes[b.type], b.topic, self.receiver(feed), self.qos,
                    raw=key in ("camera", "cloud")))
        except Exception as exc:
            for sub in new:
                self.node.destroy_subscription(sub)
            raise HTTPException(422, "無法建立訂閱，保留原設定") from exc
        for sub in self.subs:
            self.node.destroy_subscription(sub)
        self.subs, self.feeds = new, feeds
        self.profile = edit.profile
        self.revision += 1

    async def spin(self):
        from rclpy.executors import SingleThreadedExecutor
        executor = SingleThreadedExecutor()
        executor.add_node(self.node)
        try:
            while True:
                async with self.spin_lock:
                    # DDS wakes on data. Bound the wait for reconfiguration and exit.
                    wait = asyncio.create_task(asyncio.to_thread(executor.spin_once, timeout_sec=.1))
                    try:
                        await asyncio.shield(wait)
                    except asyncio.CancelledError:
                        await wait
                        raise
        finally:
            executor.shutdown()

    def snapshot(self):
        now = time.monotonic()
        values, health = {}, {}
        for key, feed in self.feeds.items():
            values[key], health[key] = feed.read(now)
        pos, speed = values["position"] or (None, None)
        return dict(source="ros", pos=pos, speed=speed, nav=values.get("status"),
                    battery=values.get("battery"), target=values.get("target"),
                    global_path=values.get("global_path") or [],
                    local_path=values.get("local_path") or [],
                    health=health, frame=self.profile.frame, revision=self.revision)
