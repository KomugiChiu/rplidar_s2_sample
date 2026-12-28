"""Read-only ROS graph discovery and adapters for the dashboard."""
import asyncio
import math
import time
from collections import deque
from typing import Literal

from fastapi import HTTPException
from pydantic import BaseModel, ConfigDict, Field, model_validator

from previews import preview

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
    "scan": ["sensor_msgs/msg/LaserScan"],
    "depth": ["sensor_msgs/msg/Image"],
    "imu": ["sensor_msgs/msg/Imu"],
    "map": ["nav_msgs/msg/OccupancyGrid"],
    "diagnostics": ["diagnostic_msgs/msg/DiagnosticArray"],
}
TIMEOUT = dict(position=.3, status=1.5, global_path=10, local_path=2,
               battery=5, camera=2, cloud=2, target=1,
               scan=1, depth=2, imu=1, map=60, diagnostics=5)
CORE = {"position", "battery", "status"}
OPTIONAL = TYPES.keys() - CORE
SENSORS = OPTIONAL - {"global_path", "local_path", "target"}
GRACE = 3.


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
    if key in SENSORS:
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
        self.sample = None
        self.sample_time = -math.inf
        self.rate = 0

    def receive(self, msg):
        self.times.append(time.monotonic())
        self.value = convert(self.key, self.binding.type, msg, self.frame)
        if self.key in SENSORS and self.rate and self.times[-1]-self.sample_time >= 1/self.rate:
            self.sample = preview(self.key, msg)
            self.sample_time = self.times[-1]
            if self.key == "imu":
                # Preserve identical samples in the trend even when delta encoding.
                self.sample["time"] = self.sample_time

    def set_rate(self, hz):
        self.rate = hz
        if not hz:
            self.sample = None
            self.sample_time = -math.inf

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
        self.subs = {}
        self.feeds = {}
        self.viewers = {}
        self.expires = {}
        self.revision = 0
        self.apply(Change(revision=0, profile=profile or defaults(self.classes)))

    def graph(self):
        return dict(self.node.get_topic_names_and_types())

    def receiver(self, topic, token):
        loop = asyncio.get_running_loop()

        def dispatch(msg):
            # Ignore callbacks queued before a profile switch or delayed removal.
            if self.subs.get(topic, (None,))[0] is token:
                for feed in self.feeds.values():
                    if feed.binding.topic == topic:
                        feed.receive(msg)

        def receive(msg):
            loop.call_soon_threadsafe(dispatch, msg)
        return receive

    async def reconfigure(self, edit):
        async with self.spin_lock:
            self.apply(edit)

    def apply(self, edit):
        if edit.revision != self.revision:
            raise HTTPException(409, "其他分頁已變更設定，請重新掃描")
        graph = self.graph()
        for b in edit.profile.bindings.values():
            if b.type not in self.classes:
                raise HTTPException(422, f"本機缺少 {b.type}")
            if any(k != b.type for k in graph.get(b.topic, [])):
                raise HTTPException(422, f"{b.topic} 訊息型別衝突")
        self.sync(edit.profile, reset=True)
        self.profile = edit.profile
        self.revision += 1

    def demand(self, key):
        return max((hz for keys, hz in self.viewers.values() if key in keys), default=0)

    def counts(self):
        return {key:sum(key in keys for keys, _ in self.viewers.values())
                for key in self.profile.bindings if key in OPTIONAL}

    async def watch(self, owner, keys, rate):
        async with self.spin_lock:
            old = self.viewers.get(owner)
            self.viewers[owner] = (keys, rate)
            try:
                self.sync(self.profile)
            except Exception:
                if old is None:
                    del self.viewers[owner]
                else:
                    self.viewers[owner] = old
                raise

    def forget(self, owner):
        # Called even on cancellation. Leave DDS removal to the next locked sync.
        self.viewers.pop(owner, None)
        for key, feed in self.feeds.items():
            if key in CORE:
                continue
            feed.set_rate(self.demand(key))
            if not feed.rate:
                self.expires.setdefault(key, time.monotonic()+GRACE)

    def sync(self, profile, reset=False):
        now = time.monotonic()
        feeds, rates, expires = {}, {}, {}
        for key, b in profile.bindings.items():
            rate = self.demand(key)
            if key not in CORE and not rate:
                if reset or key not in self.feeds:
                    continue
                deadline = self.expires.get(key, now+GRACE)
                if deadline <= now:
                    continue
                expires[key] = deadline
            rates[key] = rate
            feeds[key] = (self.feeds[key] if not reset and key in self.feeds else
                          Feed(key, b, profile.frame))

        # One physical subscription per topic, including aliases in the profile.
        new = {}
        try:
            for feed in feeds.values():
                b = feed.binding
                if b.topic in new:
                    continue
                if not reset and b.topic in self.subs:
                    new[b.topic] = self.subs[b.topic]
                    continue
                token = object()
                sub = self.node.create_subscription(
                    self.classes[b.type], b.topic, self.receiver(b.topic, token), self.qos)
                new[b.topic] = (token, sub)
        except Exception as exc:
            for topic, pair in new.items():
                if self.subs.get(topic) is not pair:
                    self.node.destroy_subscription(pair[1])
            raise HTTPException(422, "無法建立訂閱，保留原設定") from exc
        for topic, pair in self.subs.items():
            if new.get(topic) is not pair:
                self.node.destroy_subscription(pair[1])
        for key, feed in feeds.items():
            feed.set_rate(rates[key])
        self.subs, self.feeds, self.expires = new, feeds, expires

    async def spin(self):
        from rclpy.executors import SingleThreadedExecutor
        executor = SingleThreadedExecutor()
        executor.add_node(self.node)
        try:
            while True:
                async with self.spin_lock:
                    if self.expires and min(self.expires.values()) <= time.monotonic():
                        self.sync(self.profile)
                    # DDS wakes on data. Bound the wait for reconfiguration and exit.
                    wait = asyncio.create_task(asyncio.to_thread(executor.spin_once, timeout_sec=.1))
                    try:
                        await asyncio.shield(wait)
                    except asyncio.CancelledError:
                        await wait
                        raise
        finally:
            executor.shutdown()

    def snapshot(self, keys=None):
        if keys is None:
            keys = self.feeds.keys() - self.expires.keys()
        now = time.monotonic()
        values, health = {}, {}
        for key in self.profile.bindings:
            if key in CORE or key in keys:
                values[key], health[key] = self.feeds[key].read(now)
            else:
                health[key] = dict(state="off", hz=None)
        pos, speed = values["position"] or (None, None)
        return dict(source="ros", pos=pos, speed=speed, nav=values.get("status"),
                    battery=values.get("battery"), target=values.get("target"),
                    global_path=values.get("global_path") or [],
                    local_path=values.get("local_path") or [],
                    health=health, frame=self.profile.frame, revision=self.revision)
