"""Read-only discovery using a node owned by the current dashboard mode."""
import asyncio
from collections import Counter, defaultdict
import time

from topics import Binding, Feed, ODOM


def full_name(namespace, name):
    return namespace.rstrip("/") + "/" + name


class Discovery:
    """Only query QoS for changed endpoints, with periodic refresh for same-name restarts."""
    def __init__(self):
        self.cache = {}

    def scan(self, node):
        from rclpy.node import NodeNameNonExistentError

        rows = {}
        signatures = defaultdict(list)
        counts = Counter(node.get_node_names_and_namespaces())
        for (name, namespace), count in sorted(counts.items()):
            try:
                services = node.get_service_names_and_types_by_node(name, namespace)
                pubs = node.get_publisher_names_and_types_by_node(name, namespace)
                subs = node.get_subscriber_names_and_types_by_node(name, namespace)
            except NodeNameNonExistentError:
                continue
            key = full_name(namespace, name)
            rows[key] = dict(name=key, count=count, publishers=[], subscribers=[],
                             services=sorted(services))
            for role, ports in (("publishers", pubs), ("subscribers", subs)):
                for topic, kinds in ports:
                    signatures[role, topic].append((key, count, sorted(kinds)))

        now = time.monotonic()
        cache = {}
        for (role, topic), signature in sorted(signatures.items()):
            previous, expires, ports = self.cache.get((role, topic), (None, 0, []))
            if signature != previous or now >= expires:
                lookup = (node.get_publishers_info_by_topic if role == "publishers"
                          else node.get_subscriptions_info_by_topic)
                ports = []
                for endpoint in lookup(topic):
                    key = full_name(endpoint.node_namespace, endpoint.node_name)
                    qos = endpoint.qos_profile
                    ports.append((key, dict(topic=topic, type=endpoint.topic_type,
                                            reliability=qos.reliability.name,
                                            durability=qos.durability.name)))
                expires = now + 30
            # Avoid caching inconsistent results during DDS discovery.
            if {(key,p["type"]) for key,p in ports} == {
                    (key,kind) for key,_,kinds in signature for kind in kinds}:
                cache[role, topic] = signature, expires, ports
            for key, port in ports:
                if key in rows:
                    rows[key][role].append(port)
        self.cache = cache
        return list(rows.values())


class NodeManager:
    def __init__(self, source, mode):
        self.mode = mode
        self.source = source
        self.lock = asyncio.Lock()
        self.rows = None
        self.discovery = Discovery()
        self.revision = 0
        if mode == "ros":
            self.node = source.node
        elif mode != "demo":
            from nav_msgs.msg import Odometry
            from rclpy.qos import qos_profile_sensor_data
            self.node = source.manager
            binding = Binding(topic="/warehouse/odom", type=ODOM)
            self.odom = Feed("position", binding, "warehouse")
            self.monitor = self.node.create_subscription(
                Odometry, binding.topic, self.odom.receive, qos_profile_sensor_data)

    async def snapshot(self):
        if self.mode == "demo":
            return dict(mode="demo", nodes=[], observations=[])
        async with self.lock:
            if self.rows is None or time.monotonic()-self.scanned >= 2:
                rows = await asyncio.to_thread(self.discovery.scan, self.node)
                if self.rows != rows:
                    self.rows = rows
                    self.revision += 1
                self.scanned = time.monotonic()
            now = time.monotonic()
            feeds = self.source.feeds.values() if self.mode == "ros" else [self.odom]
            observations = [dict(topic=f.binding.topic, type=f.binding.type, **f.read(now)[1])
                            for f in feeds]
            return dict(mode=self.mode, observer=self.node.get_fully_qualified_name(),
                        revision=self.revision, nodes=self.rows, observations=observations)
