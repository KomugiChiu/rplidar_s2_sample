"""Read-only demo odometry health + bounded in-memory benchmark."""
import math
import time
import signal
from threading import Event
from dataclasses import dataclass

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import qos_profile_sensor_data


@dataclass
class Benchmark:
    samples: int = 0
    invalid: int = 0
    outages: int = 0
    max_gap: float = 0.


class Health:
    def __init__(self):
        self.last = None
        self.valid = False
        self.stats = Benchmark()
        self.stale = False

    def check(self, now):
        if self.last is None:
            return "waiting"
        if now-self.last >= .30:
            if not self.stale:
                self.stats.outages += 1
                self.stale = True
            return "stale"
        return "ok" if self.valid else "invalid"

    def receive(self, now, valid):
        self.check(now)
        if self.last is not None:
            self.stats.max_gap = max(self.stats.max_gap, now-self.last)
        self.last, self.valid, self.stale = now, valid, False
        self.stats.samples += 1
        self.stats.invalid += int(not valid)


class SafetyMonitor(Node):
    def __init__(self):
        super().__init__("safety_monitor_node")
        self.health = Health()
        self.create_subscription(Odometry, "/warehouse/odom", self.receive, qos_profile_sensor_data)
        self.output = self.create_publisher(DiagnosticArray, "/warehouse/safety", 5)
        self.create_timer(.05, self.report)

    def receive(self, msg):
        p = msg.pose.pose.position
        valid = msg.header.frame_id == "warehouse" and all(map(math.isfinite, (p.x,p.y,p.z)))
        self.health.receive(time.monotonic(), valid)

    def report(self):
        state = self.health.check(time.monotonic())
        msg = DiagnosticArray()
        msg.header.stamp = self.get_clock().now().to_msg()
        levels = {"waiting": 1, "ok": 0, "invalid": 2, "stale": 3}
        status = DiagnosticStatus(name="warehouse/odom", message=state,
                                  level=bytes([levels[state]]), hardware_id="demo")
        status.values = [KeyValue(key=k, value=str(v)) for k,v in vars(self.health.stats).items()]
        msg.status = [status]
        self.output.publish(msg)


if __name__ == "__main__":
    # Finish the current callback before destroying the ROS context.
    stop = Event()
    signal.signal(signal.SIGTERM, lambda *_: stop.set())
    signal.signal(signal.SIGINT, lambda *_: stop.set())
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = SafetyMonitor()
    try:
        while rclpy.ok() and not stop.is_set():
            rclpy.spin_once(node, timeout_sec=.1)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
