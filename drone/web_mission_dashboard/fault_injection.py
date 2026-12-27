"""Synthetic fault fixture. No forwarding, control publishers or live-node manipulation."""
import os
import time
import signal
from threading import Event
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions


class FaultInjection(Node):
    def __init__(self):
        super().__init__("fault_injection_node")
        self.pub = self.create_publisher(Odometry, "/warehouse/test/odom", 5)
        self.start = time.monotonic()
        self.create_timer(.05, self.step)

    def step(self):
        phase = (time.monotonic()-self.start) % 6
        if 2 <= phase < 3:
            return
        msg = Odometry()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "invalid" if 4 <= phase < 5 else "warehouse"
        msg.pose.pose.orientation.w = 1.
        self.pub.publish(msg)


if __name__ == "__main__":
    if (os.getenv("ROS_AUTOMATIC_DISCOVERY_RANGE") != "LOCALHOST" or
            os.getenv("ROS_DOMAIN_ID") != "107"):
        raise SystemExit("Use isolated LOCALHOST test domain 107")
    # Finish the current callback before destroying the ROS context.
    stop = Event()
    signal.signal(signal.SIGTERM, lambda *_: stop.set())
    signal.signal(signal.SIGINT, lambda *_: stop.set())
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = FaultInjection()
    try:
        while rclpy.ok() and not stop.is_set():
            rclpy.spin_once(node, timeout_sec=.1)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
