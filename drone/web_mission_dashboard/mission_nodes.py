"""Mission lifecycle and an independent landing gate for the synthetic warehouse."""
import math
import time

from geometry_msgs.msg import Vector3Stamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import String

from mission import Demo, POINTS, STAGES

ERROR = "/warehouse/landing/error"
REPLY = "/warehouse/landing/approved"
FRAME = "warehouse"


def aligned(error):
    """Synthetic ENU error in metres. No actuator or flight-controller output."""
    v = error.vector
    return (error.header.frame_id == FRAME and math.isfinite(v.z) and v.z > 0
            and math.hypot(v.x, v.y) <= .10)


class PrecisionLanding(Node):
    def __init__(self):
        super().__init__("precision_landing_node")
        self.approved = self.create_publisher(Vector3Stamped, REPLY, 1)
        self.create_subscription(Vector3Stamped, ERROR, self.check, 1)

    def check(self, error):
        if aligned(error):
            self.approved.publish(error)


class MissionManager(Node):
    def __init__(self, forklift):
        super().__init__("mission_manager_node")
        self.demo = Demo(forklift=forklift, landing_gate=self.consume)
        self.status = self.create_publisher(String, "/warehouse/mission/status", 5)
        self.phase = self.create_publisher(String, "/warehouse/mission/phase", 5)
        self.odom = self.create_publisher(Odometry, "/warehouse/odom", 5)
        self.errors = self.create_publisher(Vector3Stamped, ERROR, 1)
        self.create_subscription(Vector3Stamped, REPLY, self.on_reply, 1)
        self.clear()

    def clear(self):
        self.pending = None
        self.accepted = False
        self.sent = 0.

    def on_reply(self, msg):
        if self.pending is not None and msg == self.pending:
            self.accepted = True

    def consume(self):
        # One approval allows only one bounded demo integration step.
        if not self.accepted or time.monotonic()-self.sent > .25:
            return False
        self.clear()
        return True

    def action(self, op):
        self.demo.action(op)
        self.clear()

    def update(self):
        now = time.monotonic()
        self.demo.tick(now)
        d = self.demo
        stamp = self.get_clock().now().to_msg()
        if d.stage == d.final and d.state == "running":
            if self.pending is None or now-self.sent > .25:
                self.clear()
                error = Vector3Stamped()
                error.header.frame_id = FRAME
                error.header.stamp = stamp
                error.vector.x = float(POINTS[-1][0]-d.xy[0])
                error.vector.y = float(POINTS[-1][1]-d.xy[1])
                error.vector.z = float(d.z)
                self.pending, self.sent = error, now
                self.errors.publish(error)
        else:
            self.clear()
        msg = Odometry()
        msg.header.frame_id, msg.header.stamp = FRAME, stamp
        msg.child_frame_id = "demo_drone"
        p = msg.pose.pose.position
        p.x, p.y, p.z = float(d.xy[0]), float(d.xy[1]), float(d.z)
        angle = math.radians(d.yaw)
        q = msg.pose.pose.orientation
        q.z, q.w = math.sin(angle/2), math.cos(angle/2)
        # Odometry twist is expressed in the child frame (forward, left, up).
        vx, vy, vz, rate = d.rates
        v = msg.twist.twist.linear
        v.x = math.cos(angle)*vx + math.sin(angle)*vy
        v.y = -math.sin(angle)*vx + math.cos(angle)*vy
        v.z = vz
        msg.twist.twist.angular.z = math.radians(rate)
        self.odom.publish(msg)
        self.phase.publish(String(data=d.phase))
        self.status.publish(String(data=f"{d.state}/{d.stages[d.stage]}"))
