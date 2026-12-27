"""Isolated Jazzy full mock mission. Check received odometry, phases and health."""
import math
import time

from diagnostic_msgs.msg import DiagnosticArray
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from warehouse_nodes import Warehouse
from safety_monitor import SafetyMonitor

w = Warehouse()
monitor = SafetyMonitor()
w.executor.add_node(monitor)
try:
    poses, phases, health = [], [], []
    w.manager.create_subscription(Odometry, "/warehouse/odom", poses.append, 10)
    w.manager.create_subscription(String, "/warehouse/mission/phase", lambda m: phases.append(m.data), 10)
    w.manager.create_subscription(DiagnosticArray, "/warehouse/safety",
                                  lambda m: health.append(m.status[0].message), 10)
    d = w.mission.demo
    d.scene.waypoints[0].yaw = 90.
    d.scene.waypoints[0].wait = .25
    d.configure()
    d.plan()
    d.action("start")
    deadline = time.monotonic()+110
    while time.monotonic()<deadline and "done" not in phases:
        w.mission.update()
        until = time.monotonic()+.05
        while time.monotonic()<until:
            w.executor.spin_once(timeout_sec=.004)
        assert d.state != "fault", d.fault
    assert {"takeoff","cruise","dwell","return","descent","done"} <= set(phases), set(phases)
    assert "ok" in health and not {"invalid","stale"}.intersection(health)
    assert len(poses)>900 and poses[-1].pose.pose.position.z == 0.
    assert any(abs(m.pose.pose.orientation.z-math.sqrt(.5))<1e-6 and
               abs(m.pose.pose.orientation.w-math.sqrt(.5))<1e-6 and
               m.twist.twist.linear.x>.5 and abs(m.twist.twist.linear.y)<1e-6 for m in poses)
    assert any(m.twist.twist.angular.z>0 for m in poses)
    assert not any("/fmu/in/" in name for name,_ in w.manager.get_topic_names_and_types())
    print("Mission OK", len(poses), len(health), set(phases), d.t)
finally:
    w.executor.remove_node(monitor)
    monitor.destroy_node()
    w.close()
