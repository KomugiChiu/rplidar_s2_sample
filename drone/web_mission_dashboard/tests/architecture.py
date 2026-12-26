"""Jazzy integration in a dedicated LOCALHOST domain. Run with safety and fault scripts."""
import math
import time
import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import Vector3Stamped
from mission import POINTS
from mission_nodes import aligned
from warehouse_nodes import Warehouse


def spin(seconds):
    end = time.monotonic()+seconds
    while time.monotonic()<end:
        w.executor.spin_once(timeout_sec=.005)


w = Warehouse()
try:
    statuses = []
    w.manager.create_subscription(DiagnosticArray,"/warehouse/safety",
        lambda m: statuses.append(m.status[0]),5)
    sample = Vector3Stamped()
    sample.header.frame_id = "warehouse"
    sample.vector.z = 1.
    assert aligned(sample)
    for distance in (.2,math.nan):
        sample.vector.x=distance
        assert not aligned(sample)

    d = w.mission.demo
    d.action("start")
    d.xy, d.stage, d.z = POINTS[-1], 4, 1.5
    d.plan()
    w.executor.remove_node(w.landing)
    for _ in range(8):
        w.mission.update()
        spin(.05)
    assert d.z==1.5, "missing response must hold"
    expired=w.mission.pending
    w.mission.action("pause")
    w.mission.action("resume")
    w.mission.on_reply(expired)
    assert not w.mission.consume()
    w.executor.add_node(w.landing)
    for _ in range(110):
        w.mission.update()
        spin(.05)
        if d.state=="done":
            break
    assert d.state=="done" and d.z==0
    w.mission.action("reset")
    assert d.landing_gate and d.forklift is w.manager.forklift.motion
    spin(6.5)
    states = [m.message for m in statuses]
    assert {"ok","stale","invalid"} <= set(states), set(states)
    assert "ok" in states[states.index("stale")+1:]
    stats = {v.key:v.value for v in statuses[-1].values}
    assert int(stats["outages"])>0 and int(stats["invalid"])>0
    assert not any("/fmu/in/" in name for name,_ in w.manager.get_topic_names_and_types())
    print("Independent landing, reset, remap, fault recovery and benchmark OK",stats)
finally:
    w.close()
