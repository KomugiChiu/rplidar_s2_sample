import unittest
from unittest.mock import patch

from fastapi import HTTPException
from mission import Demo, Edit, Obstacle, POINTS, near, truck


class MissionTest(unittest.TestCase):
    # Only step() advances this simulation, including while applying edits.
    @patch("mission.time.monotonic", new=lambda: 100.)
    def test_block_then_resume(self):
        d = Demo()
        d.action("start")
        for _ in range(100):
            d.step(.05)
        before = d.xy
        scene = d.scene.model_copy(deep=True)
        scene.obstacles.append(Obstacle(kind="wall", x=2, y=5))
        d.edit(Edit(revision=0, scene=scene))
        self.assertTrue(d.blocked)
        for _ in range(50):
            d.step(.05)
        self.assertAlmostEqual(d.xy[1], before[1], places=2)
        scene = scene.model_copy(deep=True)
        scene.obstacles.pop()
        d.edit(Edit(revision=1, scene=scene))
        d.step(.05)
        self.assertFalse(d.blocked)
        self.assertGreater(d.xy[1], before[1])

    def test_invalid_edits(self):
        d = Demo()
        for x,y in [(2,2),(11,4),(0,1),(5,2)]:
            s = d.scene.model_copy(deep=True)
            s.obstacles.append(Obstacle(kind="box", x=x, y=y))
            with self.assertRaises(HTTPException):
                d.edit(Edit(scene=s,revision=0))
        with self.assertRaises(HTTPException):
            d.edit(Edit(scene=d.scene,revision=99))
        self.assertEqual(d.revision,0)

    def test_forklift(self):
        for speed in [.1,.3,.5,.9,1.5]:
            d = Demo()
            d.scene.speed = speed
            d.action("start")
            for _ in range(2000):
                d.step(.05)
                self.assertFalse(near(d.xy,truck(d.ty)))
                for obj in d.scene.obstacles:
                    self.assertFalse(near(d.xy,obj.bounds()))
                if d.state == "done":
                    break
            self.assertEqual(d.xy,POINTS[-1],speed)
            self.assertEqual(d.state,"done")

    def test_detour(self):
        d = Demo()
        s = d.scene.model_copy(deep=True)
        s.moving = False
        s.obstacles.append(Obstacle(kind="box", x=8,y=8))
        d.edit(Edit(scene=s,revision=0))
        self.assertTrue(all(not near(p,s.obstacles[-1].bounds()) for p in d.route))
        self.assertEqual(d.route[-1], POINTS[-1])

class WorkspaceTest(unittest.TestCase):
    def test_legacy_and_custom(self):
        from mission import Scene, Waypoint
        scene = Scene.model_validate({"obstacles": [], "speed": .3})
        self.assertEqual(len(scene.waypoints),2)
        scene.waypoints = [Waypoint(x=6,y=7,z=3,speed=1.2,yaw=90,wait=2,action="拍照")]
        d = Demo()
        d.edit(Edit(scene=scene,revision=0))
        d.action("start")
        held = 0
        for _ in range(2000):
            d.step(.05)
            if d.wait is not None:
                held += 1
                self.assertEqual((d.xy,d.z,d.yaw),((6,7),3,90))
            if d.state=="done":
                break
        self.assertGreaterEqual(held,39)
        self.assertEqual(d.state,"done")
        self.assertEqual(d.stage,3)
        self.assertEqual(d.xy,POINTS[-1])

    def test_route_delta_keeps_altitudes_aligned(self):
        d = Demo()
        d.scene.moving = False
        d.action("start")
        previous = d.snapshot()
        for _ in range(40):
            d.step(.05)
            d.step(.05)
            current = d.snapshot()
            changes = {k:v for k,v in current.items() if previous[k] != v}
            if len(current["route"]) < len(previous["route"]):
                self.assertIn("altitudes", changes)
                self.assertEqual(len(changes["route"]), len(changes["altitudes"])+1)
                return
            previous = current
        self.fail("Expected the first route segment to be consumed")

    def test_future_block(self):
        d = Demo()
        scene = d.scene.model_copy(deep=True)
        scene.obstacles.append(Obstacle(kind="zone",x=14,y=5,width=1,depth=10))
        d.edit(Edit(scene=scene,revision=0))
        self.assertFalse(d.blocked)
        self.assertTrue(d.failure)
        with self.assertRaises(HTTPException):
            d.action("start")

    def test_geometry(self):
        from mission import Vertex
        d = Demo()
        s = d.scene.model_copy(deep=True)
        s.obstacles.append(Obstacle(kind="wall",x=8,y=5,angle=45,width=2,depth=.5,height=4))
        s.zones=[[Vertex(x=x,y=y) for x,y in [(13,1),(15,1),(14,3)]]]
        d.edit(Edit(scene=s,revision=0))
        self.assertIn((16,10),d.cells)
        self.assertIn((28,4),d.cells)
        self.assertNotIn((18,8),d.cells)
        s = s.model_copy(deep=True)
        s.zones=[[Vertex(x=x,y=y) for x,y in [(13,1),(15,3),(13,3),(15,1)]]]
        with self.assertRaises(HTTPException):
            d.edit(Edit(scene=s,revision=1))
        self.assertEqual(d.revision,1)
