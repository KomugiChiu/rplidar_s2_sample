import unittest

from fastapi import HTTPException
from mission import Demo, Edit, Obstacle, POINTS, near, truck


class MissionTest(unittest.TestCase):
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
