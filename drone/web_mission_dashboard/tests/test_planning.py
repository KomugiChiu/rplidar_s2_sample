import math
import time
import unittest
from unittest.mock import patch

from fastapi import HTTPException
from mission import Demo, Edit, Obstacle, Scene, Vertex


def complex_scene():
    zones = [[Vertex(x=x+.4*math.cos(math.tau*i/32), y=y+.4*math.sin(math.tau*i/32))
              for i in range(32)] for x in [4,6,8,16,18] for y in [9.5,5.5]]
    return Scene(obstacles=[Obstacle(kind="zone",x=14,y=6,width=1,depth=8)],
                 zones=zones, speed=.3)


class PlanningTests(unittest.TestCase):
    def test_complex_edit(self):
        demo = Demo()
        demo.action('start')
        demo.edit(Edit(scene=complex_scene(),revision=0))
        demo.tick(time.monotonic())
        self.assertEqual(demo.phase, "takeoff")
        self.assertIsNone(demo.failure)
        self.assertEqual(demo.estimate[0], 44.)
        self.assertTrue(all(demo.safe(p,q) for p,q in zip(demo.route,demo.route[1:])))

    def test_touching_boundary(self):
        for scene in [Scene(obstacles=[Obstacle(kind='box',x=1,y=2,width=.7)],speed=.3),
                      Scene(obstacles=[],zones=[[Vertex(x=x,y=y) for x,y in
                            [(1.35,1),(1.35,3),(.5,2)]]],speed=.3)]:
            demo = Demo()
            demo.action('start')
            with self.assertRaises(HTTPException) as err:
                demo.edit(Edit(scene=scene,revision=0))
            self.assertEqual(err.exception.status_code,422)
            self.assertIn((4,4),scene.static_cells())
            demo.step(.05)
            self.assertEqual((demo.revision,demo.phase),(0,'takeoff'))

    @patch('mission.time.monotonic',new=lambda: 1.)
    def test_duplicate_return(self):
        demo = Demo()
        demo.action('start')
        for _ in range(90):
            demo.step(.05)
        demo.action('return')
        for _ in range(15):
            demo.step(.05)
        before = demo.snapshot()
        self.assertGreater(demo.velocity,0.)
        demo.action('return')
        self.assertEqual(before,demo.snapshot())
        demo.action('pause')
        demo.action('return')
        self.assertEqual((demo.skipped,demo.phase),([1,2],'paused'))
