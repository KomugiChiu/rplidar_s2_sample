import math
import unittest
from unittest.mock import patch

from fastapi import HTTPException
from flight import MockFlight, Profile, Sample, turn
from mission import Demo, Obstacle, Scene, Vertex, astar, POINTS


class FlightTests(unittest.TestCase):
    def test_clipped_corner(self):
        # At y=4 the inflated diamond only covers the middle of the edge.
        obj = Obstacle(kind="box", x=6.25, y=5.5, angle=45)
        self.check_detour(Scene(obstacles=[obj], speed=.3))

    def test_polygon_vertex(self):
        zone = [Vertex(x=x,y=y) for x,y in [(6.25,4.63),(6,6),(7,6)]]
        self.check_detour(Scene(obstacles=[],zones=[zone],speed=.3))

    def check_detour(self, scene):
        d = Demo(scene)
        a,b = (6.,4.),(6.5,4.)
        self.assertTrue(d.safe(a,a) and d.safe(b,b))
        self.assertFalse(d.safe(a,b))
        route = astar(a,b,d.cells,d.safe)
        self.assertGreater(len(route),2)
        self.assertEqual(route[-1],b)
        self.assertTrue(all(d.safe(p,q) for p,q in zip(route,route[1:])))

    def test_short_and_long_profiles(self):
        for length in (.002,.5,2.,20.):
            p = Profile.build(length,3.)
            dt = p.duration/2000
            samples = [p.sample(i*dt) for i in range(2001)]
            self.assertEqual(p.sample(p.duration),(length,0.))
            self.assertEqual(samples[0],(0.,0.))
            self.assertTrue(all(a[0]<=b[0] for a,b in zip(samples,samples[1:])))
            speeds = [v for _,v in samples]
            self.assertLessEqual(max(speeds),3.)
            acc = [(b-a)/dt for a,b in zip(speeds,speeds[1:])]
            self.assertLessEqual(max(map(abs,acc)),2.00001)
            self.assertLessEqual(max(abs(b-a)/dt for a,b in zip(acc,acc[1:])),8.00001)

    def test_shortest_rotation(self):
        f = MockFlight()
        pose,target = (2.,2.,1.,179.),(2.,2.,1.,-179.)
        for _ in range(100):
            sample = f.advance(pose,target,.5,.01)
            self.assertTrue(0 <= turn(pose[3],sample.pose[3]) <= .900001)
            pose = sample.pose
            if pose == target:
                break
        self.assertEqual(pose,target)

    def test_replan_limits(self):
        d = Demo()
        d.action("start")
        for _ in range(2000):
            old = d.rates
            d.step(.05)
            self.assertLessEqual(math.dist(old,d.rates),.100001)
            if d.state == "done":
                break
        self.assertEqual(d.state,"done")

    @patch("mission.time.monotonic",new=lambda: 10.)
    def test_return_and_reset(self):
        d = Demo()
        d.action("start")
        with self.assertRaises(HTTPException):
            d.action("return")
        for _ in range(120):
            d.step(.05)
        d.action("pause")
        d.action("return")
        self.assertEqual(d.phase,"return")
        for _ in range(2000):
            d.step(.05)
            if d.state == "done":
                break
        self.assertEqual((d.state,d.xy,d.z),("done",POINTS[-1],0.))
        self.assertFalse(any("抵達 A" in msg for _,msg in d.history))

    def test_invalid_feedback(self):
        class Broken(MockFlight):
            def advance(self,*args):
                return Sample((2.,2.,math.nan,0.))
        f = Broken()
        d = Demo(flight=f)
        d.action("start")
        d.step(.05)
        self.assertEqual((d.phase,d.z),("fault",0.))
        with self.assertRaises(HTTPException):
            d.action("resume")
        d.action("reset")
        self.assertIs(d.flight,f)
        self.assertEqual(d.phase,"ready")

    def test_watchdog(self):
        d = Demo()
        d.action("start")
        d.tick(d.last+.4)
        self.assertEqual(d.phase,"fault")
        self.assertEqual(d.velocity,0.)
