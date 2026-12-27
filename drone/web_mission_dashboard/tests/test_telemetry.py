import unittest
from unittest.mock import patch
from mission import Demo, Edit
from telemetry import Recorder


class TelemetryTests(unittest.TestCase):
    @patch('mission.time.monotonic',new=lambda: 10.)
    def test_incremental_and_reset(self):
        d = Demo()
        d.action('start')
        r = d.recorder
        first = r.read('',0)
        self.assertTrue(first['reset'])
        self.assertAlmostEqual(first['frames'][0]['gap'],2.)
        self.assertEqual(len(first['scenes'][0]['shapes']),4)
        for _ in range(20):
            d.tick(d.last+.05)
        tail = r.read(r.session,first['frames'][-1]['id'])
        self.assertEqual(len(tail['frames']),10)
        self.assertEqual(tail['scenes'],{})
        self.assertGreater(tail['frames'][-1]['pos'][2],0)
        self.assertIsNotNone(tail['frames'][-1]['acc'])
        self.assertEqual(r.read(r.session,r.serial)['frames'],[])
        d.last = 10.
        d.action('pause')
        d.action('reset')
        fresh = d.recorder.read(r.session,r.serial)
        self.assertTrue(fresh['reset'])
        self.assertEqual([f['phase'] for f in fresh['frames']],['ready'])

    def test_bounded_revisions(self):
        d = Demo()
        r = d.recorder = Recorder(capacity=3,max_scenes=2)
        r.capture(d)
        for i in range(1,5):
            scene = d.scene.model_copy(deep=True)
            scene.obstacles[0].x += .1
            d.edit(Edit(scene=scene,revision=d.revision))
        self.assertEqual(list(r.scenes),[3,4])
        self.assertTrue(r.read(r.session,1)['reset'])
        self.assertEqual(len(r.frames),2)
        for _ in range(10):
            d.t += .1
            r.capture(d)
        self.assertEqual(len(r.frames),3)
        self.assertEqual(list(r.scenes),[4])
        self.assertEqual(set(r.read(r.session,r.frames[0]['id']-1)['scenes']),{4})

    def test_complete_recording_and_fault(self):
        d = Demo()
        d.action('start')
        for _ in range(2000):
            d.tick(d.last+.05)
            if d.state != 'running':
                break
        frames = d.recorder.frames
        self.assertEqual(frames[-1]['phase'],'done')
        self.assertEqual(frames[-1]['pos'],(20,2,0))
        self.assertTrue({'takeoff','cruise','return','descent'} <= {f['phase'] for f in frames})
        self.assertGreaterEqual(min(f['gap'] for f in frames),.65)
        d = Demo()
        d.action('start')
        d.tick(d.last+.4)
        self.assertEqual(d.recorder.frames[-1]['phase'],'fault')
