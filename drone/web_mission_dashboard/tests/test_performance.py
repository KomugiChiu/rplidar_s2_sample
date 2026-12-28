"""No live graph required. Exercise the production subscription and recording paths."""
import asyncio
import base64
import io
from PIL import Image
from server import View
import struct
import unittest
from array import array
from types import SimpleNamespace as Obj
from unittest.mock import Mock, patch

from fastapi import HTTPException
from mission import Demo
from previews import preview
from topics import ReadOnly, Change, Profile, OPTIONAL, TYPES


def profile():
    return Profile(version=1,frame="odom",bindings={
        key:dict(topic="/plan" if key.endswith("path") else "/"+key,
                 type=TYPES[key][0]) for key in TYPES})


class DemandTests(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        s = self.s = ReadOnly.__new__(ReadOnly)
        s.node, s.qos = Mock(), object()
        s.node.create_subscription.side_effect = lambda *args: Obj(cb=args[2])
        s.node.get_topic_names_and_types.return_value = []
        s.classes = {t:t for kinds in TYPES.values() for t in kinds}
        s.spin_lock = asyncio.Lock()
        s.viewers, s.subs, s.feeds, s.expires = {}, {}, {}, {}
        s.revision = 0
        s.apply(Change(revision=0,profile=profile()))

    async def test_multi_viewer_aliases_and_expiry(self):
        s = self.s
        core = set(s.subs)
        self.assertEqual(core,{"/position","/status","/battery"})
        await s.watch(1,{"global_path","camera"},4)
        camera = s.subs["/camera"]
        await s.watch(2,{"local_path","camera"},8)
        self.assertEqual(s.counts()["camera"],2)
        self.assertEqual(s.feeds["camera"].rate,8)
        self.assertEqual(len(s.subs),5)
        s.forget(2)
        self.assertEqual(s.feeds["camera"].rate,4)
        self.assertEqual(s.snapshot(set())["health"]["camera"]["state"],"off")
        await s.watch(1,set(),4)
        self.assertEqual(s.feeds["camera"].rate,0)
        await s.watch(1,{"camera"},4)
        self.assertIs(camera,s.subs["/camera"])
        s.forget(1)
        with patch("topics.time.monotonic",return_value=max(s.expires.values())+.01):
            s.sync(s.profile)
        self.assertEqual(set(s.subs),core)
        self.assertEqual(s.node.destroy_subscription.call_count,2)
        self.assertEqual(set(s.counts()),OPTIONAL)
        await s.watch(3,{"camera"},3)
        camera[1].cb(None)
        await asyncio.sleep(0)
        self.assertEqual(s.snapshot({"camera"})["health"]["camera"]["state"],"waiting")

    async def test_profile_change_and_rollback(self):
        s = self.s
        await s.watch(1,{"camera"},5)
        old = s.subs.copy()
        s.node.create_subscription.side_effect = [object(),ValueError()]
        with self.assertRaises(HTTPException):
            await s.watch(2,{"depth","imu"},5)
        self.assertEqual(set(s.viewers),{1})
        self.assertEqual(s.subs,old)
        s.node.create_subscription.side_effect = lambda *args: object()
        p = profile()
        p.bindings["camera"].topic = "/updated"
        await s.reconfigure(Change(profile=p,revision=1))
        self.assertIn("/updated",s.subs)
        self.assertNotIn("/camera",s.subs)
        self.assertNotIn("/imu",s.subs)
        self.assertEqual(s.counts()["camera"],1)


class ControlsTests(unittest.TestCase):
    def test_capture_pause_reset(self):
        d = Demo()
        d.action("start")
        d.recorder.switch(d,False)
        n = d.recorder.serial
        for i in range(20):
            d.tick(d.last+.05)
        self.assertEqual(n,d.recorder.serial)
        self.assertGreater(d.z,0)
        d.recorder.switch(d,True)
        self.assertTrue(d.recorder.frames[-1]["resumed"])
        self.assertIsNone(d.recorder.frames[-1]["acc"])
        d.recorder.switch(d,False)
        d.action("pause")
        d.action("reset")
        self.assertFalse(d.recorder.enabled)
        self.assertEqual(d.recorder.read("",0)["frames"],[])
        d.recorder.switch(d,True)
        self.assertEqual(len(d.recorder.frames),1)

    def test_jpeg_limits_and_reencoding(self):
        image = Obj(width=160,height=120,encoding="rgb8",step=480,is_bigendian=False,
                    data=bytes(range(256))*225)
        frame = preview("camera", image)
        for mode,q in (("eco",40),("standard",55),("show",70),("custom",100)):
            view = View(hz=10,sensor_hz=5,keys=["camera"],layers=[],stats=True,mode=mode,quality=100)
            self.assertEqual(view.jpeg_quality,q)
            packet = frame.jpeg(view.jpeg_quality)
            self.assertIs(packet,frame.jpeg(q))
            data = base64.b64decode(packet["src"].split(",")[1])
            decoded = Image.open(io.BytesIO(data))
            self.assertEqual((decoded.format,decoded.size),("JPEG",(160,120)))
            if mode != "custom":
                self.assertLess(len(data),len(image.data))
        source = Obj(format="jpeg",data=data)
        self.assertNotEqual(preview("camera",source).jpeg(40)["src"],packet["src"])
        source.data = b"broken"
        self.assertIn("error",preview("camera",source))

    def test_preview_formats(self):
        image=Obj(width=2,height=2,encoding="rgb8",step=7,is_bigendian=False,
                  data=array("B",range(14)))
        self.assertEqual(preview("camera",image).image.tobytes(),
                         bytes([*range(6),*range(7,13)]))
        image.step=1
        self.assertIn("error",preview("camera",image))
        msg=Obj(width=1,height=1,point_step=12,row_step=16,is_bigendian=True,
                fields=[Obj(name=k,count=1,offset=i*4,datatype=7) for i,k in enumerate("xyz")],
                data=struct.pack(">fff",2,3,4)+b"    ")
        self.assertEqual(preview("cloud",msg)["points"],[[2,3,4]])
        msg=Obj(angle_min=0,angle_increment=1,range_min=.1,range_max=3,
                ranges=[1,float("nan"),float("inf"),4])
        self.assertEqual(preview("scan",msg)["points"],[[1,0]])
        self.assertEqual(Demo().snapshot(set())["route"],[])
