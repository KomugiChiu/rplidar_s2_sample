"""Verify independent recorder demand in an isolated Jazzy LOCALHOST domain 154."""
import json
import os
import signal
import subprocess
import sys
import tempfile
import time
from pathlib import Path
from urllib.request import Request, urlopen
from urllib.error import HTTPError

import rclpy
from sensor_msgs.msg import CompressedImage
from PIL import Image
from camera_jpeg import encode
from websockets.sync.client import connect
from websockets.exceptions import ConnectionClosedError
import yaml

assert os.environ["ROS_DOMAIN_ID"] == "154"
assert os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] == "LOCALHOST"
origin = "http://127.0.0.1:18155"
rclpy.init()
node = rclpy.create_node("perf_bag_fixture")
pub = node.create_publisher(CompressedImage, "/camera/image_raw/compressed", 5)
msg = CompressedImage(format="jpeg", data=encode(Image.new("L",(16,16),111),70))
view = dict(hz=2, sensor_hz=5, keys=["camera"], layers=[], stats=True)


def wait_for(n):
    until = time.monotonic()+10
    while pub.get_subscription_count() != n:
        assert time.monotonic() < until, pub.get_subscription_count()
        time.sleep(.05)


with tempfile.TemporaryDirectory() as tmp:
    bag = Path(tmp)/"camera"
    server = subprocess.Popen([sys.executable, "server.py", "--ros", "--profile",
                               "config/ros-enu.json", "--record-dir", str(bag), "--port", "18155"])
    try:
        wait_for(1)
        with connect("ws://127.0.0.1:18155/ws?managed=1",origin=origin) as ws:
            ws.send(json.dumps(view))
            result = json.loads(ws.recv(timeout=4))
            assert result["recording"]
            wait_for(2)
            ws.send(json.dumps(dict(view,keys=[])))
            wait_for(1)
            for _ in range(25):
                pub.publish(msg)
                time.sleep(.05)
            for endpoint, data, expected in [
                ("replay",dict(enabled=False,session="demo"),403),
                ("topics",dict(profile=json.loads(Path("config/ros-enu.json").read_text()),revision=1),409)]:
                try:
                    urlopen(Request(origin+"/api/"+endpoint,data=json.dumps(data).encode(),
                                    headers={"Origin":origin,"Content-Type":"application/json"}))
                    raise AssertionError(endpoint)
                except HTTPError as error:
                    assert error.code == expected
        with connect("ws://127.0.0.1:18155/ws?managed=1",origin=origin) as ws:
            ws.send(json.dumps(dict(view,hz=999)))
            try:
                ws.recv(timeout=3)
                raise AssertionError("invalid rate accepted")
            except ConnectionClosedError as exc:
                assert exc.rcvd and exc.rcvd.code == 1008
    finally:
        server.send_signal(signal.SIGINT)
        server.wait(timeout=18)
        node.destroy_node()
        rclpy.try_shutdown()
    info = yaml.safe_load((bag/"metadata.yaml").read_text())["rosbag2_bagfile_information"]
    counts = {r["topic_metadata"]["name"]:r["message_count"] for r in info["topics_with_message_count"]}
    assert counts["/camera/image_raw/compressed"] == 25, counts
    print("Camera messages recorded after dashboard unsubscribe:",counts["/camera/image_raw/compressed"])
