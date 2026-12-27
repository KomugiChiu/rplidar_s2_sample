"""Linux, isolated Jazzy domain 146. Measure server CPU, excluding clients and publishers."""
import argparse
from contextlib import ExitStack
import json
import os
from pathlib import Path
from tempfile import TemporaryDirectory
import subprocess
import sys
import threading
import time
from urllib.request import urlopen

import rclpy
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from websockets.sync.client import connect

parser = argparse.ArgumentParser()
parser.add_argument("--browser", action="store_true")
parser.add_argument("--warehouse", action="store_true", help="Browser only, run the synthetic mission")
parser.add_argument("--server", type=Path, default=Path("server.py"))
parser.add_argument("--topics", type=int, default=500)
parser.add_argument("--seconds", type=int, default=12)
args = parser.parse_args()
if args.warehouse and not args.browser:
    parser.error("--warehouse requires --browser")
if args.seconds < 4 or args.seconds % 2 or args.topics < 1:
    parser.error("Use an even duration >= 4 s and positive topic count")
if os.getenv("ROS_DOMAIN_ID") != "146" or os.getenv("ROS_AUTOMATIC_DISCOVERY_RANGE") != "LOCALHOST":
    raise SystemExit("Use isolated LOCALHOST domain 146")
port = 18146
origin = f"http://127.0.0.1:{port}"


def cpu():
    fields = Path(f"/proc/{proc.pid}/stat").read_text().split()
    return sum(map(int, fields[13:15])) / os.sysconf("SC_CLK_TCK")


def client(path):
    return connect(origin.replace("http:", "ws:")+path, origin=origin)


def measure(tabs):
    with ExitStack() as stack:
        sockets = [stack.enter_context(client("/ws/nodes?delta=1")) for _ in range(tabs)]
        sizes, delays, full, rates = [], [], 0, []
        start, initial = time.monotonic(), cpu()
        for second in range(0, args.seconds, 2):
            for ws in sockets:
                ws.send("scan")
                sent = time.monotonic()
                payload = ws.recv(timeout=8)
                delays.append((time.monotonic()-sent)*1000)
                sizes.append(len(payload.encode()))
                result = json.loads(payload)
                assert "error" not in result, result
                if second == 0:
                    assert "nodes" in result
                if "nodes" in result:
                    full += 1
                    endpoints = sum(p["topic"].startswith("/load/") for n in result["nodes"]
                                    for p in n["publishers"])
                    assert endpoints == args.topics, endpoints
                odom = next(o for o in result["observations"] if o["topic"] == "/odom")
                assert odom["state"] == "ok", odom
                rates.append(odom["hz"])
            time.sleep(max(0, start+second+2-time.monotonic()))
        elapsed = time.monotonic()-start
        record = json.dumps(dict(topics=args.topics, tabs=tabs, seconds=round(elapsed,2),
              min_hz=min(rates,default=None), cpu_pct=round((cpu()-initial)*100/elapsed,2), bytes=sum(sizes), full=full,
              first_ms=round(delays[0],2) if delays else None,
              warm_max_ms=round(max(delays[tabs:],default=0),2)))
        print(record, flush=True)
        if os.environ.get("ROS_LOG_DIR"):
            with (Path(os.environ["ROS_LOG_DIR"])/"cpu.jsonl").open("a") as out:
                print(record, file=out)


def drain(ws):
    for _ in ws:
        pass


rclpy.init()
nodes = [rclpy.create_node(f"bench_{i}") for i in range(10)]
try:
    for i in range(args.topics):
        nodes[i%10].create_publisher(String, f"/load/t{i}", 1)
    command = [sys.executable, str(args.server), "--port", str(port)]
    tmp = TemporaryDirectory()
    if args.warehouse:
        command.append("--warehouse")
    else:
        pub = nodes[0].create_publisher(Odometry, "/odom", 5)
        msg = Odometry()
        msg.header.frame_id = "odom"
        nodes[0].create_timer(.05, lambda: pub.publish(msg))
        worker = threading.Thread(target=rclpy.spin, args=(nodes[0],), daemon=True)
        worker.start()
        profile = Path(tmp.name)/"profile.json"
        profile.write_text(json.dumps(dict(version=1, frame="odom", bindings=dict(
            position=dict(topic="/odom",type="nav_msgs/msg/Odometry")))))
        command.extend(["--ros","--profile",str(profile)])
    proc = subprocess.Popen(command)
    try:
        for _ in range(150):
            if proc.poll() is not None:
                raise RuntimeError("server exited")
            try:
                with urlopen(origin+"/api/topics",timeout=3) as res:
                    if args.warehouse or "/load/t0" in json.load(res)["graph"]:
                        break
            except OSError:
                pass
            time.sleep(.2)
        else:
            raise RuntimeError("discovery timeout")
        if args.browser:
            subprocess.run(["node", "tests/node_browser_cpu.cjs", origin, str(proc.pid),
                            str(os.sysconf("SC_CLK_TCK")), str(args.seconds),
                            "warehouse" if args.warehouse else "ros"], check=True)
        else:
            with client("/ws?delta=1") as main:
                threading.Thread(target=drain,args=(main,),daemon=True).start()
                time.sleep(2)
                for count in (0,1,4):
                    measure(count)
    finally:
        proc.terminate()
        proc.wait(timeout=15)
        tmp.cleanup()
finally:
    rclpy.try_shutdown()
    for node in nodes:
        node.destroy_node()
