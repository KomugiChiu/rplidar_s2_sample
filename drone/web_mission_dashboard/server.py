"""Local mission display. No ROS publishers or flight commands."""
import argparse
import asyncio
import math
import time
from contextlib import asynccontextmanager
from pathlib import Path

import uvicorn
from fastapi import FastAPI, HTTPException, Request, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse
from fastapi.staticfiles import StaticFiles
from starlette.middleware.trustedhost import TrustedHostMiddleware

STATIC = Path(__file__).parent / "static"
# seconds, east, north, relative altitude (m)
ROUTE = [(0, 2, 2, 0), (4, 2, 2, 1.5), (12, 2, 8, 1.5),
         (20, 8, 8, 1.5), (25, 8, 5, 1.5), (30, 11, 4, 1.5),
         (35, 14, 5, 1.5), (40, 14, 8, 1.5), (48, 20, 8, 1.5),
         (56, 20, 2, 1.5), (60, 20, 2, 0)]
STAGES = [(0, "起飛與懸停"), (4, "巡檢 A 區"), (20, "繞行堆高機"),
          (40, "巡檢 B 區"), (56, "精準降落")]


def sample(t):
    for a, b in zip(ROUTE, ROUTE[1:]):
        if t <= b[0]:
            ratio = (t-a[0])/(b[0]-a[0])
            pos = [x+(y-x)*ratio for x, y in zip(a[1:], b[1:])]
            return pos, math.dist(a[1:], b[1:])/(b[0]-a[0])


class Demo:
    def __init__(self):
        self.t = 0
        self.state = "ready"
        self.last = time.monotonic()
        self.events = [[0, "示範航線已載入"]]
        self.drop = 0

    def tick(self, now):
        delta = now - self.last
        self.last = now
        if self.state == "running":
            end = min(60, self.t + delta)
            for sec, label in STAGES:
                if self.t < sec <= end:
                    self.events.insert(0, [sec, label])
            self.t = end
            if end == 60:
                self.state = "done"
                self.events.insert(0, [60, "巡檢完成"])
        elif self.state == "landing":
            self.drop += delta * .5
            if self.drop >= sample(self.t)[0][2]:
                self.state = "aborted"
                self.events.insert(0, [self.t, "已提前降落"])

    def action(self, op):
        self.tick(time.monotonic())
        if op == "reset" and self.state in ("done", "aborted", "paused"):
            self.__init__()
            return
        changes = {("ready", "start"): ("running", STAGES[0][1]),
                   ("running", "pause"): ("paused", "任務暫停"),
                   ("paused", "resume"): ("running", "繼續巡檢"),
                   ("running", "land"): ("landing", "提前降落"),
                   ("paused", "land"): ("landing", "提前降落")}
        if (self.state, op) not in changes:
            raise HTTPException(409, "此狀態無法執行操作")
        self.state, label = changes[self.state, op]
        self.events = [[self.t, label], *self.events[:15]]

    def snapshot(self):
        self.tick(time.monotonic())
        pos, speed = sample(self.t)
        pos[2] = max(0, pos[2] - self.drop)
        return dict(source="demo", state=self.state, t=self.t, pos=pos,
                    speed=speed if self.state == "running" else .5 if self.state == "landing" else 0,
                    events=self.events[:5], route=ROUTE, stages=STAGES)


class ReadOnly:
    def __init__(self):
        import rclpy
        from px4_msgs.msg import VehicleLocalPosition, VehicleStatus
        from rclpy.qos import qos_profile_sensor_data
        self.ros = rclpy
        rclpy.init(args=[])
        self.node = rclpy.create_node("mission_display")
        self.data = {}
        for name, cls in (("vehicle_local_position", VehicleLocalPosition),
                          ("vehicle_status", VehicleStatus)):
            version = getattr(cls, "MESSAGE_VERSION", 0)
            topic = "/lab_x500/fmu/out/" + name + (f"_v{version}" if version else "")
            self.node.create_subscription(cls, topic, lambda m, k=name:
                self.data.update({k: (time.monotonic(), m)}), qos_profile_sensor_data)

    async def spin(self):
        while True:
            self.ros.spin_once(self.node, timeout_sec=0)
            await asyncio.sleep(.002)

    def snapshot(self):
        now = time.monotonic()
        tp, p = self.data.get("vehicle_local_position", (0, None))
        ts, s = self.data.get("vehicle_status", (0, None))
        pos = speed = nav = None
        if p and now-tp < .3 and p.xy_valid and p.z_valid and all(map(math.isfinite, (p.x,p.y,p.z))):
            pos = [p.y, p.x, -p.z]
            if p.v_xy_valid and p.v_z_valid and all(map(math.isfinite, (p.vx,p.vy,p.vz))):
                speed = math.hypot(p.vx,p.vy,p.vz)
        if s and now-ts < 1.5:
            nav = s.nav_state
        return dict(source="ros", pos=pos, speed=speed, nav=nav)


def create_app(ros=False):
    @asynccontextmanager
    async def lifespan(app):
        source = ReadOnly() if ros else Demo()
        app.state.source = source
        if ros:
            task = asyncio.create_task(source.spin())
        try:
            yield
        finally:
            if ros:
                task.cancel()
                await asyncio.gather(task, return_exceptions=True)
                source.node.destroy_node()
                source.ros.try_shutdown()

    app = FastAPI(lifespan=lifespan, docs_url=None, redoc_url=None)
    app.add_middleware(TrustedHostMiddleware, allowed_hosts=["localhost", "127.0.0.1"])
    app.mount("/static", StaticFiles(directory=STATIC))

    @app.get("/")
    def index():
        return FileResponse(STATIC / "index.html")

    @app.post("/api/{op}")
    async def action(op: str, request: Request):
        if ros or request.headers.get("origin") != "http://" + request.headers["host"]:
            raise HTTPException(403)
        app.state.source.action(op)
        return {"accepted": True}

    @app.websocket("/ws")
    async def stream(ws: WebSocket):
        if ws.headers.get("origin") != "http://" + ws.headers["host"]:
            return await ws.close()
        await ws.accept()
        try:
            while True:
                await ws.send_json(app.state.source.snapshot())
                await asyncio.sleep(.1)
        except WebSocketDisconnect:
            pass
    return app


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--ros", action="store_true")
    parser.add_argument("--port", type=int, default=8080)
    args = parser.parse_args()
    uvicorn.run(create_app(args.ros), host="127.0.0.1", port=args.port)
