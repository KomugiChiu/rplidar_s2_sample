"""Local mission display. Optional warehouse publishers, no flight commands."""
import argparse
import asyncio
import signal
import time
import logging
from topics import Change, Profile, ReadOnly, TYPES, defaults
from contextlib import asynccontextmanager
from pathlib import Path

import uvicorn
from telemetry import ProcessStats
from node_manager import NodeManager
from mission import Demo, Edit, Scene
from fastapi import FastAPI, HTTPException, Request, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse, JSONResponse
from fastapi.staticfiles import StaticFiles
from starlette.middleware.trustedhost import TrustedHostMiddleware

STATIC = Path(__file__).parent / "static"


def create_app(ros=False, profile=None, warehouse=False, gazebo=False, record_dir=None, state_file=None):
    if ros and (warehouse or gazebo):
        raise ValueError("read-only and simulation modes are exclusive")
    if record_dir and not ros:
        raise ValueError("recording requires --ros")

    @asynccontextmanager
    async def lifespan(app):
        if warehouse or gazebo:
            from warehouse_nodes import Warehouse
            source = Warehouse(gazebo)
        else:
            source = ReadOnly(profile) if ros else Demo()
        app.state.stats = ProcessStats()
        app.state.planning = asyncio.Lock()
        app.state.saved = None
        if state_file and not ros and state_file.exists():
            try:
                source.edit(Edit(revision=0,scene=Scene.model_validate_json(state_file.read_text())))
                app.state.saved = True
            except (ValueError,OSError,HTTPException):
                logging.exception("Unable to restore warehouse")
                app.state.saved = False
        app.state.source = source
        mode = "ros" if ros else "gazebo" if gazebo else "warehouse" if warehouse else "demo"
        app.state.nodes = NodeManager(source, mode)
        task = asyncio.create_task(source.spin())
        recorder = None
        try:
            if record_dir:
                if record_dir.exists():
                    raise FileExistsError(record_dir)
                topics = sorted({b.topic for b in source.profile.bindings.values()})
                recorder = await asyncio.create_subprocess_exec(
                    "ros2", "bag", "record", "--disable-keyboard-controls",
                    "-o", str(record_dir.resolve()), "--topics", *topics,
                    start_new_session=True)
            app.state.recorder = recorder
            yield
        finally:
            if recorder and recorder.returncode is None:
                recorder.send_signal(signal.SIGINT)
                try:
                    await asyncio.wait_for(recorder.wait(), 10)
                except asyncio.TimeoutError:
                    recorder.kill()
                    await recorder.wait()
            task.cancel()
            await asyncio.gather(task, return_exceptions=True)
            if ros:
                source.node.destroy_node()
                source.ros.try_shutdown()
            elif warehouse or gazebo:
                source.close()

    app = FastAPI(lifespan=lifespan, docs_url=None, redoc_url=None)
    app.add_middleware(TrustedHostMiddleware, allowed_hosts=["localhost", "127.0.0.1"])
    app.mount("/static", StaticFiles(directory=STATIC))

    @app.get("/")
    def index():
        return FileResponse(STATIC / "index.html")

    @app.get("/api/analysis")
    async def analysis(session: str = "", after: int = 0):
        source = app.state.source
        nodes = app.state.nodes
        demo = None if ros else source.mission.demo if warehouse or gazebo else source
        feeds = source.feeds.values() if ros else ([nodes.odom] if warehouse or gazebo else [])
        now = time.monotonic()
        topics = [dict(topic=f.binding.topic, **f.read(now)[1]) for f in feeds]
        recording = demo.recorder.read(session,after) if demo else None
        return JSONResponse(dict(process=app.state.stats.read(),topics=topics,
                                 plan=round(demo.plan_ms,2) if demo else None,
                                 recording=recording), headers={"Cache-Control":"no-store"})

    @app.get("/api/topics")
    async def topics():
        src = app.state.source
        return dict(ros=ros, types=TYPES, graph=src.graph() if ros else {},
                    available=list(src.classes) if ros else [],
                    revision=src.revision if ros else 0,
                    profile=src.profile if ros else defaults({}))

    @app.post("/api/topics")
    async def apply(edit: Change, request: Request):
        if not ros or request.headers.get("origin") != "http://" + request.headers["host"]:
            raise HTTPException(403)
        if app.state.recorder and app.state.recorder.returncode is None:
            raise HTTPException(409, "錄製中，請先停止伺服器再切換訂閱")
        await app.state.source.reconfigure(edit)
        return {"revision": app.state.source.revision}

    @app.post("/api/preview")
    async def preview(edit: Edit, request: Request):
        if ros or request.headers.get("origin") != "http://" + request.headers["host"]:
            raise HTTPException(403)
        source = app.state.source
        demo = source.mission.demo if warehouse or gazebo else source
        if demo.revision != edit.revision:
            raise HTTPException(409, "場景已更新")
        demo.validate(edit.scene)
        return {"valid": True}

    @app.post("/api/scene")
    async def scene(edit: Edit, request: Request):
        if ros or request.headers.get("origin") != "http://" + request.headers["host"]:
            raise HTTPException(403)
        source = app.state.source
        demo = source.mission.demo if warehouse or gazebo else source
        async with app.state.planning:
            if demo.revision != edit.revision:
                raise HTTPException(409, "場景已更新")
            geometry = demo.validate(edit.scene)
            await asyncio.to_thread(geometry.prepare)
            # The mission can move or reset while this edit is being prepared.
            demo.edit(edit,geometry)
        if state_file:
            try:
                state_file.parent.mkdir(exist_ok=True, parents=True)
                tmp = state_file.with_suffix(".tmp")
                tmp.write_text(edit.scene.model_dump_json())
                tmp.replace(state_file)
                app.state.saved = True
            except OSError:
                logging.exception("Unable to save warehouse")
                app.state.saved = False
        return app.state.source.snapshot()

    @app.post("/api/{op}")
    async def action(op: str, request: Request):
        if ros or request.headers.get("origin") != "http://" + request.headers["host"]:
            raise HTTPException(403)
        app.state.source.action(op)
        return {"accepted": True}

    @app.websocket("/ws/nodes")
    async def node_graph(ws: WebSocket):
        if ws.headers.get("origin") != "http://" + ws.headers["host"]:
            return await ws.close()
        await ws.accept()
        compact = ws.query_params.get("delta") == "1"
        previous = None
        try:
            while True:
                if await ws.receive_text() != "scan":
                    return await ws.close(code=1008)
                try:
                    graph = await app.state.nodes.snapshot()
                except Exception:
                    logging.exception("ROS graph discovery failed")
                    graph = {"error": "無法讀取 ROS 2 Graph"}
                revision = graph.get("revision")
                if compact and revision is not None and previous == revision:
                    del graph["nodes"]
                previous = revision
                await ws.send_json(graph)
        except WebSocketDisconnect:
            pass

    @app.websocket("/ws")
    async def stream(ws: WebSocket):
        if ws.headers.get("origin") != "http://" + ws.headers["host"]:
            return await ws.close()
        await ws.accept()
        # Only opt-in viewers merge deltas. Each connection starts with a full frame.
        compact = ws.query_params.get("delta") == "1"
        previous = {}
        try:
            while True:
                data = app.state.source.snapshot()
                data["saved"] = app.state.saved
                recorder = app.state.recorder
                if recorder:
                    data["recording"] = recorder.returncode is None
                if compact:
                    if not ros:
                        source = app.state.source
                        demo = source.mission.demo if warehouse or gazebo else source
                        data["events"] = demo.history
                    # Snapshot containers are replaced, not mutated, between frames.
                    changes = {k:v for k,v in data.items() if k not in previous or previous[k]!=v}
                    previous = data
                    await ws.send_json(changes)
                else:
                    await ws.send_json(data)
                await asyncio.sleep(.1)
        except WebSocketDisconnect:
            pass
    return app


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument("--ros", action="store_true")
    modes.add_argument("--warehouse", action="store_true")
    modes.add_argument("--gazebo", action="store_true")
    parser.add_argument("--state-file", type=Path)
    parser.add_argument("--port", type=int, default=8080)
    parser.add_argument("--profile", type=Path)
    parser.add_argument("--record-dir", type=Path, help="record the --ros profile to a new bag")
    args = parser.parse_args()
    if args.record_dir and not args.ros:
        parser.error("--record-dir requires --ros")
    if args.profile and not args.ros:
        parser.error("--profile requires --ros")
    profile = Profile.model_validate_json(args.profile.read_text()) if args.profile else None
    uvicorn.run(create_app(args.ros, profile, args.warehouse, args.gazebo, args.record_dir, args.state_file), host="127.0.0.1", port=args.port)
