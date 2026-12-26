"""Local mission display. No ROS publishers or flight commands."""
import argparse
import asyncio
from topics import Change, Profile, ReadOnly, TYPES, defaults
from contextlib import asynccontextmanager
from pathlib import Path

import uvicorn
from mission import Demo, Edit
from fastapi import FastAPI, HTTPException, Request, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse
from fastapi.staticfiles import StaticFiles
from starlette.middleware.trustedhost import TrustedHostMiddleware

STATIC = Path(__file__).parent / "static"


def create_app(ros=False, profile=None):
    @asynccontextmanager
    async def lifespan(app):
        source = ReadOnly(profile) if ros else Demo()
        app.state.source = source
        task = asyncio.create_task(source.spin())
        try:
            yield
        finally:
            task.cancel()
            await asyncio.gather(task, return_exceptions=True)
            if ros:
                source.node.destroy_node()
                source.ros.try_shutdown()

    app = FastAPI(lifespan=lifespan, docs_url=None, redoc_url=None)
    app.add_middleware(TrustedHostMiddleware, allowed_hosts=["localhost", "127.0.0.1"])
    app.mount("/static", StaticFiles(directory=STATIC))

    @app.get("/")
    def index():
        return FileResponse(STATIC / "index.html")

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
        app.state.source.apply(edit)
        return {"revision": app.state.source.revision}

    @app.post("/api/scene")
    async def scene(edit: Edit, request: Request):
        if ros or request.headers.get("origin") != "http://" + request.headers["host"]:
            raise HTTPException(403)
        app.state.source.edit(edit)
        return app.state.source.snapshot()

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
    parser.add_argument("--profile", type=Path)
    args = parser.parse_args()
    if args.profile and not args.ros:
        parser.error("--profile requires --ros")
    profile = Profile.model_validate_json(args.profile.read_text()) if args.profile else None
    uvicorn.run(create_app(args.ros, profile), host="127.0.0.1", port=args.port)
