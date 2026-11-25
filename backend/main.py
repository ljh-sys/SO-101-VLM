"""FastAPI entrypoint for the SO-101 servo control console."""
from __future__ import annotations

from contextlib import asynccontextmanager
from typing import AsyncIterator

from fastapi import FastAPI, HTTPException
from fastapi.responses import FileResponse
from fastapi.staticfiles import StaticFiles

import agent
import config
import teach
from routers import camera, servo, settings
from runtime import runtime


@asynccontextmanager
async def lifespan(_app: FastAPI) -> AsyncIterator[None]:
    """Manage serial bus autoconnect and clean hardware/camera shutdown."""
    runtime.startup_autoconnect()
    try:
        yield
    finally:
        await camera.shutdown_camera()
        runtime.shutdown()


app = FastAPI(title="SO-101 Servo Console", lifespan=lifespan)

app.mount(
    "/assets",
    StaticFiles(directory=config.FRONTEND_DIST / "assets", check_dir=False),
    name="assets",
)

app.include_router(servo.router)
app.include_router(settings.router)
app.include_router(camera.router)
app.include_router(
    teach.create_router(
        runtime.bus,
        runtime.ids,
        runtime.teach_mode,
        runtime.servos,
    )
)
app.include_router(
    agent.create_router(
        runtime.bus,
        runtime.ids,
        runtime.servos,
    )
)


def _spa_index() -> FileResponse:
    index = config.FRONTEND_DIST / "index.html"
    if not index.is_file():
        raise HTTPException(status_code=503, detail="前端未构建,请在 frontend 执行 npm run build")
    return FileResponse(index)


@app.get("/")
@app.get("/teach")
@app.get("/settings")
@app.get("/camera")
@app.get("/agent")
@app.get("/arm")
def spa_page() -> FileResponse:
    return _spa_index()


# URDF/STL 资源保持在 /robot 路径下，与前端路由 /arm 错开
app.mount(
    "/robot",
    StaticFiles(directory=config.FRONTEND_DIST / "robot", check_dir=False),
    name="robot-assets",
)


@app.get("/favicon.svg")
def favicon() -> FileResponse:
    svg = config.FRONTEND_DIST / "favicon.svg"
    if not svg.is_file():
        raise HTTPException(status_code=404)
    return FileResponse(svg, media_type="image/svg+xml")
