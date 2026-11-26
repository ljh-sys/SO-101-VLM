"""FastAPI 应用工厂与静态托管。"""
from __future__ import annotations

from contextlib import asynccontextmanager
from typing import AsyncIterator

from fastapi import FastAPI, HTTPException, Request
from fastapi.responses import FileResponse, JSONResponse
from fastapi.staticfiles import StaticFiles

from so101 import config
from so101.api.routers import agent, camera, servo, settings, teach
from so101.container import build_container
from so101.core.errors import AppError
from so101.hardware.runtime import runtime

SPA_ROUTES = ("/", "/teach", "/settings", "/camera", "/agent", "/arm")


@asynccontextmanager
async def _lifespan(_app: FastAPI) -> AsyncIterator[None]:
    """管理串口自动连接与关闭清理。"""
    runtime.startup_autoconnect()
    try:
        yield
    finally:
        await camera.shutdown_camera()
        runtime.shutdown()


def _spa_index() -> FileResponse:
    index = config.FRONTEND_DIST / "index.html"
    if not index.is_file():
        raise HTTPException(status_code=503, detail="前端未构建,请在 frontend 执行 npm run build")
    return FileResponse(index)


def create_app() -> FastAPI:
    app = FastAPI(title="SO-101 Servo Console", lifespan=_lifespan)
    container = build_container()

    @app.exception_handler(AppError)
    async def _app_error_handler(_request: Request, exc: AppError) -> JSONResponse:
        return JSONResponse(status_code=exc.status_code, content={"detail": exc.detail})

    app.mount(
        "/assets",
        StaticFiles(directory=config.FRONTEND_DIST / "assets", check_dir=False),
        name="assets",
    )

    app.include_router(servo.router)
    app.include_router(settings.router)
    app.include_router(camera.router)
    app.include_router(teach.create_router(container.teach_service))
    app.include_router(agent.create_router(container.agent_service))

    for route in SPA_ROUTES:
        app.add_api_route(route, _spa_index, methods=["GET"], include_in_schema=False)

    # URDF/STL 放 /robot，避开前端 /arm 路由
    app.mount(
        "/robot",
        StaticFiles(directory=config.FRONTEND_DIST / "robot", check_dir=False),
        name="robot-assets",
    )

    @app.get("/favicon.svg", include_in_schema=False)
    def favicon() -> FileResponse:
        svg = config.FRONTEND_DIST / "favicon.svg"
        if not svg.is_file():
            raise HTTPException(status_code=404)
        return FileResponse(svg, media_type="image/svg+xml")

    return app
