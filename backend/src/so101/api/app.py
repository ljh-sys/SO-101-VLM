"""FastAPI 应用工厂与静态托管。"""
from __future__ import annotations

from contextlib import asynccontextmanager
from typing import Any, AsyncIterator

from fastapi import FastAPI, HTTPException, Request
from fastapi.responses import FileResponse, JSONResponse
from fastapi.staticfiles import StaticFiles

from so101 import config
from so101.api.routers import agent, calibration, camera, grasp_calib, servo, settings, sim, teach
from so101.container import build_container
from so101.core.errors import AppError
from so101.hardware.mujoco_sim import mujoco_sim
from so101.hardware.runtime import runtime

SPA_ROUTES = ("/", "/teach", "/settings", "/camera", "/agent", "/arm", "/sim", "/calibration", "/grasp-calib")


def _prewarm_background(cancel_event: Any) -> None:
    """后台预热 MuJoCo 物理仿真与主相机，确保首次打开页面即秒出画面。"""
    import logging
    from pathlib import Path
    from so101.hardware.camera_hub import CAMERA_GST, camera_hub
    from so101.repositories import settings_repo

    # 稍等端口绑定完成；若端口被占用导致 uvicorn 立即进入 shutdown，则直接取消预热
    if cancel_event.wait(0.6):
        return

    log = logging.getLogger(__name__)
    if not cancel_event.is_set():
        try:
            runtime.startup_autoconnect()
        except Exception as exc:
            log.warning("串口自动连接失败: %s", exc)
    if mujoco_sim.available and not cancel_event.is_set():
        try:
            mujoco_sim.ensure_started()
        except Exception as exc:
            log.warning("MuJoCo 预热失败: %s", exc)
    if CAMERA_GST is not None and not cancel_event.is_set():
        try:
            dev = settings_repo.get("camera_device") or ""
            if dev.startswith("/dev/video") and Path(dev).exists():
                res = settings_repo.get("camera_resolution") or "640x480"
                parts = res.lower().split("x")
                w = int(parts[0]) if len(parts) == 2 and parts[0].isdigit() else 640
                h = int(parts[1]) if len(parts) == 2 and parts[1].isdigit() else 480
                rot_s = settings_repo.get("camera_rotation") or "0"
                rot = int(rot_s) if rot_s.isdigit() else 0
                camera_hub.get_worker(dev, w, h, 30, rot).ensure_started()
        except Exception as exc:
            log.warning("主相机预热失败: %s", exc)


@asynccontextmanager
async def _lifespan(_app: FastAPI) -> AsyncIterator[None]:
    """管理串口自动连接、仿真/相机后台常驻预热与关闭清理（不阻塞 8000 端口监听）。"""
    import threading
    cancel_prewarm = threading.Event()
    threading.Thread(target=_prewarm_background, args=(cancel_prewarm,), daemon=True, name="prewarm").start()
    try:
        yield
    finally:
        cancel_prewarm.set()
        await camera.shutdown_camera()
        mujoco_sim.shutdown()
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
    app.include_router(sim.router)
    app.include_router(calibration.router)
    app.include_router(grasp_calib.router)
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
