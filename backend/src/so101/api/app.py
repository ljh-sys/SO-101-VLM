"""FastAPI 应用工厂与静态托管。"""
from __future__ import annotations

from contextlib import asynccontextmanager
from typing import Any, AsyncIterator

from fastapi import FastAPI, HTTPException, Request
from fastapi.middleware.gzip import GZipMiddleware
from fastapi.responses import FileResponse, JSONResponse
from fastapi.staticfiles import StaticFiles

from so101.core import config
from so101.api.routers import agent, auth, calibration, camera, dataset, policy, servo, settings, teach
from so101.container import build_container
from so101.core.app_config import get_app_config
from so101.core.auth import (
    AUTH_COOKIE_NAME,
    reset_request_user,
    set_active_operator,
    set_request_user,
    verify_token_for_user,
)
from so101.core.errors import AppError
from so101.hardware.runtime import runtime
from so101.repositories import database, user_repo

SPA_ROUTES = ("/", "/login", "/teach", "/settings", "/camera", "/agent", "/dataset", "/policy", "/arm", "/calibration")
_PUBLIC_API_PATHS = frozenset(
    {
        "/api/auth/login",
        "/api/auth/register",
        "/api/auth/logout",
        "/api/auth/status",
    }
)


def _prewarm_background(cancel_event: Any) -> None:
    """后台预热串口连接与主相机，确保首次打开页面即秒出画面。"""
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
    if CAMERA_GST is not None and not cancel_event.is_set():
        try:
            dev = settings_repo.get("camera_device") or ""
            if config.CAMERA_DEVICE_RE.fullmatch(dev) and Path(dev).exists():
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
    """管理串口自动连接、主相机后台常驻预热与关闭清理（不阻塞 8000 端口监听）。"""
    import threading
    cancel_prewarm = threading.Event()
    threading.Thread(target=_prewarm_background, args=(cancel_prewarm,), daemon=True, name="prewarm").start()
    try:
        yield
    finally:
        cancel_prewarm.set()
        await camera.shutdown_camera()
        runtime.shutdown()
        database.close()


class _SelectiveGZipMiddleware:
    """对静态资源与常规 JSON 响应启用 GZip 压缩（静态资源自动内存缓存 level-9 压缩体），跳过实时视频流/SSE 避免缓冲延迟。"""

    _SKIP_PREFIXES = ("/api/camera/stream", "/api/agent/stream", "/api/dataset/stream")
    _CACHE_PREFIXES = ("/assets/", "/robot/")
    _CACHE_MAX_BYTES = 2 * 1024 * 1024  # 单文件 <= 2MB 才缓存压缩体（涵盖全部 JS/CSS 与 836KB 3D 合并包）

    def __init__(self, app: Any, minimum_size: int = 1024, compresslevel: int = 6) -> None:
        self._raw_app = app
        self._gzip_app = GZipMiddleware(app, minimum_size=minimum_size, compresslevel=compresslevel)
        # path -> (mtime_ns, content_type, gz_bytes)
        self._static_gz_cache: dict[str, tuple[int, str, bytes]] = {}

    def _try_get_cached_static_gz(self, path: str) -> tuple[str, bytes] | None:
        import gzip
        import mimetypes

        if path.startswith("/assets/"):
            rel = path[len("/assets/"):]
            base = config.FRONTEND_DIST / "assets"
        elif path.startswith("/robot/"):
            rel = path[len("/robot/"):]
            base = config.FRONTEND_DIST / "robot"
        else:
            return None
        if not rel or ".." in rel or rel.startswith("/"):
            return None
        target = (base / rel).resolve()
        try:
            target.relative_to(base.resolve())
        except ValueError:
            return None
        if not target.is_file():
            return None
        try:
            st = target.stat()
        except OSError:
            return None
        if st.st_size < 1024 or st.st_size > self._CACHE_MAX_BYTES:
            return None
        hit = self._static_gz_cache.get(path)
        if hit is not None and hit[0] == st.st_mtime_ns:
            return hit[1], hit[2]
        try:
            raw = target.read_bytes()
        except OSError:
            return None
        gz = gzip.compress(raw, compresslevel=9)
        ctype, _ = mimetypes.guess_type(str(target))
        if not ctype:
            ctype = "application/octet-stream"
        if len(self._static_gz_cache) >= 96:
            self._static_gz_cache.clear()
        self._static_gz_cache[path] = (st.st_mtime_ns, ctype, gz)
        return ctype, gz

    async def __call__(self, scope: dict[str, Any], receive: Any, send: Any) -> None:
        if scope.get("type") == "http":
            path = str(scope.get("path") or "")
            if any(path.startswith(prefix) for prefix in self._SKIP_PREFIXES):
                await self._raw_app(scope, receive, send)
                return
            if scope.get("method") == "GET" and any(path.startswith(prefix) for prefix in self._CACHE_PREFIXES):
                accept_enc = ""
                for k, v in scope.get("headers") or ():
                    if k.lower() == b"accept-encoding":
                        accept_enc = v.decode("latin1").lower()
                        break
                if "gzip" in accept_enc:
                    cached = self._try_get_cached_static_gz(path)
                    if cached is not None:
                        ctype, gz = cached
                        cache_ctl = (
                            "public, max-age=31536000, immutable"
                            if path.startswith("/assets/")
                            else "public, max-age=604800"
                        )
                        await send(
                            {
                                "type": "http.response.start",
                                "status": 200,
                                "headers": [
                                    (b"content-type", ctype.encode("latin1")),
                                    (b"content-encoding", b"gzip"),
                                    (b"content-length", str(len(gz)).encode("ascii")),
                                    (b"cache-control", cache_ctl.encode("ascii")),
                                    (b"vary", b"Accept-Encoding"),
                                ],
                            }
                        )
                        await send({"type": "http.response.body", "body": gz, "more_body": False})
                        return
            await self._gzip_app(scope, receive, send)
            return
        await self._raw_app(scope, receive, send)


def _spa_index() -> FileResponse:
    index = config.FRONTEND_DIST / "index.html"
    if not index.is_file():
        raise HTTPException(status_code=503, detail="前端未构建,请在 frontend 执行 npm run build")
    return FileResponse(index, headers={"Cache-Control": "no-cache"})


def _configure_logging(level_name: str) -> None:
    import logging
    import os
    from logging.handlers import RotatingFileHandler

    level = getattr(logging, level_name.upper(), logging.INFO)
    pkg_logger = logging.getLogger("so101")
    pkg_logger.setLevel(level)

    log_file = os.environ.get("SO101_LOG_FILE", "/tmp/so101-vlm.log").strip()
    if log_file and not any(isinstance(h, RotatingFileHandler) for h in pkg_logger.handlers):
        try:
            handler = RotatingFileHandler(
                log_file,
                maxBytes=10 * 1024 * 1024,
                backupCount=5,
                encoding="utf-8",
            )
            handler.setFormatter(
                logging.Formatter("%(asctime)s [%(levelname)s] %(name)s: %(message)s")
            )
            pkg_logger.addHandler(handler)
        except OSError:
            pass


def create_app() -> FastAPI:
    app_cfg = get_app_config().app
    _configure_logging(app_cfg.log_level)
    app = FastAPI(title=app_cfg.name, lifespan=_lifespan)
    app.add_middleware(_SelectiveGZipMiddleware, minimum_size=1024, compresslevel=5)
    container = build_container()

    @app.middleware("http")
    async def _static_cache_middleware(request: Request, call_next: Any) -> Any:
        response = await call_next(request)
        if request.method == "GET" and response.status_code == 200 and "cache-control" not in response.headers:
            path = request.url.path
            if path.startswith("/assets/"):
                response.headers["Cache-Control"] = "public, max-age=31536000, immutable"
            elif path.startswith("/robot/") or path in ("/favicon.png", "/so101-vlm-logo.png"):
                response.headers["Cache-Control"] = "public, max-age=604800"
        return response

    @app.get("/healthz", include_in_schema=False)
    def healthz() -> JSONResponse:
        db_ok, db_ms = database.ping()
        payload = {
            "ok": db_ok,
            "app": app_cfg.name,
            "db": {"driver": database.driver_name, "ok": db_ok, "latency_ms": db_ms, "pool": database.pool_stats()},
            "arm_connected": bool(runtime.status_snapshot().get("connected")),
        }
        return JSONResponse(status_code=200 if db_ok else 503, content=payload)

    @app.middleware("http")
    async def _auth_middleware(request: Request, call_next: Any) -> Any:
        path = request.url.path
        if not path.startswith("/api/") or path in _PUBLIC_API_PATHS:
            return await call_next(request)

        auth_header = request.headers.get("authorization") or ""
        token = auth_header[7:].strip() if auth_header.lower().startswith("bearer ") else (
            request.cookies.get(AUTH_COOKIE_NAME) or ""
        ).strip()
        _, user = verify_token_for_user(token, user_repo, use_cache=True)
        if user is None:
            return JSONResponse(status_code=401, content={"detail": "登录状态已失效，请重新登录"})

        set_active_operator(user["id"], user["username"])
        tokens = set_request_user(user["id"], user["username"])
        try:
            return await call_next(request)
        finally:
            reset_request_user(tokens)

    @app.exception_handler(AppError)
    async def _app_error_handler(_request: Request, exc: AppError) -> JSONResponse:
        return JSONResponse(status_code=exc.status_code, content={"detail": exc.detail})

    app.mount(
        "/assets",
        StaticFiles(directory=config.FRONTEND_DIST / "assets", check_dir=False),
        name="assets",
    )

    app.include_router(auth.router)
    app.include_router(servo.router)
    app.include_router(settings.router)
    app.include_router(camera.router)
    app.include_router(calibration.router)
    app.include_router(teach.create_router(container.teach_service))
    app.include_router(agent.create_router(container.agent_service))
    app.include_router(dataset.create_router(container.agent_service))
    app.include_router(policy.router)

    for route in SPA_ROUTES:
        app.add_api_route(route, _spa_index, methods=["GET"], include_in_schema=False)

    # URDF/STL 放 /robot，避开前端 /arm 路由
    app.mount(
        "/robot",
        StaticFiles(directory=config.FRONTEND_DIST / "robot", check_dir=False),
        name="robot-assets",
    )

    @app.get("/favicon.png", include_in_schema=False)
    def favicon() -> FileResponse:
        icon = config.FRONTEND_DIST / "favicon.png"
        if not icon.is_file():
            raise HTTPException(status_code=404)
        return FileResponse(icon, media_type="image/png")

    @app.get("/so101-vlm-logo.png", include_in_schema=False)
    def brand_logo() -> FileResponse:
        logo = config.FRONTEND_DIST / "so101-vlm-logo.png"
        if not logo.is_file():
            raise HTTPException(status_code=404)
        return FileResponse(logo, media_type="image/png")

    return app
