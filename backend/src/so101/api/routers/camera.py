"""相机路由。"""
from __future__ import annotations

import asyncio
import fcntl
import glob
import io
import os
import struct
import time
from pathlib import Path
from typing import Any

from fastapi import APIRouter, HTTPException, Query, Request, WebSocket, WebSocketDisconnect
from fastapi.responses import Response, StreamingResponse
from pydantic import BaseModel

from so101.core import config
from so101.hardware.camera_hub import (
    CAMERA_GST,
    apply_v4l2_locks,
    camera_hub,
    load_camera_lock_config,
    probe_v4l2_controls,
    save_camera_lock_config,
)

router = APIRouter(tags=["camera"])

VIDIOC_QUERYCAP = 0x80685600
VIDIOC_ENUM_FMT = 0xC0405602
V4L2_BUF_TYPE_VIDEO_CAPTURE = 1
V4L2_CAP_VIDEO_CAPTURE = 0x00000001
V4L2_CAP_DEVICE_CAPS = 0x80000000
RGB_FOURCCS = {"MJPG", "YUYV", "UYVY", "RGB3", "BGR3", "NV12", "YU12", "H264"}


def _camera_device_name(path: str) -> str:
    try:
        real_name = Path(path).resolve().name
        return Path(f"/sys/class/video4linux/{real_name}/name").read_text(
            encoding="utf-8"
        ).strip()
    except OSError:
        return ""


def _camera_capture_capable(path: str) -> bool:
    """排除 UVC 的 metadata 节点(如 /dev/video1),只保留可采集视频的设备。"""
    try:
        fd = os.open(path, os.O_RDWR | os.O_NONBLOCK)
    except OSError:
        return False
    try:
        buf = bytearray(104)
        fcntl.ioctl(fd, VIDIOC_QUERYCAP, buf, True)
        capabilities = struct.unpack_from("<I", buf, 84)[0]
        device_caps = struct.unpack_from("<I", buf, 88)[0]
        effective = device_caps if capabilities & V4L2_CAP_DEVICE_CAPS else capabilities
        return bool(effective & V4L2_CAP_VIDEO_CAPTURE)
    except OSError:
        return True
    finally:
        os.close(fd)


def _check_camera_device(device: str) -> str:
    if not config.CAMERA_DEVICE_RE.fullmatch(device) or not Path(device).exists():
        raise HTTPException(status_code=404, detail=f"相机设备不存在: {device}")
    return device


async def shutdown_camera() -> None:
    """关闭所有相机与配对深度采集管线。"""
    camera_hub.shutdown()
    try:
        from so101.hardware.depth_cam import depth_hub
        depth_hub.shutdown()
    except Exception:
        pass


def _camera_fourccs(path: str) -> list[str]:
    """枚举 V4L2 节点支持的像素格式 FourCC，用于识别 RGB 彩色节点并排除 Z16 深度节点。"""
    fourccs: list[str] = []
    try:
        fd = os.open(path, os.O_RDWR | os.O_NONBLOCK)
    except OSError:
        return fourccs
    try:
        for idx in range(16):
            buf = bytearray(64)
            struct.pack_into("<II", buf, 0, idx, V4L2_BUF_TYPE_VIDEO_CAPTURE)
            try:
                fcntl.ioctl(fd, VIDIOC_ENUM_FMT, buf, True)
            except OSError:
                break
            pf = buf[44:48].decode("ascii", "replace").strip()
            if pf:
                fourccs.append(pf)
    finally:
        os.close(fd)
    return fourccs


@router.get("/api/camera/devices")
def camera_devices() -> dict[str, Any]:
    # 建立 /dev/videoN -> /dev/v4l/by-id/... 稳定符号链接反查表，防止拔插/重启后设备号漂移
    by_id_map: dict[str, str] = {}
    for link in sorted(glob.glob("/dev/v4l/by-id/*")):
        if not config.CAMERA_DEVICE_RE.fullmatch(link):
            continue
        try:
            real_path = str(Path(link).resolve())
            by_id_map.setdefault(real_path, link)
        except OSError:
            continue

    paths = sorted(
        glob.glob("/dev/video*"),
        key=lambda path: int(Path(path).name[5:]) if Path(path).name[5:].isdigit() else 0,
    )
    rgb_devices: list[dict[str, str]] = []
    other_devices: list[dict[str, str]] = []
    for path in paths:
        if not _camera_capture_capable(path):
            continue
        fourccs = _camera_fourccs(path)
        # 跳过纯 16-bit 深度节点（如 Orbbec Gemini 335 的 /dev/video0 Z16），避免选错黑屏
        if fourccs and all(f in ("Z16", "Y16", "GREY", "BA81") for f in fourccs):
            continue
        base_name = _camera_device_name(path) or path
        stable_path = by_id_map.get(path, path)
        suffix = f" ({Path(path).name})" if stable_path != path else ""
        if any(f in ("MJPG", "YUYV", "RGB3", "BGR3") for f in fourccs):
            rgb_devices.append({"device": stable_path, "name": f"{base_name} [RGB]{suffix}"})
        elif any(f in RGB_FOURCCS for f in fourccs) or not fourccs:
            other_devices.append({"device": stable_path, "name": f"{base_name}{suffix}"})
    devices = rgb_devices if rgb_devices else other_devices
    return {"devices": devices}


def _transcode_preview_jpeg(raw_jpg: bytes, quality: int, max_width: int = 0) -> bytes:
    """远程弱网预览按需轻量重压缩（不改动原始 30fps 录制管线），单帧压缩后可缩小 3~4 倍带宽。"""
    try:
        from PIL import Image

        with Image.open(io.BytesIO(raw_jpg)) as im:
            if max_width > 0 and im.width > max_width:
                ratio = max_width / float(im.width)
                im = im.resize((max_width, max(1, int(round(im.height * ratio)))), Image.Resampling.BILINEAR)
            out = io.BytesIO()
            im.save(out, format="JPEG", quality=quality, optimize=False)
            return out.getvalue()
    except Exception:
        return raw_jpg


@router.websocket("/ws/camera")
async def camera_ws_stream(
    ws: WebSocket,
    device: str = Query(""),
    width: int = Query(640, ge=160, le=1920),
    height: int = Query(480, ge=120, le=1080),
    fps: int = Query(30, ge=1, le=60),
    rotate: int = Query(0, ge=0, le=270),
    max_fps: int = Query(30, ge=1, le=60),
    quality: int = Query(0, ge=0, le=95),
    max_width: int = Query(0, ge=0, le=1920),
) -> None:
    """拉取确认（Pull-ACK）零积压实时相机流：在途永远最多 1 帧，彻底根治远程代理/弱网下的 TCP 缓冲延迟漂移。"""
    from so101.core.auth import AUTH_COOKIE_NAME, is_allowed_ws_origin, verify_token_for_user
    from so101.repositories import user_repo

    if not is_allowed_ws_origin(ws.headers):
        await ws.close(code=4403)
        return
    token = (ws.cookies.get(AUTH_COOKIE_NAME) or "").strip()
    _, user = verify_token_for_user(token, user_repo, use_cache=True)
    if user is None:
        await ws.close(code=4401)
        return
    if CAMERA_GST is None or not device.strip() or rotate not in (0, 90, 180, 270):
        await ws.close(code=1008)
        return
    if not config.CAMERA_DEVICE_RE.fullmatch(device) or not Path(device).exists():
        await ws.close(code=1008)
        return

    await ws.accept()
    worker = camera_hub.get_worker(device, width, height, fps, rotate)
    try:
        await asyncio.to_thread(worker.ensure_started)
    except Exception:
        await ws.close(code=1011)
        return

    worker.add_client()
    waiter = worker.register_async_waiter()
    min_interval = 1.0 / float(max(1, min(60, max_fps)))
    eff_quality = int(quality) if 35 <= int(quality) <= 88 else 0
    eff_max_w = int(max_width) if 160 <= int(max_width) < width else 0
    last_sent_seq = max(0, worker.current_seq() - 1)
    last_sent_ts = 0.0
    try:
        while True:
            # 1. 事件唤醒等待最新一帧（零轮询空转，跳过客户端消费期间产生的所有陈旧中间帧）
            jpg: bytes | None = None
            seq = last_sent_seq
            while True:
                now = time.monotonic()
                wait_left = min_interval - (now - last_sent_ts)
                if wait_left > 0.002:
                    await asyncio.sleep(min(wait_left, 0.05))
                    continue
                waiter[1].clear()
                s, frame, closed, needs_restart = worker.peek_state(last_sent_seq, stall_s=3.5)
                if closed:
                    next_worker = camera_hub.get_active_worker(device)
                    if next_worker is None:
                        next_worker = camera_hub.get_worker(device, width, height, fps, rotate)
                    worker.unregister_async_waiter(waiter)
                    worker.remove_client()
                    worker = next_worker
                    worker.add_client()
                    waiter = worker.register_async_waiter()
                    try:
                        await asyncio.to_thread(worker.ensure_started)
                    except Exception:
                        await asyncio.sleep(0.5)
                    last_sent_seq = min(last_sent_seq, max(0, worker.current_seq() - 1))
                    continue
                if frame is not None:
                    seq = s
                    jpg = frame
                    break
                if needs_restart:
                    try:
                        await asyncio.to_thread(worker.ensure_started, None, stall_s=3.5)
                    except Exception:
                        await asyncio.sleep(0.5)
                        continue
                try:
                    await asyncio.wait_for(waiter[1].wait(), timeout=0.4)
                except asyncio.TimeoutError:
                    pass

            last_sent_seq = seq
            last_sent_ts = time.monotonic()
            out_bytes = (
                await asyncio.to_thread(_transcode_preview_jpeg, jpg, eff_quality, eff_max_w)
                if (eff_quality > 0 or eff_max_w > 0)
                else jpg
            )
            await ws.send_bytes(out_bytes)
            # 2. 等待客户端渲染完本帧并回传 1 字节 ACK，再取下一帧最新画面（杜绝远程缓冲积压不同步）
            try:
                await asyncio.wait_for(ws.receive_text(), timeout=8.0)
            except asyncio.TimeoutError:
                break
    except WebSocketDisconnect:
        return
    except Exception:
        return
    finally:
        worker.unregister_async_waiter(waiter)
        worker.remove_client()


@router.get("/api/camera/stream")
async def camera_stream(
    request: Request,
    device: str = Query(""),
    width: int = Query(640, ge=160, le=1920),
    height: int = Query(480, ge=120, le=1080),
    fps: int = Query(30, ge=1, le=60),
    rotate: int = Query(180, ge=0, le=270),
    max_fps: int = Query(30, ge=1, le=60),
) -> StreamingResponse:
    if CAMERA_GST is None:
        raise HTTPException(status_code=503, detail="主机未安装 GStreamer(gst-launch-1.0)")
    if rotate not in (0, 90, 180, 270):
        raise HTTPException(status_code=400, detail="rotate 仅支持 0/90/180/270")
    if not device.strip():
        raise HTTPException(status_code=400, detail="未指定相机设备，请先在「相机」页面选择腕部相机")
    _check_camera_device(device)
    return StreamingResponse(
        camera_hub.aiter_mjpeg(
            device,
            width,
            height,
            fps,
            rotate,
            max_fps=max_fps,
            is_disconnected=request.is_disconnected,
        ),
        media_type="multipart/x-mixed-replace; boundary=frame",
        headers={
            "Cache-Control": "no-store, no-cache, must-revalidate",
            "Pragma": "no-cache",
            "X-Accel-Buffering": "no",
        },
    )


@router.get("/api/camera/health")
def camera_health(device: str | None = Query(None)) -> dict[str, Any]:
    """查看相机采集管线运行状态。"""
    return camera_hub.health(device)


@router.get("/api/camera/snapshot")
def camera_snapshot(device: str | None = Query(None)) -> Response:
    """抓取单帧图像。"""
    if CAMERA_GST is None:
        raise HTTPException(status_code=503, detail="主机未安装 GStreamer(gst-launch-1.0)")
    if device is not None:
        _check_camera_device(device)
    try:
        jpg = camera_hub.capture_fresh_jpeg(device=device, after_seq=0, timeout_s=3.5)
    except Exception as exc:
        raise HTTPException(status_code=503, detail=f"获取相机画面失败: {exc}") from exc
    return Response(content=jpg, media_type="image/jpeg", headers={"Cache-Control": "no-store"})


class CameraLockControlsRequest(BaseModel):
    device: str | None = None
    enabled: bool = True
    lock_awb: bool = True
    white_balance_temperature: int | None = None
    lock_ae: bool = True
    exposure_absolute: int | None = None
    lock_af: bool = True
    focus_absolute: int | None = None
    capture_current: bool = False


@router.get("/api/camera/controls")
def get_camera_controls(device: str | None = Query(None)) -> dict[str, Any]:
    """查询相机支持的 V4L2 AF/AE/AWB 控制项及当前锁定配置。"""
    dev = device or camera_hub.get_default_camera_params(1)[0]
    if dev:
        _check_camera_device(dev)
    return {
        "ok": True,
        "device": dev,
        "lock_config": load_camera_lock_config(),
        "controls": probe_v4l2_controls(dev) if dev else {},
    }


@router.post("/api/camera/controls")
def update_camera_controls(req: CameraLockControlsRequest) -> dict[str, Any]:
    """保存并立即下发相机 AF/AE/AWB 锁定参数。"""
    dev = req.device or camera_hub.get_default_camera_params(1)[0]
    if dev:
        _check_camera_device(dev)
    updates = req.model_dump(exclude={"device", "capture_current"})
    if dev and req.enabled:
        probed = probe_v4l2_controls(dev)
        for key in ("exposure_absolute", "white_balance_temperature", "focus_absolute"):
            if (req.capture_current or updates.get(key) is None) and key in probed:
                updates[key] = int(probed[key]["value"])
    cfg = save_camera_lock_config(updates)
    apply_res = (
        apply_v4l2_locks(dev, cfg, restore_auto=True)
        if dev
        else {"enabled": cfg["enabled"], "applied": {}, "skipped": []}
    )
    return {
        "ok": True,
        "device": dev,
        "lock_config": cfg,
        "apply_result": apply_res,
        "controls": probe_v4l2_controls(dev) if dev else {},
    }


@router.get("/api/camera/depth/status")
def camera_depth_status(device: str | None = Query(None)) -> dict[str, Any]:
    """查询指定 RGB 相机是否具备自动配对的 Z16 深度通道及运行状态。"""
    from so101.hardware.depth_cam import depth_hub

    dev = device or camera_hub.get_default_camera_params(1)[0]
    if dev:
        _check_camera_device(dev)
    return depth_hub.status_for_rgb(dev)


@router.get("/api/camera/depth/preview")
def camera_depth_preview(
    device: str | None = Query(None),
    rotate: int | None = Query(None),
    min_mm: float = Query(70.0, ge=40.0, le=500.0),
    max_mm: float = Query(420.0, ge=120.0, le=1200.0),
    quality: int = Query(78, ge=40, le=95),
) -> Response:
    """抓取一帧对齐深度图并渲染为伪彩 JPEG 预览（支持透传未保存旋转角）。"""
    from so101.domain.rgbd_perception import render_depth_colormap_jpeg
    from so101.hardware.depth_cam import depth_hub

    dev = device or camera_hub.get_default_camera_params(1)[0]
    if not dev:
        raise HTTPException(status_code=404, detail="尚未配置腕部相机")
    _check_camera_device(dev)
    _, cam_w, cam_h, cam_rot = camera_hub.get_camera_params_for_device(dev)
    eff_rot = (int(rotate) % 360) if rotate is not None else cam_rot
    frame = depth_hub.capture_for_rgb(
        dev, width=cam_w, height=cam_h, rotate=eff_rot, timeout_s=2.5, temporal_frames=2
    )
    if frame is None:
        raise HTTPException(status_code=503, detail="当前相机不支持或未能获取配对深度图")
    jpg = render_depth_colormap_jpeg(frame, min_mm=min_mm, max_mm=max_mm, quality=quality)
    return Response(content=jpg, media_type="image/jpeg", headers={"Cache-Control": "no-store"})


@router.get("/api/camera/depth/probe")
def camera_depth_probe(
    u: float = Query(..., ge=0.0, le=1000.0),
    v: float = Query(..., ge=0.0, le=1000.0),
    device: str | None = Query(None),
    rotate: int | None = Query(None),
) -> dict[str, Any]:
    """探测指定归一化坐标 (u, v) 处的实测深度距离与扫描位 3D 高度（支持透传未保存旋转角）。"""
    import json as _json
    from so101.domain.rgbd_perception import probe_pixel_3d
    from so101.hardware.depth_cam import depth_hub
    from so101.repositories import settings_repo

    dev = device or camera_hub.get_default_camera_params(1)[0]
    if not dev:
        raise HTTPException(status_code=404, detail="尚未配置腕部相机")
    _check_camera_device(dev)
    _, cam_w, cam_h, cam_rot = camera_hub.get_camera_params_for_device(dev)
    eff_rot = (int(rotate) % 360) if rotate is not None else cam_rot
    frame = depth_hub.capture_for_rgb(
        dev, width=cam_w, height=cam_h, rotate=eff_rot, timeout_s=2.5, temporal_frames=3
    )
    if frame is None:
        raise HTTPException(status_code=503, detail="当前相机不支持或未能获取配对深度图")
    calib = None
    try:
        raw_cal = settings_repo.get("handeye_calibration_json")
        if raw_cal:
            calib = _json.loads(raw_cal)
    except Exception:
        calib = None
    return probe_pixel_3d(frame, calib, u, v)


@router.get("/api/camera/depth/pointcloud")
def camera_depth_pointcloud(
    device: str | None = Query(None),
    max_points: int = Query(2200, ge=200, le=5000),
) -> dict[str, Any]:
    """获取当前深度帧投影至机械臂基坐标系（米）的轻量 3D 点云，供前端 3D 控制台叠加渲染。"""
    import json as _json
    from so101.domain.rgbd_perception import extract_pointcloud_for_viewer
    from so101.hardware.depth_cam import depth_hub
    from so101.hardware.runtime import runtime as _rt
    from so101.repositories import settings_repo

    dev = device or camera_hub.get_default_camera_params(1)[0]
    if not dev:
        raise HTTPException(status_code=404, detail="尚未配置腕部相机")
    _check_camera_device(dev)
    _, cam_w, cam_h, cam_rot = camera_hub.get_camera_params_for_device(dev)
    frame = depth_hub.capture_for_rgb(
        dev, width=cam_w, height=cam_h, rotate=cam_rot, timeout_s=2.5, temporal_frames=2
    )
    if frame is None:
        raise HTTPException(status_code=503, detail="当前相机不支持或未能获取配对深度图")
    calib = None
    try:
        raw_cal = settings_repo.get("handeye_calibration_json")
        if raw_cal:
            calib = _json.loads(raw_cal)
    except Exception:
        calib = None
    live_ticks: dict[int, int] | None = None
    try:
        t_snap, _ = _rt.get_live_motion_snapshot()
        if isinstance(t_snap, dict) and len(t_snap) >= 5:
            live_ticks = {int(k): int(v) for k, v in t_snap.items()}
    except Exception:
        live_ticks = None
    return extract_pointcloud_for_viewer(frame, calib, curr_ticks=live_ticks, max_points=max_points)


@router.get("/api/camera/depth/elevation")
def camera_depth_elevation(device: str | None = Query(None)) -> dict[str, Any]:
    """返回当前扫描位工作区 2.5D 高度图中的凸起物体/容器高度摘要。"""
    import json as _json
    from so101.domain.rgbd_perception import build_elevation_map
    from so101.hardware.depth_cam import depth_hub
    from so101.repositories import settings_repo

    dev = device or camera_hub.get_default_camera_params(1)[0]
    if not dev:
        raise HTTPException(status_code=404, detail="尚未配置腕部相机")
    _check_camera_device(dev)
    _, cam_w, cam_h, cam_rot = camera_hub.get_camera_params_for_device(dev)
    frame = depth_hub.capture_for_rgb(
        dev, width=cam_w, height=cam_h, rotate=cam_rot, timeout_s=2.5, temporal_frames=3
    )
    if frame is None:
        raise HTTPException(status_code=503, detail="当前相机不支持或未能获取配对深度图")
    calib = None
    try:
        raw_cal = settings_repo.get("handeye_calibration_json")
        if raw_cal:
            calib = _json.loads(raw_cal)
    except Exception:
        calib = None
    emap = build_elevation_map(frame, calib)
    if emap is None:
        return {"ok": False, "objects": []}
    return {
        "ok": True,
        "valid_cells": emap.valid_cells,
        "cell_mm": emap.cell_mm,
        "objects": emap.extract_scene_height_summary(),
    }
