"""USB camera discovery, non-blocking MJPEG streaming, and snapshot routes via CameraHub."""
from __future__ import annotations

import fcntl
import glob
import os
import struct
from pathlib import Path
from typing import Any

from fastapi import APIRouter, HTTPException, Query
from fastapi.responses import Response, StreamingResponse

import config
from camera_hub import CAMERA_GST, camera_hub

router = APIRouter(tags=["camera"])

VIDIOC_QUERYCAP = 0x80685600
V4L2_CAP_VIDEO_CAPTURE = 0x00000001
V4L2_CAP_DEVICE_CAPS = 0x80000000


def _camera_device_name(path: str) -> str:
    try:
        return Path(f"/sys/class/video4linux/{Path(path).name}/name").read_text(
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
    """Stop all active CameraHub pipelines on server shutdown."""
    camera_hub.shutdown()


@router.get("/api/camera/devices")
def camera_devices() -> dict[str, Any]:
    paths = sorted(
        glob.glob("/dev/video*"),
        key=lambda path: int(Path(path).name[5:]) if Path(path).name[5:].isdigit() else 0,
    )
    devices = [
        {"device": path, "name": _camera_device_name(path) or path}
        for path in paths
        if _camera_capture_capable(path)
    ]
    return {"devices": devices}


@router.get("/api/camera/stream")
def camera_stream(
    device: str = Query("/dev/video0"),
    width: int = Query(640, ge=160, le=1920),
    height: int = Query(480, ge=120, le=1080),
    fps: int = Query(30, ge=1, le=60),
    rotate: int = Query(180, ge=0, le=270),
) -> StreamingResponse:
    if CAMERA_GST is None:
        raise HTTPException(status_code=503, detail="主机未安装 GStreamer(gst-launch-1.0)")
    if rotate not in (0, 90, 180, 270):
        raise HTTPException(status_code=400, detail="rotate 仅支持 0/90/180/270")
    _check_camera_device(device)
    worker = camera_hub.get_worker(device, width, height, fps, rotate)
    return StreamingResponse(
        worker.iter_mjpeg(),
        media_type="multipart/x-mixed-replace; boundary=frame",
        headers={"Cache-Control": "no-store"},
    )


@router.get("/api/camera/snapshot")
def camera_snapshot(device: str | None = Query(None)) -> Response:
    """Capture a single fresh JPEG frame without interrupting active browser video streams."""
    if CAMERA_GST is None:
        raise HTTPException(status_code=503, detail="主机未安装 GStreamer(gst-launch-1.0)")
    if device is not None:
        _check_camera_device(device)
    try:
        jpg = camera_hub.capture_fresh_jpeg(device=device, after_seq=0, timeout_s=3.5)
    except Exception as exc:
        raise HTTPException(status_code=503, detail=f"获取相机画面失败: {exc}") from exc
    return Response(content=jpg, media_type="image/jpeg", headers={"Cache-Control": "no-store"})
