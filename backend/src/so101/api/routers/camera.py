"""相机路由。"""
from __future__ import annotations

import fcntl
import glob
import os
import struct
from pathlib import Path
from typing import Any

from fastapi import APIRouter, HTTPException, Query, Request
from fastapi.responses import Response, StreamingResponse

from so101 import config
from so101.hardware.camera_hub import CAMERA_GST, camera_hub

router = APIRouter(tags=["camera"])

VIDIOC_QUERYCAP = 0x80685600
VIDIOC_ENUM_FMT = 0xC0405602
V4L2_BUF_TYPE_VIDEO_CAPTURE = 1
V4L2_CAP_VIDEO_CAPTURE = 0x00000001
V4L2_CAP_DEVICE_CAPS = 0x80000000
RGB_FOURCCS = {"MJPG", "YUYV", "UYVY", "RGB3", "BGR3", "NV12", "YU12", "H264"}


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
    """关闭所有相机管线。"""
    camera_hub.shutdown()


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
        if any(f in ("MJPG", "YUYV", "RGB3", "BGR3") for f in fourccs):
            rgb_devices.append({"device": path, "name": f"{base_name} [RGB]"})
        elif any(f in RGB_FOURCCS for f in fourccs) or not fourccs:
            other_devices.append({"device": path, "name": base_name})
    devices = rgb_devices if rgb_devices else other_devices
    return {"devices": devices}


@router.get("/api/camera/stream")
async def camera_stream(
    request: Request,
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
    return StreamingResponse(
        camera_hub.aiter_mjpeg(
            device,
            width,
            height,
            fps,
            rotate,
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
