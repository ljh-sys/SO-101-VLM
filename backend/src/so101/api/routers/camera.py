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
from pydantic import BaseModel

from so101 import config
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


@router.get("/api/camera/stream")
async def camera_stream(
    request: Request,
    device: str = Query(""),
    width: int = Query(640, ge=160, le=1920),
    height: int = Query(480, ge=120, le=1080),
    fps: int = Query(30, ge=1, le=60),
    rotate: int = Query(180, ge=0, le=270),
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
