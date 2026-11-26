"""抓球精校路由：手动套球记录、悬停靶心采图/上传、扫描位视差解算与一键试抓。"""
from __future__ import annotations

import base64
import io
import logging
from typing import Any

from fastapi import APIRouter, HTTPException
from PIL import Image
from pydantic import BaseModel, Field

from so101 import kinematics, motion
from so101.domain.grasp_calib import (
    clear_grasp_calibration,
    load_grasp_calibration,
    save_grasp_calibration,
)
from so101.domain.handeye import pixel_to_robot_xy
from so101.domain.vision import detect_tabletop_objects, load_handeye_calibration
from so101.hardware.camera_hub import camera_hub
from so101.hardware.runtime import runtime
from so101.motion.calibrated_pick import execute_pick_xy
from so101.repositories import settings_repo

logger = logging.getLogger(__name__)
router = APIRouter(prefix="/api/grasp-calib", tags=["grasp-calib"])

_IMAGE_CACHE: dict[str, dict[str, Any]] = {}


def _read_live_pose() -> tuple[dict[int, int], dict[str, Any]]:
    bus = runtime.bus()
    with runtime.lock:
        servos = dict(runtime.state["servos"])
    fallback = {
        sid: int(servos.get(str(sid), {}).get("position") or kinematics.SAFE_HOME_TICKS[sid])
        for sid in range(1, 7)
    }
    ticks = motion.read_arm_ticks(bus, fallback)
    pose = kinematics.fk_ticks(ticks)
    joints = kinematics.joints_deg_from_ticks(ticks)
    pose["roll_deg"] = round(float(joints.get("wrist_roll", 0.0)), 1)
    pose["ticks"] = {str(k): int(v) for k, v in ticks.items()}
    return ticks, pose


def _decode_image_data_url(data_url: str) -> bytes:
    raw = (data_url or "").strip()
    if "," in raw and raw.startswith("data:"):
        raw = raw.split(",", 1)[1]
    try:
        return base64.b64decode(raw)
    except Exception as exc:
        raise HTTPException(status_code=400, detail=f"图片 Base64 解码失败: {exc}") from exc


def _inspect_jpeg(jpg: bytes, slot: str) -> dict[str, Any]:
    with Image.open(io.BytesIO(jpg)) as im:
        w, h = im.size
        # 统一转为 JPEG 方便前端预览
        buf = io.BytesIO()
        im.convert("RGB").save(buf, format="JPEG", quality=88)
        norm_jpg = buf.getvalue()
    handeye = load_handeye_calibration()
    det = detect_tabletop_objects(norm_jpg, handeye)
    b64 = "data:image/jpeg;base64," + base64.b64encode(norm_jpg).decode("ascii")
    entry = {
        "slot": slot,
        "image_base64": b64,
        "image_width": w,
        "image_height": h,
        "ball": det.get("ball") or {"found": False},
        "cup": det.get("cup") or {"found": False},
        "surface_z_mm": det.get("surface_z_mm"),
    }
    _IMAGE_CACHE[slot] = entry
    return entry


class LiftHoverRequest(BaseModel):
    grasp_x_mm: float
    grasp_y_mm: float
    hover_z_mm: float = Field(100.0, ge=40.0, le=220.0)
    roll_deg: float = Field(-90.0, ge=-120.0, le=120.0)


class UploadImageRequest(BaseModel):
    slot: str = Field(..., pattern="^(hover|scan)$")
    image_base64: str


class ScanCaptureRequest(BaseModel):
    move_to_scan: bool = True


class SaveGraspCalibRequest(BaseModel):
    grasp_pose: dict[str, Any]
    hover_z_mm: float = 100.0
    hover_target_uv: list[float] | None = None
    hover_image_size: list[int] | None = None
    scan_ball_uv: list[float] | None = None
    scan_detected_xy_mm: list[float] | None = None
    grasp_roll_deg: float = -90.0
    roll0_fits_ball: bool = False
    table_surface: str = "smooth"
    notes: str = ""


class TestPickRequest(BaseModel):
    roll_deg: float | None = None


@router.get("/state")
def get_grasp_calib_state() -> dict[str, Any]:
    calib = load_grasp_calibration()
    handeye = load_handeye_calibration()
    live_pose = None
    connected = False
    with runtime.lock:
        bus = runtime.state["bus"]
        connected = bus is not None and bus.is_open
        servos = dict(runtime.state["servos"])
    if connected:
        try:
            ticks = {
                sid: int(servos.get(str(sid), {}).get("position") or kinematics.SAFE_HOME_TICKS[sid])
                for sid in range(1, 7)
            }
            pose = kinematics.fk_ticks(ticks)
            joints = kinematics.joints_deg_from_ticks(ticks)
            pose["roll_deg"] = round(float(joints.get("wrist_roll", 0.0)), 1)
            pose["ticks"] = {str(k): int(v) for k, v in ticks.items()}
            live_pose = pose
        except Exception:
            pass
    return {
        "ok": True,
        "connected": connected,
        "handeye_calibrated": handeye is not None,
        "handeye_surface_z_mm": handeye.get("surface_z_mm") if handeye else None,
        "calibration": calib,
        "live_pose": live_pose,
        "hover_cache": _IMAGE_CACHE.get("hover"),
        "scan_cache": _IMAGE_CACHE.get("scan"),
    }


@router.post("/record-grasp")
def record_grasp_pose() -> dict[str, Any]:
    _, pose = _read_live_pose()
    return {"ok": True, "grasp_pose": pose}


@router.post("/lift-hover")
def lift_and_capture_hover(req: LiftHoverRequest) -> dict[str, Any]:
    bus = runtime.bus()
    ticks, _ = _read_live_pose()
    # 先张开夹爪避免把球带起来
    motion.execute_gripper(bus, open_gripper=True)
    ticks = motion.read_arm_ticks(bus, ticks)
    sol, err_mm, msg = kinematics.solve_ik_flexible_pitch(
        req.grasp_x_mm,
        req.grasp_y_mm,
        req.hover_z_mm,
        preferred_pitch_deg=90.0,
        roll_deg=req.roll_deg,
        seed_ticks=ticks,
    )
    if sol is None:
        raise HTTPException(status_code=400, detail=f"悬停位逆解不可达: {msg}")
    target = dict(ticks)
    target.update(sol)
    target[6] = kinematics.GRIPPER_OPEN
    mr = motion.execute_safe_trajectory(bus, ticks, target, timeout_s=5.0, keep_vertical=False)
    dev = settings_repo.get("camera_device") or "/dev/video6"
    jpg = camera_hub.capture_fresh_jpeg(device=dev, after_seq=camera_hub.current_seq(dev), timeout_s=3.0)
    info = _inspect_jpeg(jpg, "hover")
    return {
        "ok": True,
        "achieved": mr.achieved_pose,
        "ik_err_mm": round(err_mm, 1),
        **info,
    }


@router.post("/capture-hover")
def capture_hover_only() -> dict[str, Any]:
    dev = settings_repo.get("camera_device") or "/dev/video6"
    jpg = camera_hub.capture_fresh_jpeg(device=dev, after_seq=camera_hub.current_seq(dev), timeout_s=3.0)
    return {"ok": True, **_inspect_jpeg(jpg, "hover")}


@router.post("/scan-capture")
def scan_and_capture(req: ScanCaptureRequest) -> dict[str, Any]:
    handeye = load_handeye_calibration()
    if req.move_to_scan and handeye and isinstance(handeye.get("scan_ticks"), dict):
        bus = runtime.bus()
        ticks, _ = _read_live_pose()
        scan_ticks = {int(k): int(v) for k, v in handeye["scan_ticks"].items()}
        motion.safe_move_to_preset(bus, ticks, scan_ticks)
    dev = settings_repo.get("camera_device") or "/dev/video6"
    jpg = camera_hub.capture_fresh_jpeg(device=dev, after_seq=camera_hub.current_seq(dev), timeout_s=3.0)
    return {"ok": True, **_inspect_jpeg(jpg, "scan")}


@router.post("/upload-image")
def upload_calib_image(req: UploadImageRequest) -> dict[str, Any]:
    jpg = _decode_image_data_url(req.image_base64)
    return {"ok": True, **_inspect_jpeg(jpg, req.slot)}


@router.post("/save")
def save_grasp_calib(req: SaveGraspCalibRequest) -> dict[str, Any]:
    gp = req.grasp_pose
    gx = float(gp.get("x_mm", 0.0))
    gy = float(gp.get("y_mm", 0.0))
    gz = float(gp.get("z_mm", 15.0))

    # 若提供了 scan_ball_uv 且手眼标定已存在，用单应矩阵精准算 scan_detected_xy_mm
    det_xy = req.scan_detected_xy_mm
    handeye = load_handeye_calibration()
    if req.scan_ball_uv and len(req.scan_ball_uv) == 2 and handeye and handeye.get("homography"):
        rx, ry = pixel_to_robot_xy(handeye["homography"], float(req.scan_ball_uv[0]), float(req.scan_ball_uv[1]))
        det_xy = [round(rx, 2), round(ry, 2)]

    offset_x = 0.0
    offset_y = 0.0
    if det_xy and len(det_xy) == 2:
        offset_x = round(gx - float(det_xy[0]), 2)
        offset_y = round(gy - float(det_xy[1]), 2)

    saved = save_grasp_calibration(
        {
            "grasp_pose": gp,
            "ball_grasp_z_mm": round(gz, 2),
            "hover_z_mm": round(float(req.hover_z_mm), 2),
            "hover_target_uv": [round(float(req.hover_target_uv[0]), 1), round(float(req.hover_target_uv[1]), 1)]
            if req.hover_target_uv and len(req.hover_target_uv) == 2
            else None,
            "hover_image_size": req.hover_image_size or [640, 480],
            "scan_ball_uv": [round(float(req.scan_ball_uv[0]), 1), round(float(req.scan_ball_uv[1]), 1)]
            if req.scan_ball_uv and len(req.scan_ball_uv) == 2
            else None,
            "scan_detected_xy_mm": det_xy,
            "ball_offset_x_mm": offset_x,
            "ball_offset_y_mm": offset_y,
            "grasp_roll_deg": round(float(req.grasp_roll_deg), 1),
            "roll0_fits_ball": bool(req.roll0_fits_ball),
            "table_surface": req.table_surface,
            "notes": req.notes,
        }
    )
    return {"ok": True, "calibration": saved}


@router.delete("/reset")
def reset_grasp_calib() -> dict[str, Any]:
    clear_grasp_calibration()
    _IMAGE_CACHE.clear()
    return {"ok": True}


@router.post("/test-pick")
def test_calibrated_pick(req: TestPickRequest) -> dict[str, Any]:
    """一键真机试抓验证：回扫描位识别网球 -> 应用精校参数与视觉靶心微调 -> 抓取抬起。"""
    handeye = load_handeye_calibration()
    if not handeye:
        raise HTTPException(status_code=400, detail="请先完成手眼标定")
    bus = runtime.bus()
    ticks, _ = _read_live_pose()
    scan_ticks = (
        {int(k): int(v) for k, v in handeye["scan_ticks"].items()}
        if isinstance(handeye.get("scan_ticks"), dict)
        else None
    )
    if scan_ticks:
        _, mr = motion.safe_move_to_preset(bus, ticks, scan_ticks)
        ticks = dict(mr.achieved_ticks)
    dev = settings_repo.get("camera_device") or "/dev/video6"
    jpg = camera_hub.capture_fresh_jpeg(device=dev, after_seq=camera_hub.current_seq(dev), timeout_s=3.0)
    det = detect_tabletop_objects(jpg, handeye)
    ball = det.get("ball") or {}
    if not ball.get("found") or ball.get("x_mm") is None:
        raise HTTPException(status_code=404, detail="扫描位未检测到网球，请将网球放在桌面标定区域内")
    surface_z = float(handeye.get("surface_z_mm") or 0.0)
    res = execute_pick_xy(
        bus,
        ticks,
        pick_x_mm=float(ball["x_mm"]),
        pick_y_mm=float(ball["y_mm"]),
        surface_z_mm=surface_z,
        roll_deg=req.roll_deg,
        camera_device=dev,
    )
    return {"ok": bool(res.get("ok")), "ball_raw": ball, "result": res}
