"""手眼标定路由：扫描位管理、标定图拍摄、4 点坐标采集、单应性矩阵解算与飞往验收。"""
from __future__ import annotations

import json
import threading
import time
from typing import Any

from fastapi import APIRouter, HTTPException
from fastapi.responses import Response
from pydantic import BaseModel, Field

from so101 import kinematics, motion
from so101.domain.handeye import compute_homography, evaluate_reprojection, pixel_to_robot_xy
from so101.hardware.camera_hub import CAMERA_GST, camera_hub
from so101.hardware.runtime import runtime
from so101.repositories import settings_repo

router = APIRouter(prefix="/api/calibration", tags=["calibration"])

CALIB_SETTING_KEY = "handeye_calibration_json"
POINT_IDS = ("P1", "P2", "P3", "P4", "P0")

_lock = threading.RLock()
_captured_jpeg: bytes | None = None
_captured_size: tuple[int, int] = (640, 480)
_captured_ts: float = 0.0


def _default_calib() -> dict[str, Any]:
    return {
        "calibrated": False,
        "scan_ticks": None,
        "image_width": 640,
        "image_height": 480,
        "surface_z_mm": None,
        "points": {pid: {"u": None, "v": None, "x_mm": None, "y_mm": None, "z_mm": None} for pid in POINT_IDS},
        "homography": None,
        "mean_error_mm": None,
        "check_error_mm": None,
        "updated_at": None,
    }


def _load_calib() -> dict[str, Any]:
    raw = settings_repo.get(CALIB_SETTING_KEY)
    data = _default_calib()
    if raw:
        try:
            parsed = json.loads(raw)
            if isinstance(parsed, dict):
                data.update({k: v for k, v in parsed.items() if k in data})
                pts = parsed.get("points")
                if isinstance(pts, dict):
                    for pid in POINT_IDS:
                        if isinstance(pts.get(pid), dict):
                            data["points"][pid].update(pts[pid])
        except Exception:
            pass
    return data


def _save_calib(data: dict[str, Any]) -> None:
    data["updated_at"] = time.strftime("%Y-%m-%d %H:%M:%S")
    settings_repo.set(CALIB_SETTING_KEY, json.dumps(data, ensure_ascii=False))


def _live_robot_info() -> dict[str, Any]:
    ticks = runtime.get_servo_ticks()
    connected = bool(ticks)
    pose = kinematics.fk_ticks(ticks) if connected else None
    return {
        "connected": connected,
        "teach_mode": runtime.teach_mode(),
        "ticks": {str(k): v for k, v in ticks.items()},
        "pose": pose,
    }


class PointPixelRequest(BaseModel):
    point_id: str = Field(..., pattern="^(P1|P2|P3|P4|P0)$")
    u: float = Field(..., ge=0.0, le=4096.0)
    v: float = Field(..., ge=0.0, le=4096.0)


class PointRobotRequest(BaseModel):
    point_id: str = Field(..., pattern="^(P1|P2|P3|P4|P0)$")


class VerifyGotoRequest(BaseModel):
    u: float = Field(..., ge=0.0, le=4096.0)
    v: float = Field(..., ge=0.0, le=4096.0)
    hover_mm: float = Field(15.0, ge=5.0, le=120.0)


class PredictRequest(BaseModel):
    u: float = Field(..., ge=0.0, le=4096.0)
    v: float = Field(..., ge=0.0, le=4096.0)


@router.get("/state")
def get_calibration_state() -> dict[str, Any]:
    with _lock:
        calib = _load_calib()
        has_snapshot = _captured_jpeg is not None
        snap_ts = _captured_ts
    return {
        "ok": True,
        "calibration": calib,
        "has_snapshot": has_snapshot,
        "snapshot_ts": snap_ts,
        "robot": _live_robot_info(),
    }


@router.post("/scan-pose/save")
def save_scan_pose() -> dict[str, Any]:
    ticks = runtime.get_servo_ticks()
    if len(ticks) < 5:
        raise HTTPException(status_code=409, detail="未读取到完整 6 轴舵机位置，请先连接串口")
    with _lock:
        calib = _load_calib()
        calib["scan_ticks"] = {str(k): int(v) for k, v in ticks.items()}
        _save_calib(calib)
    return {"ok": True, "scan_ticks": calib["scan_ticks"], "pose": kinematics.fk_ticks(ticks)}


@router.post("/scan-pose/goto")
def goto_scan_pose() -> dict[str, Any]:
    with _lock:
        calib = _load_calib()
        scan_ticks_raw = calib.get("scan_ticks")
    if not isinstance(scan_ticks_raw, dict) or len(scan_ticks_raw) < 5:
        raise HTTPException(status_code=400, detail="尚未保存高位扫描位，请先保存扫描位")
    if runtime.teach_mode():
        raise HTTPException(status_code=409, detail="请先关闭卸力示教模式再移动机械臂")
    bus = runtime.bus()
    curr = runtime.get_servo_ticks()
    if not curr:
        raise HTTPException(status_code=409, detail="未读取到机械臂实时位置")
    target = {int(k): int(v) for k, v in scan_ticks_raw.items()}
    _, mr = motion.safe_move_to_preset(bus, curr, target)
    return {"ok": True, "achieved": mr.achieved_pose, "elapsed_s": mr.elapsed_s}


@router.post("/capture")
def capture_calibration_image() -> dict[str, Any]:
    global _captured_jpeg, _captured_size, _captured_ts
    if CAMERA_GST is None:
        raise HTTPException(status_code=503, detail="主机未安装 GStreamer")
    dev = settings_repo.get("camera_device") or ""
    if not dev:
        raise HTTPException(status_code=400, detail="尚未配置真实腕部相机，请先在相机页选择设备")
    try:
        jpg = camera_hub.capture_fresh_jpeg(device=dev, after_seq=0, timeout_s=4.0)
    except Exception as exc:
        raise HTTPException(status_code=503, detail=f"拍摄标定图失败: {exc}") from exc

    # 解析 JPEG 实际分辨率
    width, height = 640, 480
    try:
        import io
        from PIL import Image

        with Image.open(io.BytesIO(jpg)) as im:
            width, height = im.size
    except Exception:
        pass

    with _lock:
        _captured_jpeg = jpg
        _captured_size = (width, height)
        _captured_ts = time.time()
        calib = _load_calib()
        calib["image_width"] = width
        calib["image_height"] = height
        _save_calib(calib)

    return {
        "ok": True,
        "width": width,
        "height": height,
        "snapshot_ts": _captured_ts,
        "bytes": len(jpg),
    }


@router.get("/snapshot")
def get_calibration_snapshot() -> Response:
    with _lock:
        jpg = _captured_jpeg
    if jpg is None:
        raise HTTPException(status_code=404, detail="尚未拍摄标定图")
    return Response(content=jpg, media_type="image/jpeg", headers={"Cache-Control": "no-store"})


@router.post("/point/pixel")
def record_point_pixel(req: PointPixelRequest) -> dict[str, Any]:
    with _lock:
        calib = _load_calib()
        pt = calib["points"][req.point_id]
        pt["u"] = round(float(req.u), 2)
        pt["v"] = round(float(req.v), 2)
        _save_calib(calib)
    return {"ok": True, "point_id": req.point_id, "point": pt, "calibration": calib}


@router.post("/point/robot")
def record_point_robot(req: PointRobotRequest) -> dict[str, Any]:
    ticks = runtime.get_servo_ticks()
    if len(ticks) < 5:
        raise HTTPException(status_code=409, detail="未读取到舵机实时位置，请确认串口已连接")
    pose = kinematics.fk_ticks(ticks)
    with _lock:
        calib = _load_calib()
        pt = calib["points"][req.point_id]
        pt["x_mm"] = round(float(pose["x_mm"]), 2)
        pt["y_mm"] = round(float(pose["y_mm"]), 2)
        pt["z_mm"] = round(float(pose["z_mm"]), 2)
        _save_calib(calib)
    return {"ok": True, "point_id": req.point_id, "point": pt, "calibration": calib}


@router.post("/solve")
def solve_calibration() -> dict[str, Any]:
    with _lock:
        calib = _load_calib()
        uvs: list[list[float]] = []
        xys: list[list[float]] = []
        zs: list[float] = []
        missing: list[str] = []
        for pid in ("P1", "P2", "P3", "P4"):
            pt = calib["points"][pid]
            if any(pt.get(k) is None for k in ("u", "v", "x_mm", "y_mm", "z_mm")):
                missing.append(pid)
            else:
                uvs.append([float(pt["u"]), float(pt["v"])])
                xys.append([float(pt["x_mm"]), float(pt["y_mm"])])
                zs.append(float(pt["z_mm"]))
        if missing:
            raise HTTPException(
                status_code=400,
                detail=f"以下标定点尚未同时录入图像像素和机械臂坐标: {', '.join(missing)}",
            )

        try:
            h = compute_homography(uvs, xys)
        except Exception as exc:
            raise HTTPException(status_code=400, detail=f"单应性矩阵求解失败: {exc}") from exc

        eval_res = evaluate_reprojection(h, uvs, xys)
        surface_z = round(sum(zs) / len(zs), 2)

        # 若已录入 P0 验收点，额外计算独立泛化误差
        p0 = calib["points"]["P0"]
        check_err: float | None = None
        if all(p0.get(k) is not None for k in ("u", "v", "x_mm", "y_mm")):
            p0_eval = evaluate_reprojection(
                h,
                [[float(p0["u"]), float(p0["v"])]],
                [[float(p0["x_mm"]), float(p0["y_mm"])]],
            )
            check_err = p0_eval["mean_error_mm"]

        calib["homography"] = [[float(v) for v in row] for row in h.tolist()]
        calib["surface_z_mm"] = surface_z
        calib["mean_error_mm"] = eval_res["mean_error_mm"]
        calib["check_error_mm"] = check_err
        calib["calibrated"] = True
        _save_calib(calib)

    return {
        "ok": True,
        "calibration": calib,
        "reprojection": eval_res,
    }


@router.post("/predict")
def predict_pixel_to_robot(req: PredictRequest) -> dict[str, Any]:
    with _lock:
        calib = _load_calib()
    if not calib.get("calibrated") or not calib.get("homography"):
        raise HTTPException(status_code=400, detail="尚未完成标定解算")
    x_mm, y_mm = pixel_to_robot_xy(calib["homography"], req.u, req.v)
    return {
        "ok": True,
        "u": req.u,
        "v": req.v,
        "x_mm": round(x_mm, 1),
        "y_mm": round(y_mm, 1),
        "surface_z_mm": calib.get("surface_z_mm"),
    }


@router.post("/verify-goto")
def verify_goto_pixel(req: VerifyGotoRequest) -> dict[str, Any]:
    with _lock:
        calib = _load_calib()
    if not calib.get("calibrated") or not calib.get("homography"):
        raise HTTPException(status_code=400, detail="尚未完成标定解算")
    if runtime.teach_mode():
        raise HTTPException(status_code=409, detail="请先关闭卸力示教模式再执行验收移动")

    x_mm, y_mm = pixel_to_robot_xy(calib["homography"], req.u, req.v)
    surface_z = float(calib.get("surface_z_mm") or 0.0)
    target_z = max(kinematics.Z_FLOOR_MM, min(kinematics.Z_MAX_MM, surface_z + req.hover_mm))

    bus = runtime.bus()
    curr = runtime.get_servo_ticks()
    if not curr:
        raise HTTPException(status_code=409, detail="未读取到机械臂实时位置")

    target_ticks, err_mm, msg = kinematics.solve_ik(
        x_mm, y_mm, target_z, pitch_deg=90.0, roll_deg=0.0, seed_ticks=curr
    )
    if target_ticks is None:
        raise HTTPException(status_code=400, detail=f"目标 ({x_mm:.1f}, {y_mm:.1f}, {target_z:.1f})mm 逆解不可达: {msg}")
    target_ticks[6] = curr.get(6, kinematics.GRIPPER_CLOSE)

    mr = motion.execute_safe_trajectory(bus, curr, target_ticks, timeout_s=5.0, keep_vertical=False)
    return {
        "ok": True,
        "predicted": {"x_mm": round(x_mm, 1), "y_mm": round(y_mm, 1), "z_mm": round(target_z, 1)},
        "ik_err_mm": round(err_mm, 2),
        "achieved": mr.achieved_pose,
        "elapsed_s": mr.elapsed_s,
    }


@router.post("/reset")
def reset_calibration() -> dict[str, Any]:
    global _captured_jpeg, _captured_ts
    with _lock:
        _captured_jpeg = None
        _captured_ts = 0.0
        calib = _default_calib()
        _save_calib(calib)
    return {"ok": True, "calibration": calib}
