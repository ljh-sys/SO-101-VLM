"""手眼标定路由：扫描位管理、标定图拍摄、4 点坐标采集、单应性矩阵解算与飞往验收。"""
from __future__ import annotations

import json
import math
import threading
import time
from typing import Any

from fastapi import APIRouter, Body, HTTPException
from fastapi.responses import Response
from pydantic import BaseModel, Field

from so101 import kinematics, motion
from so101.core.auth import get_current_user_id
from so101.domain.handeye import (
    compute_homography,
    eval_table_z,
    evaluate_reprojection,
    fit_table_plane,
    pixel_to_robot_xy,
    shift_homography_xy,
)
from so101.hardware.camera_hub import CAMERA_GST, camera_hub
from so101.hardware.runtime import runtime
from so101.repositories import settings_repo

router = APIRouter(prefix="/api/calibration", tags=["calibration"])

CALIB_SETTING_KEY = "handeye_calibration_json"
POINT_IDS = ("P1", "P2", "P3", "P4", "P0")

_lock = threading.RLock()
# 按账号隔离内存中的标定快照，防止多账号并发串图
_captured_by_user: dict[str, tuple[bytes, tuple[int, int], float]] = {}


def _default_calib() -> dict[str, Any]:
    return {
        "calibrated": False,
        "finalized": False,
        "scan_ticks": None,
        "image_width": 640,
        "image_height": 480,
        "surface_z_mm": None,
        "table_plane": None,
        "record_roll_deg": None,
        "offset_dx_mm": 0.0,
        "offset_dy_mm": 0.0,
        "offset_dz_mm": 0.0,
        "points": {pid: {"u": None, "v": None, "x_mm": None, "y_mm": None, "z_mm": None} for pid in POINT_IDS},
        "homography": None,
        "mean_error_mm": None,
        "check_error_mm": None,
        "diagnostics": None,
        "updated_at": None,
    }


def _is_convex_quad(pts: list[list[float]]) -> bool:
    """检查按环序 [P1, P2, P4, P3] 排列的 4 个二维点是否构成严格凸四边形（拦截角点顺序交叉）。"""
    if len(pts) != 4:
        return False
    signs: list[int] = []
    for i in range(4):
        x1, y1 = pts[i]
        x2, y2 = pts[(i + 1) % 4]
        x3, y3 = pts[(i + 2) % 4]
        cross = (x2 - x1) * (y3 - y2) - (y2 - y1) * (x3 - x2)
        if abs(cross) < 1e-6:
            return False
        signs.append(1 if cross > 0 else -1)
    return len(set(signs)) == 1


def _compute_handeye_diagnostics(calib: dict[str, Any]) -> dict[str, Any]:
    """评估手眼标定几何健康度：对边畸变、近端覆盖、桌面坡度与 P0 误差。"""
    pts = calib.get("points") or {}
    warnings: list[str] = []
    quad_distortion_mm: float | None = None
    near_v_norm: float | None = None

    if all(
        isinstance(pts.get(pid), dict) and pts[pid].get("x_mm") is not None and pts[pid].get("y_mm") is not None
        for pid in ("P1", "P2", "P3", "P4")
    ):
        def _dist(a: str, b: str) -> float:
            return math.hypot(
                float(pts[a]["x_mm"]) - float(pts[b]["x_mm"]),
                float(pts[a]["y_mm"]) - float(pts[b]["y_mm"]),
            )
        d12 = _dist("P1", "P2")
        d34 = _dist("P3", "P4")
        d13 = _dist("P1", "P3")
        d24 = _dist("P2", "P4")
        quad_distortion_mm = round(max(abs(d12 - d34), abs(d13 - d24)), 1)
        if quad_distortion_mm > 6.0:
            warnings.append(
                f"标定四角对边长度相差 {quad_distortion_mm} mm（>6mm），存在透视/录点畸变，外推区容易偏位，建议复核 P1~P4 录点"
            )

    img_h = float(calib.get("image_height") or 480)
    if (
        isinstance(pts.get("P1"), dict) and pts["P1"].get("v") is not None
        and isinstance(pts.get("P2"), dict) and pts["P2"].get("v") is not None
        and img_h > 0
    ):
        near_v_norm = round(max(float(pts["P1"]["v"]), float(pts["P2"]["v"])) / img_h * 1000.0, 0)
        if near_v_norm < 620:
            warnings.append(
                f"近端标定边界仅到画面 {int(near_v_norm)}/1000，正前方/左侧近处将依赖外推，建议把标定板略往近处放"
            )

    check_err = calib.get("check_error_mm")
    if isinstance(check_err, (int, float)) and float(check_err) > 3.5:
        warnings.append(
            f"P0 独立检验误差 {float(check_err):.1f} mm 偏大（建议 <3.0mm），请优先核对末端 TCP 标定并重录角点"
        )

    tp = calib.get("table_plane")
    if isinstance(tp, list) and len(tp) == 3 and abs(float(tp[0])) > 0.055:
        warnings.append(
            f"桌面纵向拟合坡度偏陡（{float(tp[0]) * 100:.1f}%），可能夹杂远端重力下垂，请确认标定板未超出舒适工作区"
        )

    return {
        "quad_distortion_mm": quad_distortion_mm,
        "near_v_norm": near_v_norm,
        "warnings": warnings,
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
                # 兼容历史库数据：旧数据已有 calibrated=True 但无 finalized 字段时视为已完成锁定
                if "finalized" not in parsed and data["calibrated"]:
                    data["finalized"] = True
                data["finalized"] = bool(data["finalized"]) and bool(data["calibrated"])
        except Exception:
            pass
    return data


def _require_handeye_unlocked(calib: dict[str, Any]) -> None:
    if calib.get("finalized"):
        raise HTTPException(status_code=409, detail="手眼标定已锁定完成，如需修改请先清空标定")


def _require_ee_unlocked(calib: dict[str, Any]) -> None:
    if calib.get("finalized"):
        raise HTTPException(status_code=409, detail="末端标定已锁定完成，如需修改请先恢复默认")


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
    hover_mm: float = Field(15.0, ge=0.0, le=120.0)


class PredictRequest(BaseModel):
    u: float = Field(..., ge=0.0, le=4096.0)
    v: float = Field(..., ge=0.0, le=4096.0)


class RefineOffsetRequest(BaseModel):
    u: float = Field(..., ge=0.0, le=4096.0)
    v: float = Field(..., ge=0.0, le=4096.0)


@router.get("/state")
def get_calibration_state() -> dict[str, Any]:
    uid = get_current_user_id()
    with _lock:
        calib = _load_calib()
        if calib.get("calibrated") and calib.get("diagnostics") is None:
            calib["diagnostics"] = _compute_handeye_diagnostics(calib)
        snap = _captured_by_user.get(uid)
        has_snapshot = snap is not None
        snap_ts = snap[2] if snap is not None else 0.0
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
    pose = kinematics.fk_ticks(ticks)
    warnings: list[str] = []
    if float(pose["z_mm"]) < 110.0:
        warnings.append(
            f"当前扫描位高度偏低（Z={pose['z_mm']} mm < 110mm），建议抬高至 150~190mm 俯拍，"
            "否则立体物体视差误差会明显放大"
        )
    if runtime.teach_mode():
        warnings.append("当前处于示教模式（已卸力），请先关闭示教模式并点「归位」让机械臂锁紧静止后再拍图，避免松手下垂导致标定偏移")
    with _lock:
        calib = _load_calib()
        _require_handeye_unlocked(calib)
        calib["scan_ticks"] = {str(k): int(v) for k, v in ticks.items()}
        _save_calib(calib)
    return {
        "ok": True,
        "scan_ticks": calib["scan_ticks"],
        "pose": pose,
        "warning": "；".join(warnings),
        "warnings": warnings,
    }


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
    _, mr = motion.safe_move_to_preset(bus, curr, target, enable_gravity_trim=True, settle_after_s=0.14)
    return {"ok": True, "achieved": mr.achieved_pose, "elapsed_s": mr.elapsed_s}


@router.post("/capture")
def capture_calibration_image() -> dict[str, Any]:
    uid = get_current_user_id()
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

    live_ticks = runtime.get_servo_ticks()
    warnings: list[str] = []
    with _lock:
        calib = _load_calib()
        _require_handeye_unlocked(calib)
        raw_st = calib.get("scan_ticks")
        if not isinstance(raw_st, dict) or len(raw_st) < 5:
            warnings.append("尚未保存扫描位！请先点击「① 确定扫描位 → 保存」并确保机械臂静止后再拍图，否则标定图与扫描位不匹配")
        elif len(live_ticks) >= 5:
            scan_map = {int(k): int(v) for k, v in raw_st.items()}
            max_diff = max(abs(int(live_ticks[sid]) - scan_map[sid]) for sid in range(1, 6) if sid in scan_map)
            if max_diff > 20:
                warnings.append(
                    f"当前机械臂已偏离已保存扫描位（最大偏差 {max_diff} tick ≈ {max_diff * 0.088:.1f}°），"
                    "请关闭示教模式并点击「归位」让舵机锁紧静止后再重新拍图，否则手眼必偏"
                )
            scan_pose = kinematics.fk_ticks(scan_map)
            if float(scan_pose["z_mm"]) < 110.0:
                warnings.append(
                    f"已保存扫描位高度偏低（Z={scan_pose['z_mm']} mm < 110mm），建议抬高至 150~190mm 重存扫描位并重拍"
                )
        snap_ts = time.time()
        _captured_by_user[uid] = (jpg, (width, height), snap_ts)
        calib["image_width"] = width
        calib["image_height"] = height
        _save_calib(calib)

    return {
        "ok": True,
        "width": width,
        "height": height,
        "snapshot_ts": snap_ts,
        "bytes": len(jpg),
        "warning": "；".join(warnings),
        "warnings": warnings,
    }


@router.get("/snapshot")
def get_calibration_snapshot() -> Response:
    uid = get_current_user_id()
    with _lock:
        snap = _captured_by_user.get(uid)
        jpg = snap[0] if snap is not None else None
    if jpg is None:
        raise HTTPException(status_code=404, detail="尚未拍摄标定图")
    return Response(content=jpg, media_type="image/jpeg", headers={"Cache-Control": "no-store"})


@router.post("/point/pixel")
def record_point_pixel(req: PointPixelRequest) -> dict[str, Any]:
    with _lock:
        calib = _load_calib()
        _require_handeye_unlocked(calib)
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
    x_mm = round(float(pose["x_mm"]), 2)
    y_mm = round(float(pose["y_mm"]), 2)
    z_mm = round(float(pose["z_mm"]), 2)
    roll_deg = round(float(pose["roll_deg"]), 1)
    pitch_deg = round(float(pose["pitch_deg"]), 1)

    warnings: list[str] = []
    r_xy = math.hypot(x_mm, y_mm)
    if (
        x_mm < kinematics.X_MIN_MM
        or x_mm > kinematics.X_MAX_MM
        or y_mm < kinematics.Y_MIN_MM
        or y_mm > kinematics.Y_MAX_MM
        or r_xy < 75.0
        or r_xy > 335.0
    ):
        warnings.append(
            f"{req.point_id} 坐标 ({x_mm}, {y_mm})mm 超出逆解安全工作区 "
            f"(X:[{kinematics.X_MIN_MM:.0f},{kinematics.X_MAX_MM:.0f}], R:[75,335])，建议把标定板略往机械臂近处移"
        )
    if pitch_deg < 72.0:
        warnings.append(
            f"{req.point_id} 录点时手腕倾斜偏大（Pitch {pitch_deg}° < 72°），建议尽量保持竖直（75°~90°）轻触桌面，避免桌面高度 Z 拟合偏低"
        )
    if 6 in ticks:
        close_t = kinematics.gripper_close_tick()
        open_t = kinematics.gripper_open_tick()
        sign = 1 if open_t >= close_t else -1
        if (int(ticks[6]) - close_t) * sign > 120:
            warnings.append("检测到夹爪未完全闭合，请完全闭合夹爪并用闭合爪尖顶住靶点十字中心再录，避免偏心误差")

    with _lock:
        calib = _load_calib()
        _require_handeye_unlocked(calib)
        pt = calib["points"][req.point_id]
        pt["x_mm"] = x_mm
        pt["y_mm"] = y_mm
        pt["z_mm"] = z_mm
        pt["roll_deg"] = roll_deg
        pt["pitch_deg"] = pitch_deg
        _save_calib(calib)
    return {
        "ok": True,
        "point_id": req.point_id,
        "point": pt,
        "calibration": calib,
        "warning": "；".join(warnings),
        "warnings": warnings,
    }


@router.post("/solve")
def solve_calibration() -> dict[str, Any]:
    with _lock:
        calib = _load_calib()
        _require_handeye_unlocked(calib)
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

        # 校验 P1(近左)->P2(近右)->P4(远右)->P3(远左) 在图像和桌面坐标系中均构成凸四边形，拦截点错角点顺序
        uv_quad = [uvs[0], uvs[1], uvs[3], uvs[2]]
        xy_quad = [xys[0], xys[1], xys[3], xys[2]]
        if not _is_convex_quad(uv_quad) or not _is_convex_quad(xy_quad):
            raise HTTPException(
                status_code=400,
                detail="标定点 P1~P4 顺序交叉或共线（疑似角点点错顺序），请按 P1(近左) → P2(近右) → P3(远左) → P4(远右) 检查",
            )

        try:
            h4 = compute_homography(uvs, xys)
        except Exception as exc:
            raise HTTPException(status_code=400, detail=f"单应性矩阵求解失败: {exc}") from exc

        # 若已同时录入 P0 像素和机械臂坐标：先用 4 点矩阵评估独立检验误差，再做 5 点联合最小二乘优化以压低全局误差
        p0 = calib["points"]["P0"]
        check_err: float | None = None
        all_uvs = list(uvs)
        all_xys = list(xys)
        all_xyzs = [[xy[0], xy[1], z] for xy, z in zip(xys, zs)]
        h_final = h4
        if all(p0.get(k) is not None for k in ("u", "v", "x_mm", "y_mm")):
            p0_uv = [float(p0["u"]), float(p0["v"])]
            p0_xy = [float(p0["x_mm"]), float(p0["y_mm"])]
            p0_eval = evaluate_reprojection(h4, [p0_uv], [p0_xy])
            check_err = p0_eval["mean_error_mm"]
            all_uvs.append(p0_uv)
            all_xys.append(p0_xy)
            if p0.get("z_mm") is not None:
                all_xyzs.append([p0_xy[0], p0_xy[1], float(p0["z_mm"])])
            try:
                h_final = compute_homography(all_uvs, all_xys)
            except Exception:
                h_final = h4

        eval_res = evaluate_reprojection(h_final, all_uvs, all_xys)
        table_plane = fit_table_plane(all_xyzs)
        surface_z = round(sum(p[2] for p in all_xyzs) / len(all_xyzs), 2)

        # 记录录点时的中位腕翻角，供飞往验收对齐同一腕角，消除随机 J5 带来的 TCP 偏心漂移
        rec_rolls = sorted(
            float(calib["points"][pid]["roll_deg"])
            for pid in ("P1", "P2", "P3", "P4")
            if calib["points"][pid].get("roll_deg") is not None
        )
        calib["record_roll_deg"] = round(rec_rolls[len(rec_rolls) // 2], 1) if rec_rolls else None

        calib["homography"] = [[float(v) for v in row] for row in h_final.tolist()]
        calib["surface_z_mm"] = surface_z
        calib["table_plane"] = table_plane
        calib["offset_dx_mm"] = 0.0
        calib["offset_dy_mm"] = 0.0
        calib["offset_dz_mm"] = 0.0
        calib["mean_error_mm"] = eval_res["mean_error_mm"]
        calib["check_error_mm"] = check_err
        calib["diagnostics"] = _compute_handeye_diagnostics(calib)
        calib["calibrated"] = True
        calib["finalized"] = False
        _save_calib(calib)

    return {
        "ok": True,
        "calibration": calib,
        "reprojection": eval_res,
        "diagnostics": calib["diagnostics"],
    }


@router.post("/predict")
def predict_pixel_to_robot(req: PredictRequest) -> dict[str, Any]:
    with _lock:
        calib = _load_calib()
    if not calib.get("calibrated") or not calib.get("homography"):
        raise HTTPException(status_code=400, detail="尚未完成标定解算")
    x_mm, y_mm = pixel_to_robot_xy(calib["homography"], req.u, req.v)
    z_mm = eval_table_z(calib.get("table_plane"), x_mm, y_mm, float(calib.get("surface_z_mm") or 0.0))
    return {
        "ok": True,
        "u": req.u,
        "v": req.v,
        "x_mm": round(x_mm, 1),
        "y_mm": round(y_mm, 1),
        "surface_z_mm": round(z_mm, 2),
    }


@router.post("/verify-goto")
def verify_goto_pixel(req: VerifyGotoRequest) -> dict[str, Any]:
    with _lock:
        calib = _load_calib()
    if not calib.get("calibrated") or not calib.get("homography"):
        raise HTTPException(status_code=400, detail="尚未完成标定解算")
    if runtime.teach_mode():
        raise HTTPException(status_code=409, detail="请先退出示教模式再执行验收移动")

    x_mm, y_mm = pixel_to_robot_xy(calib["homography"], req.u, req.v)
    local_z = eval_table_z(calib.get("table_plane"), x_mm, y_mm, float(calib.get("surface_z_mm") or 0.0))

    # 悬停验收防敲桌安全地板：若个别倾斜录点拉低了拟合平面，悬停模式以「局部拟合 Z 与实测最高桌面点 Z 的较高值」为基准，
    # 并对远伸臂展（r > 250mm）叠加轻度重力下垂补偿，确保物理指尖真正悬空不砸桌
    base_z = local_z
    if req.hover_mm > 0.0:
        recorded_zs = [
            float(pt["z_mm"])
            for pt in (calib.get("points") or {}).values()
            if isinstance(pt, dict) and pt.get("z_mm") is not None
        ]
        if recorded_zs:
            base_z = max(base_z, max(recorded_zs))
        r_xy = math.hypot(x_mm, y_mm)
        gravity_droop_mm = max(0.0, min(8.0, (r_xy - 240.0) * 0.08))
        base_z += gravity_droop_mm

    target_z = max(kinematics.Z_FLOOR_MM, min(kinematics.Z_MAX_MM, base_z + req.hover_mm))

    bus = runtime.bus()
    curr = runtime.get_servo_ticks()
    if not curr:
        raise HTTPException(status_code=409, detail="未读取到机械臂实时位置")

    # 优先对齐录点时的腕翻角（record_roll_deg），避免扫描位或随意停放的 J5 带来 TCP 偏心验收误差；兼容旧标定则维持当前 J5
    curr_j5_tick = int(curr.get(5, kinematics.POSITION_CENTER))
    curr_j6_tick = int(curr.get(6, kinematics.gripper_close_tick()))
    rec_roll = calib.get("record_roll_deg")
    if isinstance(rec_roll, (int, float)) and math.isfinite(float(rec_roll)):
        verify_roll_deg = float(rec_roll)
        verify_j5_tick = kinematics.joint_deg_to_tick(5, verify_roll_deg)
    else:
        verify_roll_deg = kinematics.joint_tick_to_deg(5, curr_j5_tick)
        verify_j5_tick = curr_j5_tick
    curr_pose = kinematics.fk_ticks(curr)

    # 先验证最终目标可达，避免中途抬升后才报错
    final_ticks, err_mm, msg = kinematics.solve_ik_flexible_pitch(
        x_mm, y_mm, target_z, preferred_pitch_deg=90.0, roll_deg=verify_roll_deg, seed_ticks=curr
    )
    if final_ticks is None:
        raise HTTPException(status_code=400, detail=f"目标 ({x_mm:.1f}, {y_mm:.1f}, {target_z:.1f})mm 逆解不可达: {msg}")

    # 三段安全飞行：1) 先垂直抬起避开桌面/标定纸 -> 2) 高位平移至目标正上方 -> 3) 温和慢速垂直下降（防惯性过冲敲桌）
    transit_z = min(
        kinematics.Z_MAX_MM,
        max(base_z + 65.0, target_z + 45.0, curr_pose["z_mm"] + 30.0),
    )
    # 限制过高导致远端不可达时自动降一档
    transit_z = min(transit_z, max(target_z + 50.0, base_z + 75.0))

    step_ticks = dict(curr)
    total_elapsed = 0.0
    xy_dist = math.hypot(x_mm - curr_pose["x_mm"], y_mm - curr_pose["y_mm"])

    # 第 1~2 段融合：原地垂直抬起避开桌面 + 高位平移至目标正上方，单次连续流畅飞过（不中途刹停、不触发重力补偿抽动）
    transit_wps: list[dict[int, int]] = []
    seed_t = dict(step_ticks)
    if curr_pose["z_mm"] < transit_z - 8.0:
        sol_lift, _, _ = kinematics.solve_ik_flexible_pitch(
            curr_pose["x_mm"], curr_pose["y_mm"], transit_z,
            preferred_pitch_deg=90.0, roll_deg=verify_roll_deg, seed_ticks=seed_t,
        )
        if sol_lift is not None:
            sol_lift[5] = verify_j5_tick
            sol_lift[6] = curr_j6_tick
            transit_wps.append(sol_lift)
            seed_t = sol_lift

    if xy_dist > 8.0:
        sol_above, _, _ = kinematics.solve_ik_flexible_pitch(
            x_mm, y_mm, transit_z,
            preferred_pitch_deg=90.0, roll_deg=verify_roll_deg, seed_ticks=seed_t,
        )
        if sol_above is not None:
            sol_above[5] = verify_j5_tick
            sol_above[6] = curr_j6_tick
            transit_wps.append(sol_above)

    if transit_wps:
        mr_transit = motion.execute_cartesian_path(
            bus,
            step_ticks,
            transit_wps,
            timeout_s=6.5,
            keep_vertical=False,
            settle_after_s=0.0,
            blend_ticks=85,
            enable_gravity_trim=False,
        )
        total_elapsed += mr_transit.elapsed_s
        step_ticks = dict(mr_transit.achieved_ticks)

    # 第 3 段：两段温和垂直下降（先到上方 +20mm 再慢速落位，彻底消除全速下降的惯性过冲敲桌）
    descent_wps: list[dict[int, int]] = []
    seed_d = dict(step_ticks)
    start_d_pose = kinematics.fk_ticks(step_ticks)
    if float(start_d_pose["z_mm"]) > target_z + 24.0:
        mid_z = round((float(start_d_pose["z_mm"]) + target_z) * 0.5, 1)
        sol_mid, _, _ = kinematics.solve_ik_flexible_pitch(
            x_mm, y_mm, mid_z, preferred_pitch_deg=90.0, roll_deg=verify_roll_deg, seed_ticks=seed_d
        )
        if sol_mid is not None:
            sol_mid[5] = verify_j5_tick
            sol_mid[6] = curr_j6_tick
            descent_wps.append(sol_mid)
            seed_d = sol_mid

    target_ticks, err_mm, msg = kinematics.solve_ik_flexible_pitch(
        x_mm, y_mm, target_z, preferred_pitch_deg=90.0, roll_deg=verify_roll_deg, seed_ticks=seed_d
    )
    if target_ticks is None:
        target_ticks = final_ticks
    target_ticks[5] = verify_j5_tick
    target_ticks[6] = curr_j6_tick
    descent_wps.append(target_ticks)

    mr = motion.execute_cartesian_path(
        bus,
        step_ticks,
        descent_wps,
        timeout_s=5.5,
        keep_vertical=False,
        settle_after_s=0.08,
        max_speed_rad_s=0.95,
    )
    total_elapsed += mr.elapsed_s
    ach = mr.achieved_pose
    achieved_err_mm = round(math.hypot(float(ach["x_mm"]) - x_mm, float(ach["y_mm"]) - y_mm), 2)
    close_t = kinematics.gripper_close_tick()
    open_t = kinematics.gripper_open_tick()
    sign = 1 if open_t >= close_t else -1
    warning = (
        "当前夹爪处于张开状态，请以左侧定爪尖为基准核对十字中心（建议闭合夹爪验收更直观）"
        if (curr_j6_tick - close_t) * sign > 120
        else ""
    )
    return {
        "ok": True,
        "predicted": {"x_mm": round(x_mm, 1), "y_mm": round(y_mm, 1), "z_mm": round(target_z, 1)},
        "ik_err_mm": round(err_mm, 2),
        "achieved_err_mm": achieved_err_mm,
        "verify_roll_deg": round(verify_roll_deg, 1),
        "achieved": ach,
        "elapsed_s": round(total_elapsed, 2),
        "warning": warning,
    }


@router.post("/refine-offset")
def refine_calibration_offset(req: RefineOffsetRequest) -> dict[str, Any]:
    """闭环残差清零：对比当前实测爪尖坐标与图像预测坐标，将 (dx, dy, dz) 系统偏置同步吸收进矩阵与标定点。"""
    ticks = runtime.get_servo_ticks()
    if len(ticks) < 5:
        raise HTTPException(status_code=409, detail="未读取到舵机实时位置，请确认串口已连接")
    pose = kinematics.fk_ticks(ticks)
    with _lock:
        calib = _load_calib()
        _require_handeye_unlocked(calib)
        if not calib.get("calibrated") or not calib.get("homography"):
            raise HTTPException(status_code=400, detail="请先完成基础标定解算")
        pred_x, pred_y = pixel_to_robot_xy(calib["homography"], req.u, req.v)
        pred_z = eval_table_z(calib.get("table_plane"), pred_x, pred_y, float(calib.get("surface_z_mm") or 0.0))

        dx = round(float(pose["x_mm"]) - pred_x, 2)
        dy = round(float(pose["y_mm"]) - pred_y, 2)
        dz = round(float(pose["z_mm"]) - pred_z, 2)
        if abs(dx) > 40.0 or abs(dy) > 40.0:
            raise HTTPException(
                status_code=400,
                detail=f"水平残差偏置过大 ({dx:+.1f}, {dy:+.1f})mm，请确认当前爪尖确实对准所选靶点，或重新标定",
            )
        if abs(dz) > 25.0:
            raise HTTPException(
                status_code=400,
                detail=f"高度残差偏置过大 ({dz:+.1f} mm)，请先开启示教模式将闭合爪尖轻触桌面靶点中心（而非悬停空中）后再点「清残差」",
            )

        h_new = shift_homography_xy(calib["homography"], dx, dy)
        calib["homography"] = [[float(v) for v in row] for row in h_new.tolist()]

        # 同步平移已录标定点，确保 points 与 homography 保持一致，避免启动自检误报回投误差过大
        all_uvs: list[list[float]] = []
        all_xys: list[list[float]] = []
        pts = calib.get("points") or {}
        for pid in POINT_IDS:
            pt = pts.get(pid)
            if not isinstance(pt, dict):
                continue
            if pt.get("x_mm") is not None:
                pt["x_mm"] = round(float(pt["x_mm"]) + dx, 2)
            if pt.get("y_mm") is not None:
                pt["y_mm"] = round(float(pt["y_mm"]) + dy, 2)
            if pt.get("z_mm") is not None:
                pt["z_mm"] = round(float(pt["z_mm"]) + dz, 2)
            if all(pt.get(k) is not None for k in ("u", "v", "x_mm", "y_mm")):
                all_uvs.append([float(pt["u"]), float(pt["v"])])
                all_xys.append([float(pt["x_mm"]), float(pt["y_mm"])])

        if len(all_uvs) >= 4:
            ev = evaluate_reprojection(calib["homography"], all_uvs, all_xys)
            calib["mean_error_mm"] = ev["mean_error_mm"]

        if calib.get("table_plane") and len(calib["table_plane"]) == 3:
            plane = [float(v) for v in calib["table_plane"]]
            # 平移 (dx, dy) 后平面常数项需满足 a*(x+dx) + b*(y+dy) + c' = a*x + b*y + c + dz
            plane[2] = round(plane[2] + dz - plane[0] * dx - plane[1] * dy, 3)
            calib["table_plane"] = plane
        if calib.get("surface_z_mm") is not None:
            calib["surface_z_mm"] = round(float(calib["surface_z_mm"]) + dz, 2)
        calib["offset_dx_mm"] = round(float(calib.get("offset_dx_mm") or 0.0) + dx, 2)
        calib["offset_dy_mm"] = round(float(calib.get("offset_dy_mm") or 0.0) + dy, 2)
        calib["offset_dz_mm"] = round(float(calib.get("offset_dz_mm") or 0.0) + dz, 2)
        calib["diagnostics"] = _compute_handeye_diagnostics(calib)
        _save_calib(calib)

    return {
        "ok": True,
        "delta": {"dx_mm": dx, "dy_mm": dy, "dz_mm": dz},
        "calibration": calib,
    }


@router.post("/finalize")
def finalize_handeye_calibration() -> dict[str, Any]:
    """锁定已完成并验收通过的手眼标定结果，防止误触回退修改。"""
    with _lock:
        calib = _load_calib()
        if not calib.get("calibrated") or not calib.get("homography"):
            raise HTTPException(status_code=400, detail="请先完成手眼标定解算后再锁定完成")
        calib["finalized"] = True
        _save_calib(calib)
    return {"ok": True, "calibration": calib}


@router.post("/reset")
def reset_calibration() -> dict[str, Any]:
    uid = get_current_user_id()
    with _lock:
        _captured_by_user.pop(uid, None)
        calib = _default_calib()
        _save_calib(calib)
    return {"ok": True, "calibration": calib}


def _finite_float_or_none(val: Any, lo: float = -2000.0, hi: float = 4096.0) -> float | None:
    if val is None or isinstance(val, bool):
        return None
    try:
        num = float(val)
    except (TypeError, ValueError):
        return None
    if not math.isfinite(num) or num < lo or num > hi:
        return None
    return num


def _sanitize_imported_handeye(payload: Any) -> dict[str, Any]:
    """校验并清洗导入的手眼标定 JSON（支持包装信封或裸标定对象）。"""
    if not isinstance(payload, dict):
        raise HTTPException(status_code=400, detail="导入数据必须为 JSON 对象")

    schema = str(payload.get("schema") or "")
    if schema.startswith("so101.end_effector"):
        raise HTTPException(status_code=400, detail="该文件为末端标定配置，请切换到「末端标定」页面导入")

    if isinstance(payload.get("handeye"), dict):
        src = payload["handeye"]
    elif isinstance(payload.get("calibration"), dict):
        src = payload["calibration"]
    else:
        src = payload

    handeye_keys = {"points", "homography", "scan_ticks", "surface_z_mm", "table_plane", "calibrated"}
    if not any(k in src for k in handeye_keys):
        raise HTTPException(status_code=400, detail="JSON 中未包含有效的手眼标定字段")

    calib = _default_calib()

    # 分辨率与扫描位
    for dim_key, default_v in (("image_width", 640), ("image_height", 480)):
        val = _finite_float_or_none(src.get(dim_key), 160.0, 4096.0)
        calib[dim_key] = int(round(val)) if val is not None else default_v

    raw_st = src.get("scan_ticks")
    if isinstance(raw_st, dict):
        clean_st: dict[str, int] = {}
        for k, v in raw_st.items():
            try:
                sid = int(k)
            except (TypeError, ValueError):
                continue
            fv = _finite_float_or_none(v, float(kinematics.POSITION_MIN), float(kinematics.POSITION_MAX))
            if 1 <= sid <= 6 and fv is not None:
                clean_st[str(sid)] = int(round(fv))
        calib["scan_ticks"] = clean_st if len(clean_st) >= 5 else None

    # 标定点 P1~P4, P0
    raw_pts = src.get("points")
    if isinstance(raw_pts, dict):
        for pid in POINT_IDS:
            pt_in = raw_pts.get(pid)
            if not isinstance(pt_in, dict):
                continue
            u_v = _finite_float_or_none(pt_in.get("u"), 0.0, 4096.0)
            v_v = _finite_float_or_none(pt_in.get("v"), 0.0, 4096.0)
            x_v = _finite_float_or_none(pt_in.get("x_mm"), -500.0, 500.0)
            y_v = _finite_float_or_none(pt_in.get("y_mm"), -500.0, 500.0)
            z_v = _finite_float_or_none(pt_in.get("z_mm"), -300.0, 400.0)
            calib["points"][pid] = {
                "u": round(u_v, 2) if u_v is not None else None,
                "v": round(v_v, 2) if v_v is not None else None,
                "x_mm": round(x_v, 2) if x_v is not None else None,
                "y_mm": round(y_v, 2) if y_v is not None else None,
                "z_mm": round(z_v, 2) if z_v is not None else None,
            }

    # 偏置项与桌面高度/平面
    for ok_key in ("offset_dx_mm", "offset_dy_mm", "offset_dz_mm"):
        ov = _finite_float_or_none(src.get(ok_key), -120.0, 120.0)
        calib[ok_key] = round(ov, 2) if ov is not None else 0.0

    sz = _finite_float_or_none(src.get("surface_z_mm"), -200.0, 200.0)
    calib["surface_z_mm"] = round(sz, 2) if sz is not None else None

    tp = src.get("table_plane")
    if isinstance(tp, list) and len(tp) == 3:
        vals = [_finite_float_or_none(v, -1000.0, 1000.0) for v in tp]
        if all(v is not None for v in vals):
            calib["table_plane"] = [float(v) for v in vals if v is not None]

    # 单应性矩阵：优先校验导入的 3x3，若未附带但 4 点齐全则自动解算
    raw_h = src.get("homography")
    valid_h: list[list[float]] | None = None
    if isinstance(raw_h, list) and len(raw_h) == 3 and all(isinstance(r, list) and len(r) == 3 for r in raw_h):
        try:
            import numpy as np

            mat = np.asarray(raw_h, dtype=np.float64)
            if mat.shape == (3, 3) and bool(np.all(np.isfinite(mat))) and abs(float(np.linalg.det(mat))) > 1e-12:
                valid_h = [[float(v) for v in row] for row in mat.tolist()]
        except Exception:
            valid_h = None

    complete_4 = [
        calib["points"][pid]
        for pid in ("P1", "P2", "P3", "P4")
        if all(calib["points"][pid].get(k) is not None for k in ("u", "v", "x_mm", "y_mm"))
    ]
    if valid_h is None and len(complete_4) == 4:
        try:
            uvs = [[float(p["u"]), float(p["v"])] for p in complete_4]
            xys = [[float(p["x_mm"]), float(p["y_mm"])] for p in complete_4]
            p0 = calib["points"]["P0"]
            if all(p0.get(k) is not None for k in ("u", "v", "x_mm", "y_mm")):
                uvs.append([float(p0["u"]), float(p0["v"])])
                xys.append([float(p0["x_mm"]), float(p0["y_mm"])])
            h_calc = compute_homography(uvs, xys)
            valid_h = [[float(v) for v in row] for row in h_calc.tolist()]
            if calib["table_plane"] is None:
                xyzs = [
                    [float(p["x_mm"]), float(p["y_mm"]), float(p["z_mm"])]
                    for p in (*complete_4, p0)
                    if p.get("x_mm") is not None and p.get("y_mm") is not None and p.get("z_mm") is not None
                ]
                if len(xyzs) >= 3:
                    calib["table_plane"] = fit_table_plane(xyzs)
                    if calib["surface_z_mm"] is None:
                        calib["surface_z_mm"] = round(sum(pt[2] for pt in xyzs) / len(xyzs), 2)
        except Exception:
            valid_h = None

    calib["homography"] = valid_h
    me = _finite_float_or_none(src.get("mean_error_mm"), 0.0, 500.0)
    ce = _finite_float_or_none(src.get("check_error_mm"), 0.0, 500.0)
    if me is None and valid_h is not None and len(complete_4) == 4:
        try:
            ev = evaluate_reprojection(
                valid_h,
                [[float(p["u"]), float(p["v"])] for p in complete_4],
                [[float(p["x_mm"]), float(p["y_mm"])] for p in complete_4],
            )
            me = ev["mean_error_mm"]
        except Exception:
            me = None
    calib["mean_error_mm"] = round(me, 2) if me is not None else None
    calib["check_error_mm"] = round(ce, 2) if ce is not None else None
    rr = _finite_float_or_none(src.get("record_roll_deg"), -180.0, 180.0)
    calib["record_roll_deg"] = round(rr, 1) if rr is not None else None

    wants_calibrated = bool(src.get("calibrated", valid_h is not None))
    if wants_calibrated and valid_h is None:
        raise HTTPException(status_code=400, detail="导入的手眼标定缺少有效的单应性矩阵 (homography) 或 P1~P4 对应点")
    calib["calibrated"] = bool(wants_calibrated and valid_h is not None)
    if calib["calibrated"]:
        calib["finalized"] = bool(src.get("finalized", True))
        calib["diagnostics"] = _compute_handeye_diagnostics(calib)
    else:
        calib["finalized"] = False
    return calib


@router.get("/export")
def export_handeye_calibration() -> dict[str, Any]:
    with _lock:
        calib = _load_calib()
    return {
        "ok": True,
        "schema": "so101.handeye_calibration.v1",
        "exported_at": time.strftime("%Y-%m-%d %H:%M:%S"),
        "calibration": calib,
    }


@router.post("/import")
def import_handeye_calibration(payload: dict[str, Any] = Body(...)) -> dict[str, Any]:
    clean = _sanitize_imported_handeye(payload)
    with _lock:
        _save_calib(clean)
        saved = _load_calib()
    return {
        "ok": True,
        "calibration": saved,
        "robot": _live_robot_info(),
    }


# ==================== 末端（夹爪 + TCP 偏置）标定 ====================


class EndEffectorRecordGripperRequest(BaseModel):
    kind: str = Field(..., pattern="^(open|close|hold_sample)$")


class EndEffectorSaveRequest(BaseModel):
    open_tick: int | None = Field(None, ge=0, le=4095)
    close_tick: int | None = Field(None, ge=0, le=4095)
    hold_min_tick: int | None = Field(None, ge=0, le=4095)
    hold_max_tick: int | None = Field(None, ge=0, le=4095)
    relief_ticks: int | None = Field(None, ge=0, le=120)
    tip_x_mm: float | None = Field(None, ge=-80.0, le=80.0)
    tip_y_mm: float | None = Field(None, ge=-80.0, le=80.0)
    tip_z_mm: float | None = Field(None, ge=-200.0, le=-20.0)


class EndEffectorTestGripperRequest(BaseModel):
    open: bool


class EndEffectorTcpRecordRequest(BaseModel):
    slot: str = Field(..., pattern="^(T1|T2|T3|T4)$")


def _live_ee_robot_info() -> dict[str, Any]:
    servos = runtime.servos()
    ticks = runtime.get_servo_ticks()
    connected = bool(ticks)
    pose = kinematics.fk_ticks(ticks) if connected else None
    g_info = servos.get("6", {}) if isinstance(servos, dict) else {}
    g_tick = ticks.get(6)
    return {
        "connected": connected,
        "teach_mode": runtime.teach_mode(),
        "ticks": {str(k): v for k, v in ticks.items()},
        "pose": pose,
        "gripper_tick": g_tick,
        "gripper_pct": kinematics.gripper_tick_to_pct(g_tick) if g_tick is not None else None,
        "gripper_load": g_info.get("load") or 0,
        "gripper_holding": kinematics.is_gripper_holding(g_tick) if g_tick is not None else False,
    }


@router.get("/end-effector/state")
def get_end_effector_state() -> dict[str, Any]:
    return {
        "ok": True,
        "calibration": kinematics.get_end_effector_calib(),
        "defaults": kinematics.default_end_effector_calib(),
        "robot": _live_ee_robot_info(),
    }


@router.post("/end-effector/record-gripper")
def record_end_effector_gripper(req: EndEffectorRecordGripperRequest) -> dict[str, Any]:
    ticks = runtime.get_servo_ticks()
    g_tick = ticks.get(6)
    if g_tick is None:
        raise HTTPException(status_code=409, detail="未读取到 6 号夹爪舵机位置，请先连接串口")

    from so101.motion.trajectory import get_hardware_joint_limits

    recorded_val = int(g_tick)
    margin_note = ""
    hw6 = get_hardware_joint_limits().get(6)

    with _lock:
        calib = kinematics.get_end_effector_calib()
        _require_ee_unlocked(calib)
        if req.kind in ("open", "close"):
            if hw6 is not None and (hw6[1] - hw6[0]) >= 200:
                # 闭合端留 60 tick、张开端留 35 tick 安全余量，防止 J6 贴着硬限位顶死扫齿
                hw_lo, hw_hi = hw6
                ref_open = int(calib.get("open_tick", 2850))
                ref_close = int(calib.get("close_tick", 1450))
                normal_dir = (ref_open >= ref_close) if req.kind == "close" else (recorded_val >= ref_close)
                lo_m = 60 if normal_dir else 35
                hi_m = 35 if normal_dir else 60
                clamped = max(hw_lo + lo_m, min(hw_hi - hi_m, recorded_val))
                if clamped != recorded_val:
                    recorded_val = clamped
                    margin_note = f"已自动从硬限位 {g_tick} 留出防卡死安全余量至 {recorded_val}"
            elif req.kind == "close":
                # 若新舵机出厂 EEPROM 未设限位 (0..4095)，仍向张开方向留出 45 tick 防手捏顶死
                ref_open = int(calib.get("open_tick", 2850))
                if abs(ref_open - recorded_val) >= 150:
                    step = 45 if ref_open > recorded_val else -45
                    recorded_val = max(0, min(4095, recorded_val + step))
                    margin_note = f"已自动留出 45 tick 防卡死余量（{g_tick} -> {recorded_val}）"
        if req.kind == "open":
            calib["open_tick"] = recorded_val
        elif req.kind == "close":
            calib["close_tick"] = recorded_val
        elif req.kind == "hold_sample":
            # 用当前实际夹住物体的刻度，将持物下限放在「空闭位」与「实测夹持位」中间偏空闭一侧
            close_t = int(calib["close_tick"])
            open_t = int(calib["open_tick"])
            lo_t, hi_t = (close_t, open_t) if close_t <= open_t else (open_t, close_t)
            if not (lo_t + 20 <= int(g_tick) <= hi_t - 20):
                raise HTTPException(
                    status_code=400,
                    detail=f"当前夹爪刻度 {g_tick} 过接近空闭({close_t})或全开({open_t})，请先夹住目标物体再录",
                )
            gap = abs(int(g_tick) - close_t)
            margin = max(25, min(int(gap * 0.45), 140))
            if open_t >= close_t:
                calib["hold_min_tick"] = min(int(g_tick) - 15, close_t + margin)
                calib["hold_max_tick"] = max(calib["hold_min_tick"] + 40, open_t - max(220, int(abs(open_t - close_t) * 0.28)))
            else:
                calib["hold_max_tick"] = max(int(g_tick) + 15, close_t - margin)
                calib["hold_min_tick"] = min(calib["hold_max_tick"] - 40, open_t + max(220, int(abs(open_t - close_t) * 0.28)))

        if req.kind in ("open", "close"):
            open_t = int(calib["open_tick"])
            close_t = int(calib["close_tick"])
            span = abs(open_t - close_t)
            if span >= 80:
                margin_close = kinematics.default_hold_min_margin(span)
                # 张开端留出约 28% 余量，避免 6 号舵机张爪微欠程（如 2880 tick）落入持物区间造成误判
                margin_open = max(220, int(span * 0.28))
                if open_t >= close_t:
                    calib["hold_min_tick"] = min(open_t - 30, close_t + margin_close)
                    calib["hold_max_tick"] = max(calib["hold_min_tick"] + 30, open_t - margin_open)
                else:
                    calib["hold_max_tick"] = max(open_t + 30, close_t - margin_close)
                    calib["hold_min_tick"] = min(calib["hold_max_tick"] - 30, open_t + margin_open)
        calib["gripper_calibrated"] = True
        calib["calibrated"] = True
        stroke_health = kinematics.check_gripper_stroke_health(int(calib["open_tick"]), int(calib["close_tick"]))
        saved = kinematics.save_end_effector_calib(calib)

    return {
        "ok": True,
        "recorded_tick": recorded_val,
        "raw_tick": int(g_tick),
        "margin_note": margin_note,
        "stroke_health": stroke_health,
        "calibration": saved,
        "robot": _live_ee_robot_info(),
    }


@router.post("/end-effector/save")
def save_end_effector_params(req: EndEffectorSaveRequest) -> dict[str, Any]:
    with _lock:
        calib = kinematics.get_end_effector_calib()
        _require_ee_unlocked(calib)
        gripper_touched = False
        tcp_touched = False
        for k in ("open_tick", "close_tick", "hold_min_tick", "hold_max_tick", "relief_ticks"):
            val = getattr(req, k)
            if val is not None:
                calib[k] = val
                gripper_touched = True
        for k in ("tip_x_mm", "tip_y_mm", "tip_z_mm"):
            val = getattr(req, k)
            if val is not None:
                calib[k] = val
                tcp_touched = True
        stroke_health = kinematics.check_gripper_stroke_health(int(calib["open_tick"]), int(calib["close_tick"]))
        if abs(int(calib["open_tick"]) - int(calib["close_tick"])) < 50:
            raise HTTPException(status_code=400, detail="张开刻度与空闭刻度差值不能小于 50")
        if gripper_touched and stroke_health["level"] == "error":
            raise HTTPException(status_code=400, detail=stroke_health["warning"])
        if gripper_touched:
            calib["gripper_calibrated"] = True
        if tcp_touched:
            calib["tcp_calibrated"] = True
        if gripper_touched or tcp_touched:
            calib["calibrated"] = True
        saved = kinematics.save_end_effector_calib(calib)
    return {"ok": True, "stroke_health": stroke_health, "calibration": saved, "robot": _live_ee_robot_info()}


@router.post("/end-effector/test-gripper")
def test_end_effector_gripper(req: EndEffectorTestGripperRequest) -> dict[str, Any]:
    if runtime.teach_mode():
        raise HTTPException(status_code=409, detail="请先退出示教模式再测试夹爪动作")
    bus = runtime.bus()
    res = motion.execute_gripper(bus, open_gripper=req.open)
    return {"ok": True, "result": res, "robot": _live_ee_robot_info()}


@router.post("/end-effector/tcp/record")
def record_end_effector_tcp_sample(req: EndEffectorTcpRecordRequest) -> dict[str, Any]:
    ticks = runtime.get_servo_ticks()
    if len(ticks) < 5:
        raise HTTPException(status_code=409, detail="未读取到完整 1~5 轴位置，请确认串口已连接")
    pose = kinematics.fk_ticks(ticks)
    warning = ""
    if 6 in ticks:
        close_t = kinematics.gripper_close_tick()
        open_t = kinematics.gripper_open_tick()
        sign = 1 if open_t >= close_t else -1
        if (int(ticks[6]) - close_t) * sign > 120:
            warning = "检测到夹爪处于张开状态，请完全闭合夹爪并用同一闭合爪尖顶住桌面红点再录入，否则 TCP 误差会偏大"
    with _lock:
        calib = kinematics.get_end_effector_calib()
        _require_ee_unlocked(calib)
        calib["tcp_samples"][req.slot] = {
            "ticks": {str(sid): int(ticks[sid]) for sid in range(1, 6)},
            "pitch_deg": pose["pitch_deg"],
            "roll_deg": pose["roll_deg"],
            "x_mm": pose["x_mm"],
            "y_mm": pose["y_mm"],
            "z_mm": pose["z_mm"],
        }
        saved = kinematics.save_end_effector_calib(calib)
    return {"ok": True, "slot": req.slot, "warning": warning, "calibration": saved}


@router.post("/end-effector/tcp/solve")
def solve_end_effector_tcp() -> dict[str, Any]:
    with _lock:
        calib = kinematics.get_end_effector_calib()
        _require_ee_unlocked(calib)
        samples = calib.get("tcp_samples") or {}
        slot_names: list[str] = []
        wrist_tfs: list[list[list[float]]] = []
        rolls: list[float] = []
        pitches: list[float] = []
        for slot in kinematics.TCP_SLOTS:
            item = samples.get(slot)
            if isinstance(item, dict) and isinstance(item.get("ticks"), dict):
                tmap = {int(k): int(v) for k, v in item["ticks"].items()}
                slot_names.append(slot)
                wrist_tfs.append(kinematics.fk_wrist_tf_ticks(tmap))
                pose_i = kinematics.fk_ticks(tmap)
                rolls.append(float(pose_i["roll_deg"]))
                pitches.append(float(pose_i["pitch_deg"]))
        if len(wrist_tfs) < 3:
            raise HTTPException(status_code=400, detail="至少需要录入 3 组不同姿态点（推荐 4 组）才能反算 TCP")

        # 始终使用固定出厂 URDF 先验，避免历史算偏的 TCP 在反复重算时持续污染先验
        prior = (
            float(kinematics.DEFAULT_TIP_X_MM),
            float(kinematics.DEFAULT_TIP_Y_MM),
            float(kinematics.DEFAULT_TIP_Z_MM),
        )
        try:
            tip_mm, pivot_mm, mean_err, sample_errs = kinematics.solve_tcp_pivot_detailed(
                wrist_tfs, prior_tip_mm=prior
            )
        except Exception as exc:
            raise HTTPException(status_code=400, detail=f"TCP 反算失败: {exc}") from exc

        if not (-45.0 <= tip_mm[0] <= 45.0 and -45.0 <= tip_mm[1] <= 45.0 and -160.0 <= tip_mm[2] <= -45.0):
            raise HTTPException(
                status_code=400,
                detail=(
                    f"解算结果超出合理物理范围 ({tip_mm[0]}, {tip_mm[1]}, {tip_mm[2]})mm，"
                    "请确认夹爪完全闭合且 T1~T4 始终用同一闭合爪尖顶住同一红点"
                ),
            )

        sample_errors_map = {slot: err for slot, err in zip(slot_names, sample_errs)}
        max_err = max(sample_errs) if sample_errs else 0.0
        worst_slot = slot_names[sample_errs.index(max_err)] if sample_errs else None
        for slot, err_v in sample_errors_map.items():
            if isinstance(calib["tcp_samples"].get(slot), dict):
                calib["tcp_samples"][slot]["error_mm"] = err_v

        warnings: list[str] = []
        roll_span = (max(rolls) - min(rolls)) if rolls else 0.0
        pitch_span = (max(pitches) - min(pitches)) if pitches else 0.0
        if roll_span < 40.0 and pitch_span < 15.0:
            warnings.append(
                f"各姿态差异过小（Roll 跨度 {roll_span:.0f}°、Pitch 跨度 {pitch_span:.0f}°），请按示范明显转动第 5 轴与俯仰角"
            )
        if mean_err > 3.0 or max_err > 5.0:
            hint_slot = f"（误差最大点为 {worst_slot}: {max_err:.1f} mm，建议优先重录 {worst_slot}）" if worst_slot else ""
            warnings.append(
                f"TCP 拟合残差偏大（均值 {mean_err:.1f} mm / 最大 {max_err:.1f} mm）{hint_slot}，请确认爪尖未漂离红点"
            )

        calib["tip_x_mm"] = tip_mm[0]
        calib["tip_y_mm"] = tip_mm[1]
        calib["tip_z_mm"] = tip_mm[2]
        calib["tcp_fit_error_mm"] = mean_err
        calib["tcp_calibrated"] = True
        calib["calibrated"] = True
        calib["finalized"] = False
        saved = kinematics.save_end_effector_calib(calib)

    return {
        "ok": True,
        "tip_mm": {"x": tip_mm[0], "y": tip_mm[1], "z": tip_mm[2]},
        "pivot_world_mm": {"x": pivot_mm[0], "y": pivot_mm[1], "z": pivot_mm[2]},
        "mean_error_mm": mean_err,
        "max_error_mm": round(max_err, 2),
        "worst_slot": worst_slot,
        "sample_errors_mm": sample_errors_map,
        "warning": "；".join(warnings),
        "warnings": warnings,
        "calibration": saved,
        "robot": _live_ee_robot_info(),
    }


@router.post("/end-effector/tcp/clear-samples")
def clear_end_effector_tcp_samples() -> dict[str, Any]:
    with _lock:
        calib = kinematics.get_end_effector_calib()
        _require_ee_unlocked(calib)
        calib["tcp_samples"] = {slot: None for slot in kinematics.TCP_SLOTS}
        calib["tcp_fit_error_mm"] = None
        saved = kinematics.save_end_effector_calib(calib)
    return {"ok": True, "calibration": saved}


@router.post("/end-effector/finalize")
def finalize_end_effector_calibration() -> dict[str, Any]:
    """锁定已完成并确认通过的末端标定结果，防止误触修改或回退流程。"""
    with _lock:
        calib = kinematics.get_end_effector_calib()
        if not (calib.get("calibrated") or calib.get("gripper_calibrated") or calib.get("tcp_calibrated")):
            raise HTTPException(status_code=400, detail="请先完成末端标定后再锁定完成")
        warning = (
            ""
            if calib.get("gripper_calibrated")
            else "尚未完成第 1 步夹爪张开/空闭行程标定，当前仍使用出厂默认刻度，可能导致空爪误判持物"
        )
        calib["calibrated"] = True
        calib["finalized"] = True
        saved = kinematics.save_end_effector_calib(calib)
    return {"ok": True, "warning": warning, "calibration": saved, "robot": _live_ee_robot_info()}


@router.post("/end-effector/reset")
def reset_end_effector() -> dict[str, Any]:
    with _lock:
        saved = kinematics.reset_end_effector_calib()
    return {"ok": True, "calibration": saved, "robot": _live_ee_robot_info()}


@router.get("/end-effector/export")
def export_end_effector_calibration() -> dict[str, Any]:
    with _lock:
        calib = kinematics.get_end_effector_calib()
    return {
        "ok": True,
        "schema": "so101.end_effector_calibration.v1",
        "exported_at": time.strftime("%Y-%m-%d %H:%M:%S"),
        "calibration": calib,
    }


@router.post("/end-effector/import")
def import_end_effector_calibration(payload: dict[str, Any] = Body(...)) -> dict[str, Any]:
    if not isinstance(payload, dict):
        raise HTTPException(status_code=400, detail="导入数据必须为 JSON 对象")
    schema = str(payload.get("schema") or "")
    if schema.startswith("so101.handeye"):
        raise HTTPException(status_code=400, detail="该文件为手眼标定配置，请切换到「手眼标定」页面导入")

    if isinstance(payload.get("end_effector"), dict):
        src = payload["end_effector"]
    elif isinstance(payload.get("calibration"), dict):
        src = payload["calibration"]
    else:
        src = payload

    ee_keys = {"open_tick", "close_tick", "hold_min_tick", "hold_max_tick", "tip_x_mm", "tip_y_mm", "tip_z_mm"}
    if not any(k in src for k in ee_keys):
        raise HTTPException(status_code=400, detail="JSON 中未包含有效的末端标定字段")

    # 预先校验关键数值范围，避免无效 JSON 被静默吞回默认值
    if "open_tick" in src and "close_tick" in src:
        o_v = _finite_float_or_none(src.get("open_tick"), float(kinematics.POSITION_MIN), float(kinematics.POSITION_MAX))
        c_v = _finite_float_or_none(src.get("close_tick"), float(kinematics.POSITION_MIN), float(kinematics.POSITION_MAX))
        if o_v is None or c_v is None:
            raise HTTPException(status_code=400, detail="导入的 open_tick / close_tick 超出舵机有效范围 [0, 4095]")
        if abs(int(round(o_v)) - int(round(c_v))) < 50:
            raise HTTPException(status_code=400, detail="导入的张开刻度与空闭刻度差值不能小于 50")
        health_pre = kinematics.check_gripper_stroke_health(int(round(o_v)), int(round(c_v)))
        if health_pre["level"] == "error":
            raise HTTPException(status_code=400, detail=health_pre["warning"])

    for tk, lo, hi in (("tip_x_mm", -80.0, 80.0), ("tip_y_mm", -80.0, 80.0), ("tip_z_mm", -200.0, -20.0)):
        if tk in src and _finite_float_or_none(src.get(tk), lo, hi) is None:
            raise HTTPException(status_code=400, detail=f"导入的 {tk} 超出合理物理范围 [{lo}, {hi}] mm")

    clean_in = dict(src)
    if clean_in.get("calibrated", True):
        clean_in["calibrated"] = True
        clean_in["finalized"] = bool(clean_in.get("finalized", True))

    with _lock:
        saved = kinematics.save_end_effector_calib(clean_in)
        stroke_health = kinematics.check_gripper_stroke_health(int(saved["open_tick"]), int(saved["close_tick"]))
    return {
        "ok": True,
        "stroke_health": stroke_health,
        "calibration": saved,
        "robot": _live_ee_robot_info(),
    }
