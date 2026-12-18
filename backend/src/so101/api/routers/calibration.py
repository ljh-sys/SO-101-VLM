"""手眼标定路由：扫描位管理、标定图拍摄、5 点坐标采集、单应性矩阵解算与飞往验收。

状态诊断/校验已抽离至 `so101.services.calibration_service`，末端标定路由拆至 `end_effector_calibration.py`。
"""
from __future__ import annotations

import logging
import math
import pathlib
import time
from typing import Any

logger = logging.getLogger(__name__)

from fastapi import APIRouter, Body, HTTPException
from fastapi.responses import Response
from pydantic import BaseModel, Field

from so101 import kinematics, motion
from so101.api.routers.end_effector_calibration import (
    EndEffectorRecordGripperRequest,
    EndEffectorSaveRequest,
    EndEffectorTcpRecordRequest,
    EndEffectorTestGripperRequest,
    clear_end_effector_tcp_samples,
    ee_router,
    export_end_effector_calibration,
    finalize_end_effector_calibration,
    get_end_effector_state,
    import_end_effector_calibration,
    record_end_effector_gripper,
    record_end_effector_tcp_sample,
    reset_end_effector,
    save_end_effector_params,
    solve_end_effector_tcp,
    test_end_effector_gripper,
)
from so101.core.auth import get_current_user_id
from so101.domain.handeye import (
    compute_homography,
    eval_table_z,
    evaluate_reprojection,
    fit_residual_field,
    fit_table_plane,
    pixel_to_robot_xy,
    shift_homography_xy,
    shift_residual_field_xy,
)
from so101.domain.handeye_6dof import (
    CharucoBoardSpec,
    capture_jaw_watchdog_template,
    check_jaw_watchdog_drift,
    combine_physical_plane_with_sag,
    default_sag_model,
    detect_charuco_corners,
    eval_sag_dz_mm,
    fit_sag_model_from_touches,
    is_6dof_calib,
    project_pixel_at_ticks,
    refresh_6dof_calib_for_pose,
    render_charuco_overlay_jpeg,
)
from so101.hardware.camera_hub import CAMERA_GST, camera_hub
from so101.hardware.runtime import runtime
from so101.repositories import settings_repo
from so101.services.calibration_service import (
    CALIB_SETTING_KEY,
    POINT_IDS,
    _captured_by_user,
    _charuco_preview_by_user,
    _compute_handeye_diagnostics,
    _default_calib,
    _finite_float_or_none,
    _has_calib_backup,
    _is_convex_quad,
    _last_servo_cmd_by_user,
    _live_ee_robot_info,
    _live_robot_info,
    _load_calib,
    _lock,
    _require_ee_unlocked,
    _require_handeye_unlocked,
    _sanitize_imported_handeye,
    _save_calib,
    abort_auto_6dof_calib,
    auto_probe_sag_2points,
    get_auto_6dof_status,
    get_home_pose_ticks,
    rollback_calib,
    start_auto_6dof_calib,
)

router = APIRouter(prefix="/api/calibration", tags=["calibration"])


class PointPixelRequest(BaseModel):
    point_id: str = Field(..., pattern="^(P1|P2|P3|P4|P0)$")
    u: float = Field(..., ge=0.0, le=4096.0)
    v: float = Field(..., ge=0.0, le=4096.0)


class PointRobotRequest(BaseModel):
    point_id: str = Field(..., pattern="^(P1|P2|P3|P4|P0)$")
    hover_offset_mm: float = Field(0.0, ge=0.0, le=60.0)
    use_commanded: bool = True


class CalibrationJogRequest(BaseModel):
    dx_mm: float = Field(0.0, ge=-50.0, le=50.0)
    dy_mm: float = Field(0.0, ge=-50.0, le=50.0)
    dz_mm: float = Field(0.0, ge=-50.0, le=50.0)


class VerifyGotoRequest(BaseModel):
    u: float = Field(..., ge=0.0, le=4096.0)
    v: float = Field(..., ge=0.0, le=4096.0)
    hover_mm: float = Field(15.0, ge=0.0, le=120.0)
    x_mm: float | None = Field(None, ge=40.0, le=450.0)
    y_mm: float | None = Field(None, ge=-300.0, le=300.0)
    close_gripper: bool = False


class PredictRequest(BaseModel):
    u: float = Field(..., ge=0.0, le=4096.0)
    v: float = Field(..., ge=0.0, le=4096.0)
    use_live_pose: bool = False


class RefineOffsetRequest(BaseModel):
    u: float = Field(..., ge=0.0, le=4096.0)
    v: float = Field(..., ge=0.0, le=4096.0)


class SagRecordRequest(BaseModel):
    slot: str = Field(..., pattern="^(near|far)$")
    use_commanded: bool = True


class VerifyBoardCenterRequest(BaseModel):
    hover_mm: float = Field(10.0, ge=0.0, le=120.0)


@router.get("/state")
def get_calibration_state() -> dict[str, Any]:
    uid = get_current_user_id()
    home_ticks = get_home_pose_ticks(uid)
    with _lock:
        calib = _load_calib()
        if home_ticks is not None and not calib.get("scan_ticks"):
            calib["scan_ticks"] = {str(k): int(v) for k, v in home_ticks.items()}
        if calib.get("calibrated") and calib.get("version") != "v2_6dof" and calib.get("diagnostics") is None:
            calib["diagnostics"] = _compute_handeye_diagnostics(calib)
        snap = _captured_by_user.get(uid)
        has_snapshot = snap is not None
        snap_ts = snap[2] if snap is not None else 0.0
        has_backup = _has_calib_backup()
    return {
        "ok": True,
        "calibration": calib,
        "has_snapshot": has_snapshot,
        "snapshot_ts": snap_ts,
        "has_backup": has_backup,
        "has_home_pose": home_ticks is not None,
        "auto6dof": get_auto_6dof_status(uid),
        "charuco_board_spec": CharucoBoardSpec().to_dict(),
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
        if is_6dof_calib(calib):
            # 6-DoF 标定支持自由修改扫描位，无需重新标定，实时动态重新合成单应并刷新防碰模板
            calib = refresh_6dof_calib_for_pose(calib, scan_ticks={int(k): int(v) for k, v in ticks.items()})
            dev = (settings_repo.get("camera_device") or "").strip()
            if dev and CAMERA_GST is not None:
                try:
                    jpg = camera_hub.capture_fresh_jpeg(device=dev, after_seq=0, timeout_s=2.0)
                    wd = capture_jaw_watchdog_template(jpg)
                    if wd is not None:
                        calib["jaw_watchdog"] = wd
                except Exception:
                    pass
            _save_calib(calib)
        else:
            _require_handeye_unlocked(calib)
            calib["scan_ticks"] = {str(k): int(v) for k, v in ticks.items()}
            _save_calib(calib)
    return {
        "ok": True,
        "scan_ticks": calib["scan_ticks"],
        "pose": pose,
        "calibration": calib,
        "warning": "；".join(warnings),
        "warnings": warnings,
    }


@router.post("/scan-pose/goto")
def goto_scan_pose() -> dict[str, Any]:
    home_ticks = get_home_pose_ticks()
    with _lock:
        calib = _load_calib()
        scan_ticks_raw = calib.get("scan_ticks")
    if is_6dof_calib(calib) and home_ticks is not None:
        target = dict(home_ticks)
    elif isinstance(scan_ticks_raw, dict) and len(scan_ticks_raw) >= 5:
        target = {int(k): int(v) for k, v in scan_ticks_raw.items()}
    elif home_ticks is not None:
        target = dict(home_ticks)
    else:
        raise HTTPException(status_code=400, detail="主页尚未设置初始位置，请先前往「主页」记录初始位姿")
    if runtime.teach_mode():
        raise HTTPException(status_code=409, detail="请先关闭卸力示教模式再移动机械臂")
    bus = runtime.bus()
    curr = runtime.get_servo_ticks()
    if not curr:
        raise HTTPException(status_code=409, detail="未读取到机械臂实时位置")
    _, mr = motion.safe_move_to_preset(bus, curr, target, enable_gravity_trim=True, settle_after_s=0.14)
    uid = get_current_user_id()
    with _lock:
        _last_servo_cmd_by_user.pop(uid, None)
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
        _last_servo_cmd_by_user.pop(uid, None)
        # 重新拍图后原有像素坐标与爪尖坐标已与新底图失配，保留扫描位并清空旧点与旧解算结果
        saved_scan_ticks = calib.get("scan_ticks")
        calib = _default_calib()
        calib["scan_ticks"] = saved_scan_ticks
        calib["image_width"] = width
        calib["image_height"] = height
        _save_calib(calib)

    return {
        "ok": True,
        "width": width,
        "height": height,
        "snapshot_ts": snap_ts,
        "bytes": len(jpg),
        "calibration": calib,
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


@router.post("/jog")
def jog_calibration_cartesian(req: CalibrationJogRequest) -> dict[str, Any]:
    """通电伺服笛卡尔精调：保持竖直腕姿并开启重力补偿，让用户在真实承重悬停态下毫米级对准靶点十字中心。"""
    if runtime.teach_mode():
        raise HTTPException(status_code=409, detail="请先关闭「示教模式」（通电锁紧机械臂）再使用通电点动微调")
    bus = runtime.bus()
    curr = runtime.get_servo_ticks()
    if len(curr) < 5:
        raise HTTPException(status_code=409, detail="未读取到完整舵机实时位置，请确认串口已连接")

    uid = get_current_user_id()
    curr_pose = kinematics.fk_ticks(curr)
    now_ts = time.time()

    with _lock:
        calib = _load_calib()
        last_cmd = _last_servo_cmd_by_user.get(uid)

    # 若上次通电指令在 120s 内且与当前实测位置接近（未被人手移动或归扫描位），基于上次指令坐标累加，杜绝重复微调时被重力静差吃掉步长
    if (
        last_cmd is not None
        and (now_ts - last_cmd[4]) <= 120.0
        and math.hypot(last_cmd[0] - float(curr_pose["x_mm"]), last_cmd[1] - float(curr_pose["y_mm"])) <= 22.0
        and abs(last_cmd[2] - float(curr_pose["z_mm"])) <= 22.0
    ):
        base_x, base_y, base_z, target_roll = last_cmd[0], last_cmd[1], last_cmd[2], last_cmd[3]
    else:
        base_x = float(curr_pose["x_mm"])
        base_y = float(curr_pose["y_mm"])
        base_z = float(curr_pose["z_mm"])
        rec_roll = calib.get("record_roll_deg")
        if isinstance(rec_roll, (int, float)) and math.isfinite(float(rec_roll)):
            target_roll = float(rec_roll)
        else:
            target_roll = float(curr_pose["roll_deg"])

    target_x = round(base_x + float(req.dx_mm), 2)
    target_y = round(base_y + float(req.dy_mm), 2)
    target_z = round(max(kinematics.Z_FLOOR_MM, min(kinematics.Z_MAX_MM, base_z + float(req.dz_mm))), 2)

    sol_ticks, err_mm, msg = kinematics.solve_ik_flexible_pitch(
        target_x,
        target_y,
        target_z,
        preferred_pitch_deg=90.0,
        roll_deg=target_roll,
        seed_ticks=curr,
    )
    if sol_ticks is None:
        raise HTTPException(status_code=400, detail=f"点动目标 ({target_x}, {target_y}, {target_z})mm 逆解不可达: {msg}")
    sol_ticks[5] = kinematics.joint_deg_to_tick(5, target_roll)
    sol_ticks[6] = int(curr.get(6, kinematics.gripper_close_tick()))

    mr = motion.execute_cartesian_path(
        bus,
        curr,
        [sol_ticks],
        timeout_s=3.5,
        keep_vertical=False,
        settle_after_s=0.06,
        max_speed_rad_s=0.85,
        enable_gravity_trim=True,
    )
    with _lock:
        _last_servo_cmd_by_user[uid] = (target_x, target_y, target_z, target_roll, time.time())

    return {
        "ok": True,
        "commanded": {"x_mm": target_x, "y_mm": target_y, "z_mm": target_z, "roll_deg": round(target_roll, 1)},
        "achieved": mr.achieved_pose,
        "ik_err_mm": round(err_mm, 2),
        "blocked": bool(mr.blocked),
        "robot": _live_robot_info(),
    }


@router.post("/point/robot")
def record_point_robot(req: PointRobotRequest) -> dict[str, Any]:
    ticks = runtime.get_servo_ticks()
    if len(ticks) < 5:
        raise HTTPException(status_code=409, detail="未读取到舵机实时位置，请确认串口已连接")
    uid = get_current_user_id()
    is_teach = bool(runtime.teach_mode())
    pose = kinematics.fk_ticks(ticks)
    hover_off = float(req.hover_offset_mm or 0.0)
    record_mode = "teach" if is_teach else "servo"

    x_mm = round(float(pose["x_mm"]), 2)
    y_mm = round(float(pose["y_mm"]), 2)
    z_mm = round(float(pose["z_mm"]) - hover_off, 2)
    roll_deg = round(float(pose["roll_deg"]), 1)
    pitch_deg = round(float(pose["pitch_deg"]), 1)

    # 通电伺服同态精录：使用最新通电指令坐标（自动把 D405 重力形变与舵机静差吸收进标定表）
    if not is_teach and req.use_commanded:
        with _lock:
            last_cmd = _last_servo_cmd_by_user.get(uid)
        if (
            last_cmd is not None
            and (time.time() - last_cmd[4]) <= 120.0
            and math.hypot(last_cmd[0] - float(pose["x_mm"]), last_cmd[1] - float(pose["y_mm"])) <= 22.0
            and abs(last_cmd[2] - float(pose["z_mm"])) <= 22.0
        ):
            x_mm = round(float(last_cmd[0]), 2)
            y_mm = round(float(last_cmd[1]), 2)
            z_mm = round(float(last_cmd[2]) - hover_off, 2)
            roll_deg = round(float(last_cmd[3]), 1)

    warnings: list[str] = []
    ok_reach, reach_msg = kinematics.check_spherical_reach(x_mm, y_mm, z_mm)
    if not ok_reach:
        warnings.append(f"{req.point_id} {reach_msg}，建议把标定板略往机械臂近处移")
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
        pt["mode"] = record_mode
        pt["ticks"] = {str(sid): int(ticks[sid]) for sid in range(1, 6)}
        if hover_off > 0.0:
            pt["hover_offset_mm"] = round(hover_off, 2)
        else:
            pt.pop("hover_offset_mm", None)
        _save_calib(calib)
    return {
        "ok": True,
        "point_id": req.point_id,
        "mode": record_mode,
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

        residual_field = fit_residual_field(h_final, all_uvs, all_xys)
        eval_res = evaluate_reprojection(h_final, all_uvs, all_xys, residual_field=residual_field)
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
        calib["residual_field"] = residual_field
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
    used_live = False
    if req.use_live_pose and is_6dof_calib(calib):
        curr_ticks = runtime.get_servo_ticks()
        if len(curr_ticks) >= 5:
            fk_now = kinematics.fk_ticks(curr_ticks)
            if float(fk_now.get("z_mm") or 0.0) < 50.0:
                raise HTTPException(status_code=409, detail="机械臂当前处于低位，请先点击「回扫描位」再在画面中选点")
            try:
                x_mm, y_mm, z_mm = project_pixel_at_ticks(calib, req.u, req.v, curr_ticks)
                used_live = True
            except ValueError as exc:
                raise HTTPException(status_code=400, detail=str(exc)) from exc
    if not used_live:
        x_mm, y_mm = pixel_to_robot_xy(
            calib["homography"], req.u, req.v, residual_field=calib.get("residual_field")
        )
        z_mm = eval_table_z(calib.get("table_plane"), x_mm, y_mm, float(calib.get("surface_z_mm") or 0.0))
    return {
        "ok": True,
        "u": req.u,
        "v": req.v,
        "x_mm": round(x_mm, 1),
        "y_mm": round(y_mm, 1),
        "surface_z_mm": round(z_mm, 2),
        "used_live_pose": used_live,
    }


@router.post("/verify-goto")
def verify_goto_pixel(req: VerifyGotoRequest) -> dict[str, Any]:
    with _lock:
        calib = _load_calib()
    if not calib.get("calibrated") or not calib.get("homography"):
        raise HTTPException(status_code=400, detail="尚未完成标定解算")
    if runtime.teach_mode():
        raise HTTPException(status_code=409, detail="请先退出示教模式再执行验收移动")

    if req.x_mm is not None and req.y_mm is not None:
        x_mm, y_mm = float(req.x_mm), float(req.y_mm)
    else:
        x_mm, y_mm = pixel_to_robot_xy(
            calib["homography"], req.u, req.v, residual_field=calib.get("residual_field")
        )
    local_z = eval_table_z(calib.get("table_plane"), x_mm, y_mm, float(calib.get("surface_z_mm") or 0.0))

    # 悬停与贴桌高度计算：
    # - 悬停模式以拟合桌面 local_z 为主，仅做有界安全地板（防止个别远端倾斜录点把全局悬停多抬 10+ mm）与轻度远伸下垂补偿；
    # - 贴桌模式（hover_mm <= 2）同样补偿远伸轻度下垂，并关闭末段重力积分微调，避免指尖触桌后积分顶死桌面
    r_xy = math.hypot(x_mm, y_mm)
    base_z = local_z
    has_6dof_sag = (
        is_6dof_calib(calib)
        and isinstance(calib.get("sag_model"), dict)
        and bool(calib["sag_model"].get("calibrated"))
    )
    if not has_6dof_sag:
        if req.hover_mm > 2.0:
            recorded_zs = [
                float(pt["z_mm"])
                for pt in (calib.get("points") or {}).values()
                if isinstance(pt, dict) and pt.get("z_mm") is not None
            ]
            if recorded_zs:
                base_z = max(base_z, min(max(recorded_zs), local_z + 3.0))
            gravity_droop_mm = max(0.0, min(4.0, (r_xy - 250.0) * 0.05))
            base_z += gravity_droop_mm
        else:
            gravity_droop_mm = max(0.0, min(4.0, (r_xy - 240.0) * 0.05))
            base_z += gravity_droop_mm

    target_z = max(kinematics.Z_FLOOR_MM, min(kinematics.Z_MAX_MM, base_z + req.hover_mm))

    bus = runtime.bus()
    if req.close_gripper:
        motion.execute_gripper(bus, open_gripper=False, timeout_s=4.5)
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
        # 悬停验收（hover_mm > 2mm）未接触桌面，开启重力微调消除远端 2~3° 重力下垂造成的 10~12mm XY/Z 偏差；
        # 贴桌验收（hover_mm <= 2mm）关闭重力微调防触桌后积分顶死
        enable_gravity_trim=(req.hover_mm > 2.0),
    )
    uid = get_current_user_id()
    with _lock:
        _last_servo_cmd_by_user[uid] = (round(x_mm, 2), round(y_mm, 2), round(target_z, 2), round(verify_roll_deg, 1), time.time())
    total_elapsed += mr.elapsed_s
    ach = mr.achieved_pose
    achieved_err_mm = round(math.hypot(float(ach["x_mm"]) - x_mm, float(ach["y_mm"]) - y_mm), 2)
    logger.info(
        "点图验收飞往: pred=(%.1f, %.1f, %.1f) ach=(%.1f, %.1f, %.1f) xy_err=%.1fmm hover=%.1fmm trim=%s",
        x_mm, y_mm, target_z,
        float(ach["x_mm"]), float(ach["y_mm"]), float(ach["z_mm"]),
        achieved_err_mm, float(req.hover_mm), req.hover_mm > 2.0,
    )
    close_t = kinematics.gripper_close_tick()
    open_t = kinematics.gripper_open_tick()
    sign = 1 if open_t >= close_t else -1
    warn_parts: list[str] = []
    if mr.blocked:
        warn_parts.append("下降末段受阻（疑似轻顶桌面或接近行程边界），建议改用悬停 +10mm 验收或将标定板移近舒适区")
    if (curr_j6_tick - close_t) * sign > 120:
        warn_parts.append("当前夹爪处于张开状态，请以左侧定爪尖为基准核对十字中心（建议闭合夹爪验收更直观）")
    warning = "；".join(warn_parts)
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
        pred_x, pred_y = pixel_to_robot_xy(
            calib["homography"], req.u, req.v, residual_field=calib.get("residual_field")
        )
        pred_z = eval_table_z(calib.get("table_plane"), pred_x, pred_y, float(calib.get("surface_z_mm") or 0.0))

        # 若当前在通电点动精调态，优先使用指令坐标计算残差（与通电悬停执行态严格对齐）
        uid = get_current_user_id()
        ref_x, ref_y, ref_z = float(pose["x_mm"]), float(pose["y_mm"]), float(pose["z_mm"])
        if not runtime.teach_mode():
            last_cmd = _last_servo_cmd_by_user.get(uid)
            if (
                last_cmd is not None
                and (time.time() - last_cmd[4]) <= 120.0
                and math.hypot(last_cmd[0] - ref_x, last_cmd[1] - ref_y) <= 22.0
                and abs(last_cmd[2] - ref_z) <= 22.0
            ):
                ref_x, ref_y, ref_z = last_cmd[0], last_cmd[1], last_cmd[2]

        dx = round(ref_x - pred_x, 2)
        dy = round(ref_y - pred_y, 2)
        dz = round(ref_z - pred_z, 2)
        if abs(dx) > 40.0 or abs(dy) > 40.0:
            raise HTTPException(
                status_code=400,
                detail=f"水平残差偏置过大 ({dx:+.1f}, {dy:+.1f})mm，请确认当前爪尖确实对准所选靶点，或重新标定",
            )
        if abs(dz) > 25.0:
            raise HTTPException(
                status_code=400,
                detail=f"高度残差偏置过大 ({dz:+.1f} mm)，请将闭合爪尖轻触桌面靶点中心（而非悬停空中）后再点「清残差」",
            )

        h_new = shift_homography_xy(calib["homography"], dx, dy)
        calib["homography"] = [[float(v) for v in row] for row in h_new.tolist()]
        calib["residual_field"] = shift_residual_field_xy(calib.get("residual_field"), dx, dy)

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
            ev = evaluate_reprojection(
                calib["homography"],
                all_uvs,
                all_xys,
                residual_field=calib.get("residual_field"),
            )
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
        _last_servo_cmd_by_user.pop(uid, None)
        calib = _default_calib()
        _save_calib(calib)
    return {"ok": True, "calibration": calib}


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


# ==============================================================================
# 6-DoF ChArUco 自动标定、2 点下垂消零、板心验收、偏移自检与一键回滚路由
# ==============================================================================


def _find_charuco_pdf_path() -> pathlib.Path | None:
    here = pathlib.Path(__file__).resolve()
    for parent in here.parents:
        cand = parent / "docs" / "calibration" / "so101_charuco_A4.pdf"
        if cand.is_file():
            return cand
    return None


@router.get("/charuco/board-pdf")
def download_charuco_board_pdf() -> Response:
    """下载系统默认 A4 横向 ChArUco 标定板 PDF（9x6 / 30mm / 22mm / DICT_4X4_50）。"""
    pdf_path = _find_charuco_pdf_path()
    if pdf_path is None:
        raise HTTPException(status_code=404, detail="未找到标定板文件 docs/calibration/so101_charuco_A4.pdf")
    return Response(
        content=pdf_path.read_bytes(),
        media_type="application/pdf",
        headers={
            "Content-Disposition": 'attachment; filename="so101_charuco_A4.pdf"',
            "Cache-Control": "public, max-age=3600",
        },
    )


@router.get("/charuco/preview")
def preview_charuco_detection() -> dict[str, Any]:
    """实时检测当前腕部相机画面中的 ChArUco 角点并缓存叠加预览图。"""
    uid = get_current_user_id()
    job = get_auto_6dof_status(uid)
    if job.get("status") in ("running", "solving"):
        return {
            "ok": True,
            "running": True,
            "found": int(job.get("last_corner_count") or 0) >= 8,
            "corner_count": int(job.get("last_corner_count") or 0),
            "total_corners": CharucoBoardSpec().to_dict()["total_corners"],
            "marker_count": 0,
            "coverage": 0.0,
            "preview_ts": job.get("preview_ts") or 0.0,
        }
    if CAMERA_GST is None:
        raise HTTPException(status_code=503, detail="主机未安装 GStreamer")
    dev = (settings_repo.get("camera_device") or "").strip()
    if not dev:
        raise HTTPException(status_code=400, detail="尚未配置腕部相机，请先在相机设置中选择设备")
    try:
        jpg = camera_hub.capture_fresh_jpeg(device=dev, after_seq=0, timeout_s=2.5)
    except Exception as exc:
        raise HTTPException(status_code=503, detail=f"获取腕部相机画面失败: {exc}") from exc

    spec = CharucoBoardSpec()
    det = detect_charuco_corners(jpg, spec=spec, min_corners=8)
    overlay = render_charuco_overlay_jpeg(jpg, det, caption="Live Check")
    ts = time.time()
    with _lock:
        _charuco_preview_by_user[uid] = (overlay, ts)
    return {
        "ok": True,
        "running": False,
        "found": bool(det["found"]),
        "corner_count": int(det["corner_count"]),
        "total_corners": int(det["total_corners"]),
        "marker_count": int(det["marker_count"]),
        "coverage": float(det["coverage"]),
        "sharpness": float(det["sharpness"]),
        "preview_ts": ts,
    }


@router.get("/charuco/preview.jpg")
def get_charuco_preview_image() -> Response:
    uid = get_current_user_id()
    with _lock:
        prev = _charuco_preview_by_user.get(uid)
        jpg = prev[0] if prev is not None else None
    if jpg is None:
        raise HTTPException(status_code=404, detail="暂无 ChArUco 预览帧")
    return Response(content=jpg, media_type="image/jpeg", headers={"Cache-Control": "no-store"})


@router.post("/auto6dof/start")
def api_start_auto_6dof() -> dict[str, Any]:
    uid = get_current_user_id()
    job = start_auto_6dof_calib(uid)
    return {"ok": True, "auto6dof": job}


@router.get("/auto6dof/status")
def api_get_auto_6dof_status() -> dict[str, Any]:
    uid = get_current_user_id()
    job = get_auto_6dof_status(uid)
    out: dict[str, Any] = {"ok": True, "auto6dof": job}
    if job.get("status") == "done":
        with _lock:
            out["calibration"] = _load_calib()
            out["has_backup"] = _has_calib_backup()
    return out


@router.post("/auto6dof/abort")
def api_abort_auto_6dof() -> dict[str, Any]:
    uid = get_current_user_id()
    job = abort_auto_6dof_calib(uid)
    return {"ok": True, "auto6dof": job}


@router.post("/sag/record")
def record_sag_touch_point(req: SagRecordRequest) -> dict[str, Any]:
    """记录近端（near）或远端（far）触板点；两点齐全后自动拟合 SO-101 固有径向重力下垂并生效。"""
    ticks = runtime.get_servo_ticks()
    if len(ticks) < 5:
        raise HTTPException(status_code=409, detail="未读取到舵机实时位置，请确认串口已连接")
    uid = get_current_user_id()
    is_teach = bool(runtime.teach_mode())
    pose = kinematics.fk_ticks(ticks)
    x_mm = round(float(pose["x_mm"]), 2)
    y_mm = round(float(pose["y_mm"]), 2)
    z_mm = round(float(pose["z_mm"]), 2)

    if not is_teach and req.use_commanded:
        with _lock:
            last_cmd = _last_servo_cmd_by_user.get(uid)
        if (
            last_cmd is not None
            and (time.time() - last_cmd[4]) <= 120.0
            and math.hypot(last_cmd[0] - x_mm, last_cmd[1] - y_mm) <= 22.0
            and abs(last_cmd[2] - z_mm) <= 22.0
        ):
            x_mm, y_mm, z_mm = round(last_cmd[0], 2), round(last_cmd[1], 2), round(last_cmd[2], 2)

    warnings: list[str] = []
    if float(pose["pitch_deg"]) < 72.0:
        warnings.append(f"当前手腕俯仰角 {pose['pitch_deg']}° 偏斜，建议尽量保持竖直轻触标定板表面")
    if 6 in ticks:
        close_t = kinematics.gripper_close_tick()
        open_t = kinematics.gripper_open_tick()
        sign = 1 if open_t >= close_t else -1
        if (int(ticks[6]) - close_t) * sign > 120:
            warnings.append("检测到夹爪未完全闭合，请闭合夹爪用爪尖轻触板面")

    with _lock:
        calib = _load_calib()
        if not is_6dof_calib(calib):
            raise HTTPException(status_code=400, detail="请先完成一键 6-DoF 自动标定，再执行 2 点下垂消零")
        phys_plane = calib.get("physical_table_plane") or calib.get("board_plane_base")
        if not isinstance(phys_plane, list) or len(phys_plane) != 3:
            raise HTTPException(status_code=400, detail="缺少物理标定板平面参数，请重跑一键自动标定")

        sag_samples = dict(calib.get("sag_samples") or {"near": None, "far": None})
        sag_samples[req.slot] = {
            "slot": req.slot,
            "x_mm": x_mm,
            "y_mm": y_mm,
            "z_mm": z_mm,
            "radius_mm": round(math.hypot(x_mm, y_mm), 1),
            "pitch_deg": round(float(pose["pitch_deg"]), 1),
            "mode": "teach" if is_teach else "servo",
        }
        calib["sag_samples"] = sag_samples

        fitted = False
        if isinstance(sag_samples.get("near"), dict) and isinstance(sag_samples.get("far"), dict):
            try:
                sag_model = fit_sag_model_from_touches(
                    [sag_samples["near"], sag_samples["far"]],
                    physical_table_plane=phys_plane,
                )
            except ValueError as exc:
                raise HTTPException(status_code=400, detail=str(exc)) from exc
            calib["sag_model"] = sag_model
            eff_plane, surf_z = combine_physical_plane_with_sag(phys_plane, sag_model)
            calib["table_plane"] = eff_plane
            calib["surface_z_mm"] = surf_z
            raw_st = calib.get("scan_ticks")
            if isinstance(raw_st, dict) and len(raw_st) >= 5:
                calib = refresh_6dof_calib_for_pose(
                    calib,
                    scan_ticks={int(k): int(v) for k, v in raw_st.items()},
                    physical_table_plane=phys_plane,
                )
            fitted = True
        _save_calib(calib)

    return {
        "ok": True,
        "slot": req.slot,
        "fitted": fitted,
        "sample": sag_samples[req.slot],
        "sag_model": calib.get("sag_model"),
        "calibration": calib,
        "warning": "；".join(warnings),
        "warnings": warnings,
    }


@router.post("/sag/auto-probe")
def api_auto_probe_sag() -> dict[str, Any]:
    """一键全自动近/远 2 点温和触板消零（约 8 秒，触桌即抬并自动拟合下垂曲线）。"""
    return auto_probe_sag_2points()


@router.post("/sag/reset")
def reset_sag_model() -> dict[str, Any]:
    with _lock:
        calib = _load_calib()
        calib["sag_model"] = default_sag_model()
        calib["sag_samples"] = {"near": None, "far": None}
        if is_6dof_calib(calib):
            phys_plane = calib.get("physical_table_plane") or calib.get("board_plane_base")
            raw_st = calib.get("scan_ticks")
            if isinstance(phys_plane, list) and len(phys_plane) == 3 and isinstance(raw_st, dict) and len(raw_st) >= 5:
                calib = refresh_6dof_calib_for_pose(
                    calib,
                    scan_ticks={int(k): int(v) for k, v in raw_st.items()},
                    physical_table_plane=phys_plane,
                )
        _save_calib(calib)
    return {"ok": True, "calibration": calib}


@router.post("/verify-board-center")
def verify_goto_board_center(req: VerifyBoardCenterRequest) -> dict[str, Any]:
    """一键飞往标定板几何中心上方（默认 +10mm）进行直观精度验收。"""
    with _lock:
        calib = _load_calib()
    if not is_6dof_calib(calib):
        raise HTTPException(status_code=400, detail="当前尚未完成 6-DoF 自动标定")
    center = calib.get("board_center_base_mm")
    if not isinstance(center, list) or len(center) < 3:
        raise HTTPException(status_code=400, detail="标定数据缺少标定板中心坐标，请重新标定")
    if runtime.teach_mode():
        raise HTTPException(status_code=409, detail="请先退出示教模式再执行飞往验收")

    x_mm = float(center[0])
    y_mm = float(center[1])
    phys_plane = calib.get("physical_table_plane") or calib.get("board_plane_base")
    z_phys = eval_table_z(phys_plane, x_mm, y_mm, float(center[2]))
    z_sag = eval_sag_dz_mm(calib.get("sag_model"), x_mm, y_mm)
    target_z = max(kinematics.Z_FLOOR_MM, min(kinematics.Z_MAX_MM, z_phys + z_sag + float(req.hover_mm)))

    bus = runtime.bus()
    curr = runtime.get_servo_ticks()
    if len(curr) < 5:
        raise HTTPException(status_code=409, detail="未读取到机械臂实时位置")

    verify_roll = 0.0
    verify_j5 = kinematics.joint_deg_to_tick(5, verify_roll)
    curr_j6 = int(curr.get(6, kinematics.gripper_close_tick()))
    curr_pose = kinematics.fk_ticks(curr)

    final_ticks, err_mm, msg = kinematics.solve_ik_flexible_pitch(
        x_mm, y_mm, target_z, preferred_pitch_deg=90.0, roll_deg=verify_roll, seed_ticks=curr
    )
    if final_ticks is None:
        raise HTTPException(status_code=400, detail=f"标定板中心 ({x_mm:.1f}, {y_mm:.1f}, {target_z:.1f})mm 不可达: {msg}")
    final_ticks[5] = verify_j5
    final_ticks[6] = curr_j6

    transit_z = min(kinematics.Z_MAX_MM, max(target_z + 55.0, float(curr_pose["z_mm"]) + 25.0))
    wps: list[dict[int, int]] = []
    seed_t = dict(curr)
    if float(curr_pose["z_mm"]) < transit_z - 8.0:
        sol_up, _, _ = kinematics.solve_ik_flexible_pitch(
            float(curr_pose["x_mm"]), float(curr_pose["y_mm"]), transit_z,
            preferred_pitch_deg=90.0, roll_deg=verify_roll, seed_ticks=seed_t,
        )
        if sol_up is not None:
            sol_up[5], sol_up[6] = verify_j5, curr_j6
            wps.append(sol_up)
            seed_t = sol_up

    sol_over, _, _ = kinematics.solve_ik_flexible_pitch(
        x_mm, y_mm, transit_z, preferred_pitch_deg=90.0, roll_deg=verify_roll, seed_ticks=seed_t
    )
    if sol_over is not None:
        sol_over[5], sol_over[6] = verify_j5, curr_j6
        wps.append(sol_over)

    step_ticks = dict(curr)
    total_elapsed = 0.0
    if wps:
        mr1 = motion.execute_cartesian_path(
            bus, step_ticks, wps, timeout_s=6.0, keep_vertical=False, settle_after_s=0.0, blend_ticks=85, enable_gravity_trim=False
        )
        total_elapsed += mr1.elapsed_s
        step_ticks = dict(mr1.achieved_ticks)

    mr2 = motion.execute_cartesian_path(
        bus,
        step_ticks,
        [final_ticks],
        timeout_s=5.0,
        keep_vertical=False,
        settle_after_s=0.08,
        max_speed_rad_s=0.90,
        enable_gravity_trim=req.hover_mm > 2.0,
    )
    total_elapsed += mr2.elapsed_s
    uid = get_current_user_id()
    with _lock:
        _last_servo_cmd_by_user[uid] = (round(x_mm, 2), round(y_mm, 2), round(target_z, 2), verify_roll, time.time())
    return {
        "ok": True,
        "target": {"x_mm": round(x_mm, 1), "y_mm": round(y_mm, 1), "z_mm": round(target_z, 1)},
        "achieved": mr2.achieved_pose,
        "ik_err_mm": round(err_mm, 2),
        "elapsed_s": round(total_elapsed, 2),
        "blocked": bool(mr2.blocked),
    }


@router.post("/watchdog/check")
def api_check_camera_watchdog() -> dict[str, Any]:
    """在当前扫描位执行 <5ms 腕部相机防碰撞漂移自检。"""
    with _lock:
        calib = _load_calib()
    wd = calib.get("jaw_watchdog") if isinstance(calib, dict) else None
    if not wd:
        return {"ok": True, "checked": False, "drifted": False, "warning": "尚未建立防碰基准模板，请先运行一次 6-DoF 自动标定"}
    dev = (settings_repo.get("camera_device") or "").strip()
    if not dev or CAMERA_GST is None:
        raise HTTPException(status_code=503, detail="腕部相机未连接")
    jpg = camera_hub.capture_fresh_jpeg(device=dev, after_seq=0, timeout_s=2.5)
    chk = check_jaw_watchdog_drift(jpg, wd)
    return {"ok": True, **chk}


@router.post("/rollback")
def api_rollback_calibration() -> dict[str, Any]:
    """一键回退到上一次自动备份的手眼标定数据。"""
    restored = rollback_calib()
    return {
        "ok": True,
        "calibration": restored,
        "has_backup": _has_calib_backup(),
        "robot": _live_robot_info(),
    }



router.include_router(ee_router)
