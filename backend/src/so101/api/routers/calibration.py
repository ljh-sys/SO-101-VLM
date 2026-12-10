"""手眼标定路由：扫描位管理、标定图拍摄、5 点坐标采集、单应性矩阵解算与飞往验收。

状态诊断/校验已抽离至 `so101.services.calibration_service`，末端标定路由拆至 `end_effector_calibration.py`。
"""
from __future__ import annotations

import math
import time
from typing import Any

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
    fit_table_plane,
    pixel_to_robot_xy,
    shift_homography_xy,
)
from so101.hardware.camera_hub import CAMERA_GST, camera_hub
from so101.hardware.runtime import runtime
from so101.repositories import settings_repo
from so101.services.calibration_service import (
    CALIB_SETTING_KEY,
    POINT_IDS,
    _captured_by_user,
    _compute_handeye_diagnostics,
    _default_calib,
    _finite_float_or_none,
    _is_convex_quad,
    _live_ee_robot_info,
    _live_robot_info,
    _load_calib,
    _lock,
    _require_ee_unlocked,
    _require_handeye_unlocked,
    _sanitize_imported_handeye,
    _save_calib,
)

router = APIRouter(prefix="/api/calibration", tags=["calibration"])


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



router.include_router(ee_router)
