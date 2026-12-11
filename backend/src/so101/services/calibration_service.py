"""手眼标定与末端标定状态管理、几何诊断与导入校验服务层。"""
from __future__ import annotations

import json
import math
import threading
import time
from typing import Any

from fastapi import HTTPException

from so101 import kinematics
from so101.domain.handeye import (
    compute_homography,
    eval_table_z,
    evaluate_reprojection,
    fit_residual_field,
    fit_table_plane,
    pixel_to_robot_xy,
)
from so101.hardware.runtime import runtime
from so101.repositories import settings_repo

CALIB_SETTING_KEY = "handeye_calibration_json"
POINT_IDS = ("P1", "P2", "P3", "P4", "P0")

_lock = threading.RLock()
# 按账号隔离内存中的标定快照与通电点动指令坐标，防止多账号并发串图/串坐标
_captured_by_user: dict[str, tuple[bytes, tuple[int, int], float]] = {}
# uid -> (cmd_x_mm, cmd_y_mm, cmd_z_mm, cmd_roll_deg, timestamp)
_last_servo_cmd_by_user: dict[str, tuple[float, float, float, float, float]] = {}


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
        "residual_field": None,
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

    p0_delta_mm: dict[str, float] | None = None
    if (
        all(
            isinstance(pts.get(pid), dict)
            and all(pts[pid].get(k) is not None for k in ("u", "v", "x_mm", "y_mm"))
            for pid in ("P1", "P2", "P3", "P4", "P0")
        )
    ):
        try:
            uv4 = [[float(pts[pid]["u"]), float(pts[pid]["v"])] for pid in ("P1", "P2", "P3", "P4")]
            xy4 = [[float(pts[pid]["x_mm"]), float(pts[pid]["y_mm"])] for pid in ("P1", "P2", "P3", "P4")]
            h4 = compute_homography(uv4, xy4)
            pred_x, pred_y = pixel_to_robot_xy(h4, float(pts["P0"]["u"]), float(pts["P0"]["v"]))
            p0_delta_mm = {
                "dx_mm": round(float(pts["P0"]["x_mm"]) - pred_x, 2),
                "dy_mm": round(float(pts["P0"]["y_mm"]) - pred_y, 2),
            }
        except Exception:
            p0_delta_mm = None

    check_err = calib.get("check_error_mm")
    if isinstance(check_err, (int, float)) and float(check_err) > 3.5:
        delta_txt = ""
        if p0_delta_mm is not None:
            delta_txt = f"（实测相对预测 ΔX={p0_delta_mm['dx_mm']:+.1f}mm, ΔY={p0_delta_mm['dy_mm']:+.1f}mm）"
        if quad_distortion_mm is not None and quad_distortion_mm <= 4.0:
            advice = "四角边长方正，多为录 P0 时回拉方向舵机回差或手扶偏位，建议同向轻触重录 P0 后重算"
        else:
            advice = "请核对角点与 P0 录点，或复核末端 TCP 标定"
        warnings.append(
            f"P0 独立检验误差 {float(check_err):.1f} mm 偏大{delta_txt}（建议 <3.0mm），{advice}"
        )

    tp = calib.get("table_plane")
    if isinstance(tp, list) and len(tp) == 3 and abs(float(tp[0])) > 0.055:
        warnings.append(
            f"桌面纵向拟合坡度偏陡（{float(tp[0]) * 100:.1f}%），可能夹杂远端重力下垂，请确认标定板未超出舒适工作区"
        )

    return {
        "quad_distortion_mm": quad_distortion_mm,
        "near_v_norm": near_v_norm,
        "p0_delta_mm": p0_delta_mm,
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


def _save_calib(data: dict[str, Any], *, preserve_updated_at: bool = False) -> None:
    if not preserve_updated_at or not data.get("updated_at"):
        data["updated_at"] = time.strftime("%Y-%m-%d %H:%M:%S")
    settings_repo.set(CALIB_SETTING_KEY, json.dumps(data, ensure_ascii=False))


def _wrap_roll_deg(deg: float, ndigits: int = 1) -> float:
    """将腕翻角折叠到 (-180, 180]，防止多次姿态校准叠加产生 ±350° 伪角度。"""
    wrapped = math.remainder(float(deg), 360.0)
    if wrapped <= -180.0:
        wrapped = 180.0
    val = round(wrapped, ndigits)
    return 0.0 if val == 0.0 else val


def sync_calibrations_after_posture_change(
    prev_joints: dict[str, Any] | None,
    next_joints: dict[str, Any] | None,
) -> dict[str, bool]:
    """姿态校准（J1~J5）修改后自动无缝同步既有末端标定与手眼标定，确保无需重新标定。

    - 仅 J5 零位平移 Δθ：解析旋转末端 TCP (tip_x, tip_y) 并平移手眼 record_roll_deg，几何精度 0 损失；
    - 若 J1~J4（或 J5 方向）变化：基于已保存的原始舵机刻度 ticks 自动重算末端 TCP 与手眼单应矩阵。
    """
    synced = {"end_effector": False, "handeye": False}
    if not isinstance(next_joints, dict):
        return synced

    prev_map: dict[int, tuple[int, float]] = {}
    next_map: dict[int, tuple[int, float]] = {}
    for sid in range(1, 6):
        pe = (prev_joints or {}).get(str(sid)) if isinstance(prev_joints, dict) else None
        ne = next_joints.get(str(sid))
        prev_map[sid] = (
            -1 if isinstance(pe, dict) and pe.get("sign") == -1 else 1,
            float(pe.get("offset_deg", 0.0)) if isinstance(pe, dict) else 0.0,
        )
        next_map[sid] = (
            -1 if isinstance(ne, dict) and ne.get("sign") == -1 else 1,
            float(ne.get("offset_deg", 0.0)) if isinstance(ne, dict) else 0.0,
        )

    j14_changed = any(
        prev_map[sid][0] != next_map[sid][0] or abs(prev_map[sid][1] - next_map[sid][1]) > 1e-4
        for sid in range(1, 5)
    )
    j5_sign_changed = prev_map[5][0] != next_map[5][0]
    j5_delta = next_map[5][1] - prev_map[5][1]
    only_j5_shift = (not j14_changed) and (not j5_sign_changed) and abs(j5_delta) > 1e-4

    with _lock:
        # 1. 同步末端标定
        ee_key = kinematics.gripper.END_EFFECTOR_CALIB_KEY
        ee_raw = settings_repo.get(ee_key)
        if ee_raw:
            try:
                ee = kinematics.get_end_effector_calib()
                ee_upd_orig = ee.get("updated_at")
                if only_j5_shift and ee.get("tcp_calibrated"):
                    rad = math.radians(j5_delta)
                    c, s = math.cos(rad), math.sin(rad)
                    ox, oy = float(ee["tip_x_mm"]), float(ee["tip_y_mm"])
                    ee["tip_x_mm"] = round(ox * c + oy * s, 2)
                    ee["tip_y_mm"] = round(-ox * s + oy * c, 2)
                    for slot in kinematics.TCP_SLOTS:
                        item = (ee.get("tcp_samples") or {}).get(slot)
                        if isinstance(item, dict) and isinstance(item.get("roll_deg"), (int, float)):
                            item["roll_deg"] = _wrap_roll_deg(float(item["roll_deg"]) + j5_delta, 2)
                    saved_ee = kinematics.save_end_effector_calib(ee)
                    if ee_upd_orig:
                        saved_ee["updated_at"] = ee_upd_orig
                        settings_repo.set(ee_key, json.dumps(saved_ee, ensure_ascii=False))
                        kinematics.refresh_end_effector_calib()
                    synced["end_effector"] = True
                elif (j14_changed or j5_sign_changed) and ee.get("tcp_calibrated"):
                    samples = ee.get("tcp_samples") or {}
                    slot_names: list[str] = []
                    wrist_tfs: list[list[list[float]]] = []
                    for slot in kinematics.TCP_SLOTS:
                        item = samples.get(slot)
                        if isinstance(item, dict) and isinstance(item.get("ticks"), dict) and len(item["ticks"]) >= 5:
                            tmap = {int(k): int(v) for k, v in item["ticks"].items()}
                            slot_names.append(slot)
                            wrist_tfs.append(kinematics.fk_wrist_tf_ticks(tmap))
                    if len(wrist_tfs) >= 3:
                        tip_mm, _, mean_err, sample_errs = kinematics.solve_tcp_pivot_detailed(wrist_tfs)
                        if -45.0 <= tip_mm[0] <= 45.0 and -45.0 <= tip_mm[1] <= 45.0 and -160.0 <= tip_mm[2] <= -45.0:
                            ee["tip_x_mm"], ee["tip_y_mm"], ee["tip_z_mm"] = tip_mm[0], tip_mm[1], tip_mm[2]
                            ee["tcp_fit_error_mm"] = mean_err
                            for slot, err_v in zip(slot_names, sample_errs):
                                if isinstance(samples.get(slot), dict):
                                    samples[slot]["error_mm"] = err_v
                            saved_ee = kinematics.save_end_effector_calib(ee)
                            if ee_upd_orig:
                                saved_ee["updated_at"] = ee_upd_orig
                                settings_repo.set(ee_key, json.dumps(saved_ee, ensure_ascii=False))
                                kinematics.refresh_end_effector_calib()
                            synced["end_effector"] = True
            except Exception:
                pass

        # 2. 同步手眼标定
        he_raw = settings_repo.get(CALIB_SETTING_KEY)
        if he_raw:
            try:
                calib = _load_calib()
                if calib.get("calibrated"):
                    if only_j5_shift:
                        if isinstance(calib.get("record_roll_deg"), (int, float)):
                            calib["record_roll_deg"] = _wrap_roll_deg(float(calib["record_roll_deg"]) + j5_delta, 1)
                        for pid in POINT_IDS:
                            pt = (calib.get("points") or {}).get(pid)
                            if isinstance(pt, dict) and isinstance(pt.get("roll_deg"), (int, float)):
                                pt["roll_deg"] = _wrap_roll_deg(float(pt["roll_deg"]) + j5_delta, 1)
                        _save_calib(calib, preserve_updated_at=True)
                        synced["handeye"] = True
                    elif j14_changed or j5_sign_changed:
                        pts = calib.get("points") or {}
                        has_4_ticks = all(
                            isinstance(pts.get(pid), dict)
                            and isinstance(pts[pid].get("ticks"), dict)
                            and len(pts[pid]["ticks"]) >= 5
                            and pts[pid].get("u") is not None
                            and pts[pid].get("v") is not None
                            for pid in ("P1", "P2", "P3", "P4")
                        )
                        if has_4_ticks:
                            for pid in POINT_IDS:
                                pt = pts.get(pid)
                                if isinstance(pt, dict) and isinstance(pt.get("ticks"), dict) and len(pt["ticks"]) >= 5:
                                    tmap = {int(k): int(v) for k, v in pt["ticks"].items()}
                                    pose = kinematics.fk_ticks(tmap)
                                    hoff = float(pt.get("hover_offset_mm") or 0.0)
                                    pt["x_mm"] = round(float(pose["x_mm"]), 2)
                                    pt["y_mm"] = round(float(pose["y_mm"]), 2)
                                    pt["z_mm"] = round(float(pose["z_mm"]) - hoff, 2)
                                    pt["roll_deg"] = round(float(pose["roll_deg"]), 1)
                                    pt["pitch_deg"] = round(float(pose["pitch_deg"]), 1)
                            uv4 = [[float(pts[p]["u"]), float(pts[p]["v"])] for p in ("P1", "P2", "P3", "P4")]
                            xy4 = [[float(pts[p]["x_mm"]), float(pts[p]["y_mm"])] for p in ("P1", "P2", "P3", "P4")]
                            z4 = [float(pts[p]["z_mm"]) for p in ("P1", "P2", "P3", "P4")]
                            h4 = compute_homography(uv4, xy4)
                            all_uvs = list(uv4)
                            all_xys = list(xy4)
                            all_xyzs = [[xy[0], xy[1], z] for xy, z in zip(xy4, z4)]
                            h_final = h4
                            check_err = None
                            p0 = pts.get("P0") or {}
                            if all(p0.get(k) is not None for k in ("u", "v", "x_mm", "y_mm")):
                                p0_uv = [float(p0["u"]), float(p0["v"])]
                                p0_xy = [float(p0["x_mm"]), float(p0["y_mm"])]
                                check_err = evaluate_reprojection(h4, [p0_uv], [p0_xy])["mean_error_mm"]
                                all_uvs.append(p0_uv)
                                all_xys.append(p0_xy)
                                if p0.get("z_mm") is not None:
                                    all_xyzs.append([p0_xy[0], p0_xy[1], float(p0["z_mm"])])
                                h_final = compute_homography(all_uvs, all_xys)
                            rf = fit_residual_field(h_final, all_uvs, all_xys)
                            ev = evaluate_reprojection(h_final, all_uvs, all_xys, residual_field=rf)
                            rec_rolls = sorted(
                                float(pts[p]["roll_deg"])
                                for p in ("P1", "P2", "P3", "P4")
                                if pts[p].get("roll_deg") is not None
                            )
                            calib["homography"] = [[float(v) for v in row] for row in h_final.tolist()]
                            calib["residual_field"] = rf
                            calib["table_plane"] = fit_table_plane(all_xyzs)
                            calib["surface_z_mm"] = round(sum(p[2] for p in all_xyzs) / len(all_xyzs), 2)
                            calib["record_roll_deg"] = round(rec_rolls[len(rec_rolls) // 2], 1) if rec_rolls else None
                            calib["mean_error_mm"] = ev["mean_error_mm"]
                            calib["check_error_mm"] = check_err
                            calib["diagnostics"] = _compute_handeye_diagnostics(calib)
                            _save_calib(calib, preserve_updated_at=True)
                            synced["handeye"] = True
            except Exception:
                pass

    return synced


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
    p0_pt = calib["points"]["P0"]
    if (
        valid_h is not None
        and len(complete_4) == 4
        and all(p0_pt.get(k) is not None for k in ("u", "v", "x_mm", "y_mm"))
    ):
        all_pts_5 = [*complete_4, p0_pt]
        calib["residual_field"] = fit_residual_field(
            valid_h,
            [[float(p["u"]), float(p["v"])] for p in all_pts_5],
            [[float(p["x_mm"]), float(p["y_mm"])] for p in all_pts_5],
        )
    else:
        calib["residual_field"] = None
    me = _finite_float_or_none(src.get("mean_error_mm"), 0.0, 500.0)
    ce = _finite_float_or_none(src.get("check_error_mm"), 0.0, 500.0)
    if me is None and valid_h is not None and len(complete_4) == 4:
        try:
            ev = evaluate_reprojection(
                valid_h,
                [[float(p["u"]), float(p["v"])] for p in complete_4],
                [[float(p["x_mm"]), float(p["y_mm"])] for p in complete_4],
                residual_field=calib.get("residual_field"),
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

