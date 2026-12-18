"""手眼标定与末端标定状态管理、几何诊断与导入校验服务层。"""
from __future__ import annotations

import json
import logging
import math
import threading
import time
from typing import Any

from fastapi import HTTPException

from so101 import kinematics, motion
from so101.core.auth import get_current_user_id, get_current_username, run_in_user_context
from so101.domain.handeye import (
    compute_homography,
    eval_table_z,
    evaluate_reprojection,
    fit_residual_field,
    fit_table_plane,
    pixel_to_robot_xy,
)
from so101.domain.handeye_6dof import (
    CharucoBoardSpec,
    capture_jaw_watchdog_template,
    combine_physical_plane_with_sag,
    default_sag_model,
    detect_charuco_corners,
    fit_live_table_plane_ransac,
    fit_sag_model_from_touches,
    generate_charuco_capture_poses,
    is_6dof_calib,
    refine_handeye_j4_with_near_touches,
    refresh_6dof_calib_for_pose,
    render_charuco_overlay_jpeg,
    solve_handeye_6dof,
)
from so101.hardware.camera_hub import camera_hub
from so101.hardware.depth_cam import depth_hub
from so101.hardware.runtime import runtime
from so101.repositories import settings_repo, teach_repo

logger = logging.getLogger(__name__)

CALIB_SETTING_KEY = "handeye_calibration_json"
CALIB_BACKUP_SETTING_KEY = "handeye_calibration_backup_json"
POINT_IDS = ("P1", "P2", "P3", "P4", "P0")

_lock = threading.RLock()
# 按账号隔离内存中的标定快照、通电点动指令、ChArUco 预览与 6-DoF 自动采集任务状态
_captured_by_user: dict[str, tuple[bytes, tuple[int, int], float]] = {}
# uid -> (cmd_x_mm, cmd_y_mm, cmd_z_mm, cmd_roll_deg, timestamp)
_last_servo_cmd_by_user: dict[str, tuple[float, float, float, float, float]] = {}
# uid -> (overlay_jpeg_bytes, timestamp)
_charuco_preview_by_user: dict[str, tuple[bytes, float]] = {}
# uid -> auto 6-DoF job dict
_auto6dof_jobs_by_user: dict[str, dict[str, Any]] = {}
# uid -> abort Event
_auto6dof_abort_by_user: dict[str, threading.Event] = {}
# uid -> worker Thread handle（用于检测异常退出，防止状态永久卡死）
_auto6dof_threads_by_user: dict[str, threading.Thread] = {}
# uid -> 最近一次 6-DoF 求解观测上下文（供第 2 步自动触板联合闭环精修残余 J4 零偏）
_last_6dof_ctx_by_user: dict[str, dict[str, Any]] = {}


def _maybe_auto_align_eeprom_before_6dof() -> dict[str, float] | None:
    """若当前连接机械臂的硬件 EEPROM 限位与已存 J2/J3/J4 零位偏差 >= 4.5°，自动对齐以适配任意异构 SO-101 机台。"""
    try:
        from so101.motion.trajectory import get_hardware_joint_limits

        hw_limits = get_hardware_joint_limits()
        if not hw_limits:
            return None
        arm_raw = settings_repo.get("arm_view_calibration")
        arm_obj = json.loads(arm_raw) if arm_raw else {}
        if not isinstance(arm_obj, dict):
            arm_obj = {}
        j_map = arm_obj.get("joints") if isinstance(arm_obj.get("joints"), dict) else {}
        est = kinematics.fk.estimate_joint_offsets_from_eeprom_limits(hw_limits, j_map)
        if not (est.get("available") and est.get("needs_align")):
            return None
        rec = est.get("recommended_offsets") or {}
        for sid in range(1, 6):
            ks = str(sid)
            ent = dict(j_map.get(ks)) if isinstance(j_map.get(ks), dict) else {"sign": 1, "offset_deg": 0.0}
            if ks in rec:
                ent["offset_deg"] = float(rec[ks])
            j_map[ks] = ent
        arm_obj["joints"] = j_map
        if not isinstance(arm_obj.get("gripper"), dict):
            arm_obj["gripper"] = {"closed_tick": 1450, "open_tick": 2850, "closed_deg": -10.0, "open_deg": 100.0}
        arm_obj["updated_at"] = time.strftime("%Y-%m-%d %H:%M:%S")
        settings_repo.set("arm_view_calibration", json.dumps(arm_obj, ensure_ascii=False))
        kinematics.refresh_arm_calib()
        logger.info(
            "6-DoF 启动前已自动按硬件 EEPROM 限位对齐 J2/J3/J4 零位: J2=%+.1f° J3=%+.1f° J4=%+.1f°",
            float(rec.get("2", 0.0)),
            float(rec.get("3", 0.0)),
            float(rec.get("4", 0.0)),
        )
        return {k: float(v) for k, v in rec.items()}
    except Exception:
        logger.warning("6-DoF 启动前自动硬件限位对齐失败，沿用现有姿态校准", exc_info=True)
        return None


def _default_calib() -> dict[str, Any]:
    return {
        "version": "v1_homography",
        "calibrated": False,
        "finalized": False,
        "scan_ticks": None,
        "image_width": 640,
        "image_height": 480,
        "surface_z_mm": None,
        "table_plane": None,
        "physical_table_plane": None,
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
        # 6-DoF ChArUco 标定扩展字段（旧 5 点标定时全部保持默认/None）
        "board_spec": None,
        "camera_matrix": None,
        "dist_coeffs": None,
        "cam_in_ee_tf": None,
        "board_in_base_tf": None,
        "board_plane_base": None,
        "board_center_base_mm": None,
        "depth_z_bias_mm": 0.0,
        "depth_consistency_mae_mm": None,
        "metrics": None,
        "sag_model": default_sag_model(),
        "sag_samples": {"near": None, "far": None},
        "jaw_watchdog": None,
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
                if not isinstance(data.get("sag_model"), dict):
                    data["sag_model"] = default_sag_model()
                if not isinstance(data.get("sag_samples"), dict):
                    data["sag_samples"] = {"near": None, "far": None}
                else:
                    data["sag_samples"] = {
                        "near": data["sag_samples"].get("near"),
                        "far": data["sag_samples"].get("far"),
                    }
                # 兼容历史库数据：旧数据已有 calibrated=True 但无 finalized 字段时视为已完成锁定
                if "finalized" not in parsed and data["calibrated"]:
                    data["finalized"] = True
                data["finalized"] = bool(data["finalized"]) and bool(data["calibrated"])
        except Exception:
            pass
    return data


def _backup_current_calib(calib: dict[str, Any]) -> None:
    """在写入新 6-DoF 标定前自动备份旧版已生效标定（含当前姿态零位快照）；若已有旧版 5 点备份，不因重复跑 6-DoF 将其覆盖。"""
    if isinstance(calib, dict) and calib.get("calibrated"):
        try:
            existing_raw = settings_repo.get(CALIB_BACKUP_SETTING_KEY)
            if existing_raw and calib.get("version") == "v2_6dof":
                existing = json.loads(existing_raw)
                if isinstance(existing, dict) and existing.get("calibrated") and existing.get("version") != "v2_6dof":
                    return
            payload = dict(calib)
            arm_raw = settings_repo.get("arm_view_calibration")
            if arm_raw:
                payload["_arm_view_calib_backup"] = arm_raw
            settings_repo.set(CALIB_BACKUP_SETTING_KEY, json.dumps(payload, ensure_ascii=False))
        except Exception:
            pass


def _has_calib_backup() -> bool:
    raw = settings_repo.get(CALIB_BACKUP_SETTING_KEY)
    if not raw:
        return False
    try:
        parsed = json.loads(raw)
        return isinstance(parsed, dict) and bool(parsed.get("calibrated"))
    except Exception:
        return False


def get_home_pose_ticks(user_id: str | None = None) -> dict[int, int] | None:
    """读取主页已保存的「初始位姿」舵机刻度（作为默认扫描位）；未设置时返回 None。"""
    try:
        home = teach_repo.get_home_action(user_id=user_id)
    except Exception:
        return None
    if not isinstance(home, dict):
        return None
    pos = home.get("positions")
    if not isinstance(pos, dict) or len(pos) < 5:
        return None
    ticks: dict[int, int] = {}
    for k, v in pos.items():
        try:
            ticks[int(k)] = int(v)
        except (TypeError, ValueError):
            continue
    return ticks if len(ticks) >= 5 else None


def sync_scan_pose_from_home(positions: dict[str, int] | dict[int, int]) -> bool:
    """主页保存或更新「初始位姿」后，自动同步为 6-DoF 默认扫描位并刷新实时单应。"""
    ticks: dict[int, int] = {}
    for k, v in (positions or {}).items():
        try:
            ticks[int(k)] = int(v)
        except (TypeError, ValueError):
            continue
    if len(ticks) < 5:
        return False
    with _lock:
        calib = _load_calib()
        if is_6dof_calib(calib):
            calib = refresh_6dof_calib_for_pose(calib, scan_ticks=ticks)
            _save_calib(calib, preserve_updated_at=True)
            return True
        if not calib.get("calibrated"):
            calib["scan_ticks"] = {str(k): int(v) for k, v in ticks.items()}
            _save_calib(calib, preserve_updated_at=True)
            return True
    return False


def rollback_calib() -> dict[str, Any]:
    """一键恢复最近一次自动备份的手眼标定与对应关节姿态零位。"""
    with _lock:
        raw = settings_repo.get(CALIB_BACKUP_SETTING_KEY)
        if not raw:
            raise HTTPException(status_code=404, detail="当前没有可回退的历史标定备份")
        try:
            backup = json.loads(raw)
        except Exception as exc:
            raise HTTPException(status_code=400, detail=f"备份数据损坏: {exc}") from exc
        if not isinstance(backup, dict) or not backup.get("calibrated"):
            raise HTTPException(status_code=400, detail="备份数据无效，无法回退")
        cur = _load_calib()
        arm_bak = backup.pop("_arm_view_calib_backup", None)
        cur_arm_raw = settings_repo.get("arm_view_calibration")
        if isinstance(arm_bak, str) and arm_bak.strip():
            settings_repo.set("arm_view_calibration", arm_bak)
            kinematics.refresh_arm_calib()
        _save_calib(backup, preserve_updated_at=True)
        # 将被替换的当前标定反向存入备份，支持二次切换对比
        if cur.get("calibrated"):
            cur_copy = dict(cur)
            if cur_arm_raw:
                cur_copy["_arm_view_calib_backup"] = cur_arm_raw
            try:
                settings_repo.set(CALIB_BACKUP_SETTING_KEY, json.dumps(cur_copy, ensure_ascii=False))
            except Exception:
                pass
        return _load_calib()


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
                        # 6-DoF 标定下仅 J5 零位平移 Δθ：解析旋转 T_wrist_cam，零精度损失
                        if is_6dof_calib(calib):
                            import numpy as _np

                            rad = math.radians(-j5_delta)
                            c_r, s_r = math.cos(rad), math.sin(rad)
                            rz = _np.array(
                                [
                                    [c_r, -s_r, 0.0, 0.0],
                                    [s_r, c_r, 0.0, 0.0],
                                    [0.0, 0.0, 1.0, 0.0],
                                    [0.0, 0.0, 0.0, 1.0],
                                ],
                                dtype=_np.float64,
                            )
                            t_wc = _np.asarray(calib["cam_in_ee_tf"], dtype=_np.float64).reshape(4, 4)
                            t_wc_new = rz @ t_wc
                            calib["cam_in_ee_tf"] = [[round(float(x), 6) for x in row] for row in t_wc_new.tolist()]
                            raw_st = calib.get("scan_ticks")
                            if isinstance(raw_st, dict) and len(raw_st) >= 5:
                                calib = refresh_6dof_calib_for_pose(
                                    calib, scan_ticks={int(k): int(v) for k, v in raw_st.items()}
                                )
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

    if src.get("version") == "v2_6dof" and isinstance(src.get("camera_matrix"), list) and isinstance(src.get("cam_in_ee_tf"), list):
        calib["version"] = "v2_6dof"
        for k6 in (
            "board_spec",
            "camera_matrix",
            "dist_coeffs",
            "cam_in_ee_tf",
            "board_in_base_tf",
            "board_plane_base",
            "board_center_base_mm",
            "physical_table_plane",
            "depth_z_bias_mm",
            "depth_consistency_mae_mm",
            "metrics",
            "sag_model",
            "sag_samples",
            "jaw_watchdog",
        ):
            if k6 in src:
                calib[k6] = src[k6]

    wants_calibrated = bool(src.get("calibrated", valid_h is not None))
    if wants_calibrated and valid_h is None:
        raise HTTPException(status_code=400, detail="导入的手眼标定缺少有效的单应性矩阵 (homography) 或 P1~P4 对应点")
    calib["calibrated"] = bool(wants_calibrated and valid_h is not None)
    if calib["calibrated"]:
        calib["finalized"] = bool(src.get("finalized", True))
        if calib.get("version") != "v2_6dof":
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


# ==============================================================================
# 6-DoF ChArUco 一键自动标定后台采集与解算任务（按账号隔离）
# ==============================================================================


def get_auto_6dof_status(uid: str) -> dict[str, Any]:
    with _lock:
        job = _auto6dof_jobs_by_user.get(uid)
        prev = _charuco_preview_by_user.get(uid)
        preview_ts = prev[1] if prev is not None else 0.0
        if job is None:
            return {
                "status": "idle",
                "current_idx": 0,
                "total_poses": 0,
                "valid_views": 0,
                "current_label": "",
                "last_corner_count": 0,
                "preview_ts": preview_ts,
                "message": "",
                "error": "",
                "gate_reasons": [],
                "metrics": None,
            }
        # 兜底检测：若后台线程已意外退出但状态仍停在 running/solving，自动释放状态防止界面卡死
        if job.get("status") in ("running", "solving"):
            th = _auto6dof_threads_by_user.get(uid)
            if th is not None and not th.is_alive():
                ev = _auto6dof_abort_by_user.get(uid)
                if ev is not None and ev.is_set():
                    job["status"] = "aborted"
                    job["message"] = "已中止自动标定，原标定未改动"
                else:
                    job["status"] = "failed"
                    job["error"] = job.get("error") or "自动标定后台线程异常退出，请重试"
        out = dict(job)
        out["preview_ts"] = preview_ts
        return out


def abort_auto_6dof_calib(uid: str) -> dict[str, Any]:
    with _lock:
        ev = _auto6dof_abort_by_user.get(uid)
        if ev is not None:
            ev.set()
        job = _auto6dof_jobs_by_user.get(uid)
        th = _auto6dof_threads_by_user.get(uid)
        if isinstance(job, dict) and job.get("status") in ("running", "solving"):
            if th is None or not th.is_alive():
                job["status"] = "aborted"
                job["message"] = "已中止自动标定，原标定未改动"
            else:
                job["message"] = "正在安全停止自动标定..."
    return get_auto_6dof_status(uid)


def _set_job(uid: str, **updates: Any) -> None:
    with _lock:
        job = _auto6dof_jobs_by_user.setdefault(uid, {})
        job.update(updates)


def _wait_servo_settled(abort_ev: threading.Event) -> dict[int, int]:
    """等待舵机完全静止（连续两次读数最大跳动 <= 2 tick），消除运动模糊与回差。"""
    prev = runtime.get_servo_ticks()
    for _ in range(5):
        if abort_ev.is_set():
            break
        time.sleep(0.05)
        curr = runtime.get_servo_ticks()
        if len(curr) >= 5 and len(prev) >= 5:
            diff = max(abs(int(curr[sid]) - int(prev[sid])) for sid in range(1, 6))
            if diff <= 2:
                return curr
        prev = curr
    return runtime.get_servo_ticks() or prev


def start_auto_6dof_calib(uid: str) -> dict[str, Any]:
    """启动按账号隔离的一键 12~14 位姿 ChArUco 自动标定后台线程。"""
    if runtime.teach_mode():
        raise HTTPException(status_code=409, detail="请先关闭「示教模式」（通电锁紧机械臂）再启动一键自动标定")
    init_ticks = runtime.get_servo_ticks()
    if len(init_ticks) < 5:
        raise HTTPException(status_code=409, detail="未读取到完整机械臂位置，请先连接串口")
    dev = (settings_repo.get("camera_device") or "").strip()
    if not dev:
        raise HTTPException(status_code=400, detail="尚未配置腕部相机，请先在「设置 -> 腕部相机」中选择设备")

    poses = generate_charuco_capture_poses(init_ticks)
    if len(poses) < 8:
        raise HTTPException(status_code=400, detail="当前姿态校准下可达采集位姿不足，请先检查第 1 步姿态校准")

    with _lock:
        existing = _auto6dof_jobs_by_user.get(uid)
        if isinstance(existing, dict) and existing.get("status") in ("running", "solving"):
            raise HTTPException(status_code=409, detail="一键自动标定正在进行中，请稍候或先中止")
        abort_ev = threading.Event()
        _auto6dof_abort_by_user[uid] = abort_ev
        _auto6dof_jobs_by_user[uid] = {
            "status": "running",
            "current_idx": 0,
            "total_poses": len(poses),
            "valid_views": 0,
            "current_label": "准备启动",
            "last_corner_count": 0,
            "message": f"即将自动采集 {len(poses)} 个视角，请保持标定板平放不动",
            "error": "",
            "gate_reasons": [],
            "metrics": None,
            "started_at": time.time(),
        }

    def _worker() -> None:
        import numpy as np

        depth_token: str | None = None
        try:
            bus = runtime.bus()
            spec = CharucoBoardSpec()
            try:
                depth_token = depth_hub.acquire_keepalive(dev)
            except Exception:
                depth_token = None
            depth_avail = False
            try:
                depth_avail = bool(depth_hub.status_for_rgb(dev).get("available"))
            except Exception:
                depth_avail = False
            _, cam_w, cam_h, cam_rot = camera_hub.get_camera_params_for_device(dev)

            observations: list[dict[str, Any]] = []
            img_size: tuple[int, int] = (cam_w, cam_h)
            step_ticks = dict(runtime.get_servo_ticks() or init_ticks)

            for idx, p in enumerate(poses):
                if abort_ev.is_set() or runtime.teach_mode():
                    _set_job(uid, status="aborted", message="已中止自动标定，原标定未改动")
                    return
                health = runtime.health_snapshot()
                if health.get("level") == "critical":
                    _set_job(uid, status="aborted", error="检测到硬件安全告警，已自动中止标定")
                    return

                label = str(p["label"])
                _set_job(
                    uid,
                    current_idx=idx + 1,
                    current_label=label,
                    message=f"正在采集视角 {idx + 1}/{len(poses)}（{label}）",
                )
                # 标定采集只依赖停稳后实测的编码器刻度，关闭重力积分微调以彻底消除每到位抽动两下、防底盘晃动
                mr = motion.execute_cartesian_path(
                    bus,
                    step_ticks,
                    [p["ticks"]],
                    timeout_s=4.5,
                    keep_vertical=False,
                    settle_after_s=0.22,
                    max_speed_rad_s=0.80,
                    enable_gravity_trim=False,
                    abort_fn=abort_ev.is_set,
                )
                if mr.aborted or abort_ev.is_set():
                    _set_job(uid, status="aborted", message="已中止自动标定，原标定未改动")
                    return

                settled_ticks = _wait_servo_settled(abort_ev)
                step_ticks = dict(settled_ticks)
                if abort_ev.is_set():
                    _set_job(uid, status="aborted", message="已中止自动标定，原标定未改动")
                    return

                # 抓拍当前静止后的全新 RGB 帧 + 配对深度帧，并在拍后复核编码器无漂移
                after_seq = camera_hub.current_seq(dev)
                try:
                    jpg = camera_hub.capture_fresh_jpeg(device=dev, after_seq=after_seq, timeout_s=2.5)
                except Exception as exc:
                    logger.warning("6-DoF 采集视角 %d 抓图失败: %s", idx + 1, exc)
                    continue
                post_ticks = runtime.get_servo_ticks()
                if len(post_ticks) >= 5 and len(settled_ticks) >= 5:
                    if max(abs(int(post_ticks[sid]) - int(settled_ticks[sid])) for sid in range(1, 6)) > 2:
                        settled_ticks = _wait_servo_settled(abort_ev)
                        step_ticks = dict(settled_ticks)
                        try:
                            jpg = camera_hub.capture_fresh_jpeg(
                                device=dev, after_seq=camera_hub.current_seq(dev), timeout_s=2.0
                            )
                        except Exception:
                            pass

                d_u16 = None
                d_scale = 0.1
                if depth_avail:
                    try:
                        d_frame = depth_hub.capture_for_rgb(
                            dev,
                            width=cam_w,
                            height=cam_h,
                            rotate=cam_rot,
                            min_timestamp=time.monotonic() - 0.05,
                            timeout_s=0.65,
                            temporal_frames=2,
                        )
                        if d_frame is not None:
                            d_u16 = d_frame.depth_u16
                            d_scale = float(d_frame.depth_scale_mm or 0.1)
                    except Exception:
                        pass

                det = detect_charuco_corners(jpg, spec=spec, min_corners=8)
                img_size = (int(det["image_width"]), int(det["image_height"]))
                try:
                    overlay = render_charuco_overlay_jpeg(
                        jpg,
                        det,
                        caption=f"Pose {idx + 1}/{len(poses)}",
                    )
                    with _lock:
                        _charuco_preview_by_user[uid] = (overlay, time.time())
                except Exception:
                    pass

                if det["found"] and len(settled_ticks) >= 5:
                    q_deg_now = [kinematics.joint_tick_to_deg(sid, settled_ticks[sid]) for sid in range(1, 6)]
                    wtf = np.asarray(kinematics.fk_wrist_tf_deg(q_deg_now), dtype=np.float64).reshape(4, 4)
                    wtf[:3, 3] *= 1000.0
                    observations.append(
                        {
                            "corners": det["corners"],
                            "corner_ids": det["corner_ids"],
                            "obj_points": det["obj_points"],
                            "wrist_tf_mm": wtf,
                            "q_deg": q_deg_now,
                            "depth_u16": d_u16,
                            "depth_scale_mm": d_scale,
                        }
                    )
                _set_job(
                    uid,
                    valid_views=len(observations),
                    last_corner_count=int(det["corner_count"]),
                )

            if abort_ev.is_set():
                _set_job(uid, status="aborted", message="已中止自动标定，原标定未改动")
                return

            if len(observations) < 6:
                _set_job(
                    uid,
                    status="failed",
                    error=(
                        f"仅采集到 {len(observations)} 帧有效标定板画面（至少需要 6 帧）。"
                        "请将 A4 ChArUco 标定板平放在机械臂正前方 16~32cm 区域并确保光线均匀后重试"
                    ),
                )
                return

            _set_job(uid, status="solving", current_label="联合优化解算", message="正在执行多算法手眼解算与 2D 重投影精修...")
            sol = solve_handeye_6dof(observations, image_size=img_size, spec=spec, return_views=True)
            solved_kept_views = sol.pop("_kept_views", None)
            _m = sol.get("metrics") or {}
            _twc_t = [round(float(sol["cam_in_ee_tf"][r][3]), 1) for r in range(3)]
            _bp = sol.get("board_plane_base") or [0.0, 0.0, 0.0]
            _btilt = round(math.degrees(math.atan(math.hypot(float(_bp[0]), float(_bp[1])))), 2)
            _dq_map = sol.get("joint_offset_delta_deg") or {"2": 0.0, "3": 0.0, "4": 0.0}
            logger.info(
                "6-DoF 自动标定解算结果: ok=%s seed=%s views=%d/%d intrinsic_rms=%.2fpx reproj=%.2fpx(p95=%.2fpx) "
                "board_std=%.2fmm board_tilt=%.2f° scale=%.4f(sq=%.2fmm) depth_bias=%.2fmm t_wc=%s center=%s dq=%s per_view=%s",
                sol.get("gate_passed"),
                sol.get("seed_method"),
                sol.get("views_used"),
                sol.get("views_total"),
                float(_m.get("intrinsic_rms_px") or 0.0),
                float(_m.get("reproj_mean_px") or 0.0),
                float(_m.get("reproj_p95_px") or 0.0),
                float(_m.get("board_pos_std_mm") or 0.0),
                _btilt,
                float(sol.get("board_scale") or 1.0),
                float(sol.get("effective_square_mm") or 30.0),
                float(sol.get("depth_z_bias_mm") or 0.0),
                _twc_t,
                sol.get("board_center_base_mm"),
                _dq_map,
                _m.get("per_view_reproj_px"),
            )

            # 默认回到主页「初始位姿」作为扫描位；若主页未设置初始位置，则回退居中俯拍位并在完成消息中提示
            home_ticks = get_home_pose_ticks(uid)
            center_pose = min(
                poses,
                key=lambda p: abs(float(p["target"]["y_mm"])) + 1.5 * abs(float(p["target"]["roll_deg"])),
            )
            if home_ticks is not None:
                scan_target = dict(home_ticks)
            else:
                scan_target = dict(center_pose["ticks"])
            try:
                _, mr_back = motion.safe_move_to_preset(
                    bus,
                    step_ticks,
                    scan_target,
                    abort_fn=abort_ev.is_set,
                    enable_gravity_trim=True,
                    settle_after_s=0.14,
                )
                final_scan_ticks = dict(home_ticks) if home_ticks is not None else (
                    dict(mr_back.achieved_ticks) if len(mr_back.achieved_ticks) >= 5 else scan_target
                )
            except Exception:
                final_scan_ticks = scan_target

            if not sol.get("gate_passed"):
                reasons = sol.get("gate_reasons") or ["未通过精度门禁"]
                _set_job(
                    uid,
                    status="failed",
                    gate_reasons=reasons,
                    metrics=sol.get("metrics"),
                    error="标定结果未通过精度门禁，已保留原有标定：" + "；".join(reasons),
                )
                return

            # 在扫描位抓取固定爪 Watchdog 基准模板；标定瞬间直接使用多视角 ChArUco 联合平差平面，避免单帧深度噪声引入侧倾
            jaw_wd = None
            phys_plane = list(sol["board_plane_base"])
            try:
                scan_jpg = camera_hub.capture_fresh_jpeg(
                    device=dev, after_seq=camera_hub.current_seq(dev), timeout_s=2.0
                )
                jaw_wd = capture_jaw_watchdog_template(scan_jpg)
                scan_det = detect_charuco_corners(scan_jpg, spec=spec, min_corners=6)
                scan_overlay = render_charuco_overlay_jpeg(scan_jpg, scan_det, caption="Scan Pose OK")
                with _lock:
                    _charuco_preview_by_user[uid] = (scan_overlay, time.time())
            except Exception:
                pass

            # 自动备份旧标定 + 若 16-DoF 联校收敛出显著 J2/J3/J4 零位修正，自动同步至姿态校准 arm_view_calibration
            with _lock:
                old_cal = _load_calib()
                if old_cal.get("calibrated"):
                    _backup_current_calib(old_cal)

                dq_applied = False
                dq_max = max(abs(float(_dq_map.get(str(s), 0.0) or 0.0)) for s in (2, 3, 4))
                if 0.4 <= dq_max <= 8.0:
                    try:
                        arm_raw = settings_repo.get("arm_view_calibration")
                        arm_obj = json.loads(arm_raw) if arm_raw else {}
                        if not isinstance(arm_obj, dict):
                            arm_obj = {}
                        j_map = arm_obj.get("joints") if isinstance(arm_obj.get("joints"), dict) else {}
                        for sid in range(1, 6):
                            k_s = str(sid)
                            ent = dict(j_map.get(k_s)) if isinstance(j_map.get(k_s), dict) else {"sign": 1, "offset_deg": 0.0}
                            if sid in (2, 3, 4):
                                cur_off = float(ent.get("offset_deg", 0.0) or 0.0)
                                ent["offset_deg"] = round(max(-180.0, min(180.0, cur_off + float(_dq_map.get(k_s, 0.0) or 0.0))), 2)
                            j_map[k_s] = ent
                        arm_obj["joints"] = j_map
                        arm_obj["updated_at"] = time.strftime("%Y-%m-%d %H:%M:%S")
                        settings_repo.set("arm_view_calibration", json.dumps(arm_obj, ensure_ascii=False))
                        kinematics.refresh_arm_calib()
                        dq_applied = True
                        logger.info(
                            "6-DoF 已自动同步关节零位偏置 (arm_view_calibration): ΔJ2=%+.2f° ΔJ3=%+.2f° ΔJ4=%+.2f°",
                            float(_dq_map.get("2", 0.0) or 0.0),
                            float(_dq_map.get("3", 0.0) or 0.0),
                            float(_dq_map.get("4", 0.0) or 0.0),
                        )
                    except Exception:
                        logger.warning("同步关节零位偏置失败，保留原有姿态校准", exc_info=True)

                # 若关节零位修正 >= 1° 或物理桌面/标定板平面变化明显（如重跑 6-DoF 后平面倾角/高度改变），
                # 旧下垂曲线对应旧平面，继续沿用会掩盖新标定误差，必须重置等待第 2 步自动三点重测
                old_phys = old_cal.get("physical_table_plane")
                plane_changed = False
                if isinstance(old_phys, list) and len(old_phys) == 3:
                    try:
                        plane_changed = (
                            abs(float(old_phys[0]) - float(phys_plane[0])) > 0.015
                            or abs(float(old_phys[1]) - float(phys_plane[1])) > 0.015
                            or abs(float(old_phys[2]) - float(phys_plane[2])) > 3.0
                        )
                    except Exception:
                        plane_changed = False
                keep_sag = (
                    (not dq_applied or dq_max < 1.0)
                    and not plane_changed
                    and isinstance(old_cal.get("sag_model"), dict)
                    and bool(old_cal["sag_model"].get("calibrated"))
                )
                carried_sag = old_cal.get("sag_model") if keep_sag else default_sag_model()
                carried_sag_samples = (
                    old_cal.get("sag_samples")
                    if keep_sag and isinstance(old_cal.get("sag_samples"), dict)
                    else {"near": None, "far": None}
                )

                new_cal = _default_calib()
                new_cal["version"] = "v2_6dof"
                new_cal["calibrated"] = True
                new_cal["finalized"] = True
                new_cal["image_width"] = img_size[0]
                new_cal["image_height"] = img_size[1]
                new_cal["board_spec"] = sol["board_spec"]
                new_cal["camera_matrix"] = sol["camera_matrix"]
                new_cal["dist_coeffs"] = sol["dist_coeffs"]
                new_cal["cam_in_ee_tf"] = sol["cam_in_ee_tf"]
                new_cal["board_in_base_tf"] = sol["board_in_base_tf"]
                new_cal["board_plane_base"] = sol["board_plane_base"]
                new_cal["board_center_base_mm"] = sol["board_center_base_mm"]
                new_cal["joint_offset_delta_deg"] = _dq_map
                new_cal["physical_table_plane"] = phys_plane
                new_cal["depth_z_bias_mm"] = sol["depth_z_bias_mm"]
                new_cal["depth_consistency_mae_mm"] = sol["depth_consistency_mae_mm"]
                new_cal["metrics"] = sol["metrics"]
                new_cal["sag_model"] = carried_sag
                new_cal["sag_samples"] = carried_sag_samples
                new_cal["jaw_watchdog"] = jaw_wd
                new_cal["record_roll_deg"] = 0.0
                new_cal["mean_error_mm"] = sol["metrics"]["board_pos_std_mm"]
                new_cal["check_error_mm"] = sol["metrics"]["reproj_mean_px"]

                new_cal = refresh_6dof_calib_for_pose(
                    new_cal,
                    scan_ticks=final_scan_ticks,
                    physical_table_plane=phys_plane,
                )
                _save_calib(new_cal)
                if isinstance(solved_kept_views, list) and len(solved_kept_views) >= 6:
                    _last_6dof_ctx_by_user[uid] = {
                        "views": solved_kept_views,
                        "camera_matrix": sol["camera_matrix"],
                        "dist_coeffs": sol["dist_coeffs"],
                        "t_wc": sol["cam_in_ee_tf"],
                        "t_bb": sol["board_in_base_tf"],
                        "s_board": float(sol.get("board_scale") or 1.0),
                        "spec": spec,
                        "reproj_mean_px": float(_m.get("reproj_mean_px") or 0.0),
                        "board_tilt_deg": float(_btilt),
                        "calib_updated_at": new_cal.get("updated_at"),
                        "ts": time.time(),
                    }

            elapsed_s = round(time.time() - float(_auto6dof_jobs_by_user[uid].get("started_at") or time.time()), 1)
            home_tip = "；主页尚未设置初始位置，建议前往主页记录初始位姿作为默认扫描位" if home_ticks is None else ""
            _set_job(
                uid,
                status="done",
                current_label="已完成",
                metrics=sol["metrics"],
                message=(
                    f"6-DoF 自动标定完成（用时 {elapsed_s}s，重投影 {sol['metrics']['reproj_mean_px']:.2f} px，"
                    f"3D 一致性 {sol['metrics']['board_pos_std_mm']:.2f} mm{home_tip}）"
                ),
            )
        except Exception as exc:
            logger.exception("6-DoF 自动标定失败")
            _set_job(uid, status="failed", error=f"自动标定异常: {exc}")
        finally:
            if depth_token is not None:
                try:
                    depth_hub.release_keepalive(depth_token)
                except Exception:
                    pass

    username = get_current_username()
    t = threading.Thread(
        target=run_in_user_context,
        args=(uid, username, _worker),
        daemon=True,
        name=f"auto-6dof-{uid[:8]}",
    )
    with _lock:
        _auto6dof_threads_by_user[uid] = t
    t.start()
    return get_auto_6dof_status(uid)


def auto_probe_sag_2points() -> dict[str, Any]:
    """全自动三点温和触板消零（约 10 秒）：闭合夹爪依次在近左 / 近右 / 远中慢速垂直下探，消除 X/Y 双向倾角偏置与远伸重力下垂。"""
    from so101.motion.trajectory import read_arm_state

    if runtime.teach_mode():
        raise HTTPException(status_code=409, detail="请先关闭「示教模式」（通电锁紧机械臂）再运行自动触板消零")
    init_ticks = runtime.get_servo_ticks()
    if len(init_ticks) < 5:
        raise HTTPException(status_code=409, detail="未读取到完整机械臂位置，请先连接串口")

    with _lock:
        calib = _load_calib()
    if not is_6dof_calib(calib):
        raise HTTPException(status_code=400, detail="请先完成一键 6-DoF 自动标定")
    phys_plane = calib.get("physical_table_plane") or calib.get("board_plane_base")
    if not isinstance(phys_plane, list) or len(phys_plane) != 3:
        raise HTTPException(status_code=400, detail="缺少物理标定板平面参数，请重跑一键自动标定")

    # 选取机械臂正前方三角形三点（近左 / 近右 / 远中），同步消掉前后与左右倾角偏置
    center = calib.get("board_center_base_mm")
    y_ref = 0.0
    if isinstance(center, list) and len(center) >= 2:
        y_ref = max(-35.0, min(35.0, float(center[1])))

    def _pick_reachable_xy(candidates: list[tuple[float, float]]) -> tuple[float, float, float] | None:
        for cx, cy in candidates:
            zp = eval_table_z(phys_plane, cx, cy, -90.0)
            ok_hi, _ = kinematics.check_spherical_reach(cx, cy, zp + 28.0)
            ok_lo, _ = kinematics.check_spherical_reach(cx, cy, max(kinematics.Z_FLOOR_MM, zp - 30.0))
            if not (ok_hi and ok_lo):
                continue
            sol_hi, _, _ = kinematics.solve_ik_flexible_pitch(cx, cy, zp + 28.0, preferred_pitch_deg=90.0, roll_deg=0.0, seed_ticks=init_ticks)
            sol_lo, _, _ = kinematics.solve_ik_flexible_pitch(cx, cy, max(kinematics.Z_FLOOR_MM, zp - 30.0), preferred_pitch_deg=90.0, roll_deg=0.0, seed_ticks=init_ticks)
            if sol_hi is not None and sol_lo is not None:
                return cx, cy, zp
        return None

    near_left_pick = _pick_reachable_xy([(182.0, y_ref + 55.0), (186.0, y_ref + 45.0), (180.0, y_ref)])
    near_right_pick = _pick_reachable_xy([(182.0, y_ref - 55.0), (186.0, y_ref - 45.0)])
    far_pick = _pick_reachable_xy([(290.0, y_ref), (278.0, y_ref), (266.0, y_ref), (254.0, y_ref)])
    if near_left_pick is None or far_pick is None:
        raise HTTPException(status_code=400, detail="当前桌面高度下自动触板探点超出可达区，请先复核 6-DoF 标定或改用手动触板")

    bus = runtime.bus()
    # 先温和闭合夹爪（全行程约 1450 ticks / 550 ticks/s ≈ 2.8s，给足 4.5s 避免中途超时半开）
    motion.execute_gripper(bus, open_gripper=False, timeout_s=4.5)
    step_ticks = dict(runtime.get_servo_ticks() or init_ticks)
    close_j6 = int(step_ticks.get(6, kinematics.gripper_close_tick()))
    zero_j5 = kinematics.joint_deg_to_tick(5, 0.0)

    def _probe_one(
        slot: str,
        x_p: float,
        y_p: float,
        z_phys: float,
        *,
        hint_touch_z: float | None = None,
    ) -> dict[str, Any]:
        nonlocal step_ticks
        z_transit = min(kinematics.Z_MAX_MM, max(z_phys + 58.0, float(kinematics.fk_ticks(step_ticks)["z_mm"]) + 18.0))
        if hint_touch_z is not None:
            # 后续探点直接以首点实测桌面高度 +22mm 起探、-18mm 兜底，避免远端高空慢爬与过早触底未碰到桌面
            z_start = min(kinematics.Z_MAX_MM, min(z_phys + 26.0, hint_touch_z + 22.0))
            z_floor = max(kinematics.Z_FLOOR_MM, min(z_phys - 38.0, hint_touch_z - 18.0))
        else:
            z_start = min(kinematics.Z_MAX_MM, z_phys + 24.0)
            z_floor = max(kinematics.Z_FLOOR_MM, z_phys - 38.0)

        # 1. 安全高位平移至探点正上方并降到悬停起探位 (+28mm)
        wps: list[dict[int, int]] = []
        seed_t = dict(step_ticks)
        cur_p = kinematics.fk_ticks(step_ticks)
        if float(cur_p["z_mm"]) < z_transit - 8.0:
            sol_up, _, _ = kinematics.solve_ik_flexible_pitch(
                float(cur_p["x_mm"]), float(cur_p["y_mm"]), z_transit, preferred_pitch_deg=90.0, roll_deg=0.0, seed_ticks=seed_t
            )
            if sol_up is not None:
                sol_up[5], sol_up[6] = zero_j5, close_j6
                wps.append(sol_up)
                seed_t = sol_up
        for tz in (z_transit, z_start):
            sol_t, _, _ = kinematics.solve_ik_flexible_pitch(
                x_p, y_p, tz, preferred_pitch_deg=90.0, roll_deg=0.0, seed_ticks=seed_t
            )
            if sol_t is not None:
                sol_t[5], sol_t[6] = zero_j5, close_j6
                wps.append(sol_t)
                seed_t = sol_t
        if wps:
            mr_pre = motion.execute_cartesian_path(
                bus, step_ticks, wps, timeout_s=5.5, keep_vertical=False, settle_after_s=0.12, max_speed_rad_s=0.85, enable_gravity_trim=False
            )
            step_ticks = dict(mr_pre.achieved_ticks)

        # 2. 读取自由悬空态基准静差与 J2/J3/J4 有符号负载（触桌瞬间刚体受阻会使实测 Z 相对指令 Z 骤升）
        present, base_loads = read_arm_state(bus, step_ticks)
        prev_ach_z = float(kinematics.fk_ticks(present)["z_mm"])
        baseline_lag = prev_ach_z - z_start
        min_free_lag = baseline_lag
        base_signed = {sid: int(base_loads.get(sid, 0)) for sid in (2, 3, 4)}
        prev_signed = dict(base_signed)

        # 3. 分段温和垂直下探（近桌 10mm 内自动切 1.5mm 细步），一检测到真实刚体受阻即刻抬离防顶桌
        prev_cmd_z = z_start
        cmd_z = z_start
        touch_z: float | None = None
        stall_streak = 0
        z_est = hint_touch_z if hint_touch_z is not None else z_phys
        step_idx = 0

        while True:
            step_mm = 1.5 if cmd_z <= z_est + 10.0 else 2.5
            if cmd_z - step_mm < z_floor:
                break
            if runtime.teach_mode() or runtime.health_snapshot().get("level") == "critical":
                raise HTTPException(status_code=409, detail="检测到示教模式切换或硬件保护，已安全中止自动触板")
            cmd_z = round(cmd_z - step_mm, 2)
            sol_d, _, _ = kinematics.solve_ik_flexible_pitch(
                x_p, y_p, cmd_z, preferred_pitch_deg=90.0, roll_deg=0.0, seed_ticks=step_ticks
            )
            if sol_d is None:
                break
            sol_d[5], sol_d[6] = zero_j5, close_j6
            mr_d = motion.execute_cartesian_path(
                bus,
                step_ticks,
                [sol_d],
                timeout_s=1.2,
                keep_vertical=False,
                settle_after_s=0.04,
                max_speed_rad_s=0.50,
                enable_gravity_trim=False,
                contact_stop_on_load=True,
            )
            step_ticks = dict(mr_d.achieved_ticks)
            present, cur_loads = read_arm_state(bus, step_ticks)
            ach_z = float(kinematics.fk_ticks(present)["z_mm"])
            step_drop = prev_ach_z - ach_z
            cur_lag = ach_z - cmd_z
            delta_lag = cur_lag - baseline_lag
            # 跟踪自由下探阶段最低静差（兼容远端重力下垂使 cur_lag 随深度负漂），
            # 触桌瞬间必表现为实测 Z 停住、cur_lag 相对自由下探底线正向抬升（lag_rise > 0）
            if cur_lag < min_free_lag:
                min_free_lag = cur_lag
            lag_rise = cur_lag - min_free_lag
            cur_signed = {sid: int(cur_loads.get(sid, 0)) for sid in (2, 3, 4)}
            load_delta_base = max(abs(cur_signed[sid] - base_signed[sid]) for sid in (2, 3, 4))
            load_delta_step = max(abs(cur_signed[sid] - prev_signed[sid]) for sid in (2, 3, 4))

            if step_drop <= step_mm * 0.50:
                stall_streak += 1
            else:
                stall_streak = 0

            # 远端大臂展下单个 1.5mm 微步（仅 ~4 ticks）易受舵机静摩擦死区偶发停顿，
            # 因此要求连续 2 步受阻（stall_streak >= 2 且 lag_rise >= 1.8mm）或单步强阻挡（lag_rise >= 2.6mm），
            # 既彻底滤除远端单步静摩擦误判，又在触桌后 1~2 个微步（~2~3mm 轻触）内立刻抬离防顶桌
            contacted = (
                mr_d.blocked
                or (stall_streak >= 2 and lag_rise >= 1.8)
                or (lag_rise >= 2.6 and step_drop <= step_mm * 0.45)
                or (step_idx >= 1 and load_delta_step >= 75 and lag_rise >= 1.0 and step_drop <= step_mm * 0.50)
            )
            if contacted:
                # 由刚体接触几何反推精确初触指令高度 cmd_z + lag_rise（与 prev_cmd_z 取较高值，彻底消除步进下压偏低）
                est_contact_z = cmd_z + max(0.0, lag_rise)
                touch_z = round(max(prev_cmd_z, min(z_start, est_contact_z)), 2)
                logger.info(
                    "自动触板检测到桌面 [%s]: x=%.1f y=%.1f touch_z=%.2f (phys_z=%.2f base_lag=%.2f lag_rise=%.2f delta_lag=%.2f dload_base=%d dload_step=%d blocked=%s)",
                    slot, x_p, y_p, touch_z, z_phys, baseline_lag, lag_rise, delta_lag, load_delta_base, load_delta_step, mr_d.blocked,
                )
                break
            prev_ach_z = ach_z
            prev_cmd_z = cmd_z
            prev_signed = cur_signed
            step_idx += 1

        # 4. 触板后立即安全抬升离开桌面
        sol_lift, _, _ = kinematics.solve_ik_flexible_pitch(
            x_p, y_p, z_transit, preferred_pitch_deg=90.0, roll_deg=0.0, seed_ticks=step_ticks
        )
        if sol_lift is not None:
            sol_lift[5], sol_lift[6] = zero_j5, close_j6
            mr_up = motion.execute_cartesian_path(
                bus, step_ticks, [sol_lift], timeout_s=3.5, keep_vertical=False, settle_after_s=0.04, max_speed_rad_s=0.90, enable_gravity_trim=False
            )
            step_ticks = dict(mr_up.achieved_ticks)

        if touch_z is None:
            slot_names = {"near_left": "近左", "near_right": "近右", "near": "近端", "far": "远端"}
            raise HTTPException(
                status_code=400,
                detail=f"{slot_names.get(slot, slot)}探点下探至 {z_floor:.1f}mm 仍未检测到桌面轻触，请确认标定板平稳放置且重跑 6-DoF 标定",
            )

        sol_contact, _, _ = kinematics.solve_ik_flexible_pitch(
            x_p, y_p, touch_z, preferred_pitch_deg=90.0, roll_deg=0.0, seed_ticks=step_ticks
        )
        contact_ticks = (
            {sid: int(sol_contact[sid]) for sid in range(1, 6)}
            if sol_contact is not None
            else {sid: int(step_ticks.get(sid, kinematics.POSITION_CENTER)) for sid in range(1, 6)}
        )
        return {
            "slot": slot,
            "x_mm": round(x_p, 2),
            "y_mm": round(y_p, 2),
            "z_mm": touch_z,
            "radius_mm": round(math.hypot(x_p, y_p), 1),
            "pitch_deg": 90.0,
            "mode": "auto_probe",
            "_touch_ticks": contact_ticks,
        }

    probe_samples: list[dict[str, Any]] = []
    near_left_sample = _probe_one("near_left", near_left_pick[0], near_left_pick[1], near_left_pick[2])
    probe_samples.append(near_left_sample)
    hint_z = float(near_left_sample["z_mm"])
    near_right_sample: dict[str, Any] | None = None
    if near_right_pick is not None and abs(near_right_pick[1] - near_left_pick[1]) >= 45.0:
        near_right_sample = _probe_one(
            "near_right", near_right_pick[0], near_right_pick[1], near_right_pick[2], hint_touch_z=hint_z
        )
        probe_samples.append(near_right_sample)
        hint_z = 0.5 * (hint_z + float(near_right_sample["z_mm"]))
    far_sample = _probe_one("far", far_pick[0], far_pick[1], far_pick[2], hint_touch_z=hint_z)
    probe_samples.append(far_sample)

    # 自动返回默认扫描位（优先主页初始位姿）
    home_st = get_home_pose_ticks()
    raw_st = calib.get("scan_ticks")
    scan_target = home_st or (
        {int(k): int(v) for k, v in raw_st.items()} if isinstance(raw_st, dict) and len(raw_st) >= 5 else None
    )
    if scan_target is not None:
        try:
            motion.safe_move_to_preset(bus, step_ticks, scan_target, enable_gravity_trim=True, settle_after_s=0.12)
        except Exception:
            pass

    try:
        sag_model = fit_sag_model_from_touches(probe_samples, physical_table_plane=phys_plane)
    except ValueError as exc:
        raise HTTPException(status_code=400, detail=str(exc)) from exc

    # 闭环 14-DoF 残余 J4 精修：当近端触板偏差 >= 4.0mm 且内存存在本次 6-DoF 视觉观测时，
    # 自动联合 ChArUco 视角与近端触板高度，消除 3D 打印机械硬限位个体 ±2°~4° 公差，免除人工调参。
    uid = get_current_user_id()
    j4_refined_payload: dict[str, Any] | None = None
    near_clean = [s for s in (sag_model.get("samples") or []) if float(s.get("radius_mm") or 999.0) <= 215.0]
    worst_near_abs = max((abs(float(s.get("sag_dz_mm") or 0.0)) for s in near_clean), default=0.0)
    with _lock:
        ctx_6dof = _last_6dof_ctx_by_user.get(uid)
    if (
        worst_near_abs >= 4.0
        and isinstance(ctx_6dof, dict)
        and (time.time() - float(ctx_6dof.get("ts") or 0.0)) <= 3600.0
    ):
        try:
            import numpy as _np

            near_qs: list[list[float]] = []
            for sp in (near_left_sample, near_right_sample):
                if isinstance(sp, dict) and isinstance(sp.get("_touch_ticks"), dict):
                    tk = sp["_touch_ticks"]
                    near_qs.append([kinematics.joint_tick_to_deg(s, tk[s]) for s in range(1, 6)])
            if near_qs:
                ref = refine_handeye_j4_with_near_touches(
                    ctx_6dof["views"],
                    near_qs,
                    ctx_6dof["camera_matrix"],
                    ctx_6dof["dist_coeffs"],
                    ctx_6dof["t_wc"],
                    ctx_6dof["t_bb"],
                    s_board_init=float(ctx_6dof.get("s_board") or 1.0),
                    spec=ctx_6dof.get("spec"),
                )
                dq4 = float(ref.get("dq4_deg") or 0.0)
                if (
                    ref.get("ok")
                    and 0.4 <= abs(dq4) <= 8.0
                    and float(ref.get("reproj_mean_px") or 99.0) <= max(float(ctx_6dof.get("reproj_mean_px") or 1.5) + 0.35, 2.0)
                    and float(_np.linalg.norm(_np.asarray(ref["t_wc"], dtype=_np.float64)[:3, 3])) <= 165.0
                    and float(ref.get("board_tilt_deg") or 99.0) <= max(float(ctx_6dof.get("board_tilt_deg") or 3.0) + 0.5, 4.5)
                ):
                    arm_raw = settings_repo.get("arm_view_calibration")
                    arm_obj = json.loads(arm_raw) if arm_raw else {}
                    if not isinstance(arm_obj, dict):
                        arm_obj = {}
                    j_map = arm_obj.get("joints") if isinstance(arm_obj.get("joints"), dict) else {}
                    cur_j4_ent = dict(j_map.get("4")) if isinstance(j_map.get("4"), dict) else {"sign": 1, "offset_deg": 0.0}
                    old_j4_off = float(cur_j4_ent.get("offset_deg", 0.0) or 0.0)
                    new_j4_off = round(max(-180.0, min(180.0, old_j4_off + dq4)), 2)

                    recomputed_samples: list[dict[str, Any]] = []
                    for sp in probe_samples:
                        tk = sp.get("_touch_ticks")
                        if isinstance(tk, dict) and len(tk) >= 5:
                            q_new = [kinematics.joint_tick_to_deg(s, tk[s]) + (dq4 if s == 4 else 0.0) for s in range(1, 6)]
                            w_m = _np.asarray(kinematics.fk_wrist_tf_deg(q_new), dtype=_np.float64).reshape(4, 4)
                            w_m[:3, 3] *= 1000.0
                            tip_m = _np.asarray(kinematics.get_tcp_tip_tf(), dtype=_np.float64).reshape(4, 4)
                            tip_m[:3, 3] *= 1000.0
                            p_new = (w_m @ tip_m)[:3, 3]
                            sp2 = dict(sp)
                            sp2["x_mm"] = round(float(p_new[0]), 2)
                            sp2["y_mm"] = round(float(p_new[1]), 2)
                            sp2["z_mm"] = round(float(p_new[2]), 2)
                            sp2["radius_mm"] = round(math.hypot(sp2["x_mm"], sp2["y_mm"]), 1)
                            recomputed_samples.append(sp2)
                        else:
                            recomputed_samples.append(dict(sp))

                    sag_new = fit_sag_model_from_touches(recomputed_samples, physical_table_plane=ref["board_plane_base"])
                    near_new = [s for s in (sag_new.get("samples") or []) if float(s.get("radius_mm") or 999.0) <= 215.0]
                    worst_near_new = max((abs(float(s.get("sag_dz_mm") or 0.0)) for s in near_new), default=99.0)
                    old_k_sag = float(sag_model.get("k_sag") or 0.0)
                    new_k_sag = float(sag_new.get("k_sag") or 0.0)
                    ksag_sane = (old_k_sag < 0.02) or (new_k_sag >= -0.08)
                    depth_sane = abs(float(ref.get("depth_z_bias_mm") or 0.0)) <= 5.8
                    if worst_near_new < worst_near_abs - 1.5 and worst_near_new <= 6.5 and ksag_sane and depth_sane:
                        old_reproj_log = float(ctx_6dof.get("reproj_mean_px") or 0.0)
                        old_tilt_log = float(ctx_6dof.get("board_tilt_deg") or 0.0)
                        for sid in range(1, 6):
                            ks = str(sid)
                            ent = dict(j_map.get(ks)) if isinstance(j_map.get(ks), dict) else {"sign": 1, "offset_deg": 0.0}
                            if sid == 4:
                                ent["offset_deg"] = new_j4_off
                            j_map[ks] = ent
                        arm_obj["joints"] = j_map
                        if not isinstance(arm_obj.get("gripper"), dict):
                            arm_obj["gripper"] = {"closed_tick": 1450, "open_tick": 2850, "closed_deg": -10.0, "open_deg": 100.0}
                        arm_obj["updated_at"] = time.strftime("%Y-%m-%d %H:%M:%S")
                        settings_repo.set("arm_view_calibration", json.dumps(arm_obj, ensure_ascii=False))
                        kinematics.refresh_arm_calib()

                        sag_new["j4_closed_loop_deg"] = round(dq4, 2)
                        sag_model = sag_new
                        phys_plane = list(ref["board_plane_base"])
                        near_left_sample = recomputed_samples[0]
                        if near_right_sample is not None and len(recomputed_samples) >= 3:
                            near_right_sample = recomputed_samples[1]
                            far_sample = recomputed_samples[2]
                        elif len(recomputed_samples) >= 2:
                            far_sample = recomputed_samples[1]
                        j4_refined_payload = ref
                        for v in ctx_6dof["views"]:
                            if isinstance(v.get("q_deg"), list) and len(v["q_deg"]) == 5:
                                v["q_deg"] = [
                                    float(v["q_deg"][0]),
                                    float(v["q_deg"][1]),
                                    float(v["q_deg"][2]),
                                    float(v["q_deg"][3]) + dq4,
                                    float(v["q_deg"][4]),
                                ]
                        ctx_6dof["t_wc"] = ref["cam_in_ee_tf"]
                        ctx_6dof["t_bb"] = ref["board_in_base_tf"]
                        ctx_6dof["s_board"] = ref["s_board"]
                        ctx_6dof["reproj_mean_px"] = ref["reproj_mean_px"]
                        ctx_6dof["board_tilt_deg"] = ref["board_tilt_deg"]
                        logger.info(
                            "自动触板闭环 J4 精修生效: ΔJ4=%+.2f° (J4_off=%.2f°) reproj=%.2f->%.2fpx tilt=%.2f->%.2f° near_sag=%.1f->%.1fmm",
                            dq4,
                            new_j4_off,
                            old_reproj_log,
                            float(ref["reproj_mean_px"]),
                            old_tilt_log,
                            float(ref["board_tilt_deg"]),
                            worst_near_abs,
                            worst_near_new,
                        )
                    else:
                        logger.info(
                            "自动触板闭环 J4 精修未采纳(触板验收门禁): ΔJ4=%+.2f° near_sag=%.1f->%.1fmm k_sag=%.4f->%.4f depth_bias=%.2fmm",
                            dq4,
                            worst_near_abs,
                            worst_near_new,
                            old_k_sag,
                            new_k_sag,
                            float(ref.get("depth_z_bias_mm") or 0.0),
                        )
                else:
                    logger.info(
                        "自动触板闭环 J4 精修未采纳(几何门禁): ok=%s ΔJ4=%+.2f° reproj=%.2fpx tilt=%.2f°",
                        ref.get("ok"),
                        dq4,
                        float(ref.get("reproj_mean_px") or 99.0),
                        float(ref.get("board_tilt_deg") or 99.0),
                    )
        except Exception:
            logger.warning("自动触板闭环 J4 精修异常，回退常规下垂拟合", exc_info=True)

    def _strip_internal(sample: dict[str, Any] | None) -> dict[str, Any] | None:
        if not isinstance(sample, dict):
            return None
        return {k: v for k, v in sample.items() if not str(k).startswith("_")}

    near_left_clean = _strip_internal(near_left_sample)
    near_right_clean = _strip_internal(near_right_sample)
    far_clean = _strip_internal(far_sample)

    if sag_model.get("posture_warning"):
        logger.warning("自动触板消零提示: %s", sag_model["posture_warning"])
    with _lock:
        calib = _load_calib()
        if j4_refined_payload is not None:
            calib["cam_in_ee_tf"] = j4_refined_payload["cam_in_ee_tf"]
            calib["board_in_base_tf"] = j4_refined_payload["board_in_base_tf"]
            calib["board_plane_base"] = j4_refined_payload["board_plane_base"]
            calib["physical_table_plane"] = list(j4_refined_payload["board_plane_base"])
            calib["board_center_base_mm"] = j4_refined_payload["board_center_base_mm"]
            calib["depth_z_bias_mm"] = j4_refined_payload["depth_z_bias_mm"]
            if isinstance(calib.get("metrics"), dict):
                calib["metrics"]["reproj_mean_px"] = j4_refined_payload["reproj_mean_px"]
                calib["metrics"]["reproj_rmse_px"] = j4_refined_payload["reproj_rmse_px"]
                calib["metrics"]["reproj_p95_px"] = j4_refined_payload["reproj_p95_px"]
                calib["metrics"]["board_scale"] = j4_refined_payload["s_board"]
                if j4_refined_payload.get("effective_square_mm") is not None:
                    calib["metrics"]["effective_square_mm"] = j4_refined_payload["effective_square_mm"]
            calib["check_error_mm"] = j4_refined_payload["reproj_mean_px"]
        calib["sag_samples"] = {
            "near": near_left_clean,
            "near_right": near_right_clean,
            "far": far_clean,
        }
        calib["sag_model"] = sag_model
        eff_plane, surf_z = combine_physical_plane_with_sag(phys_plane, sag_model)
        calib["table_plane"] = eff_plane
        calib["surface_z_mm"] = surf_z
        st_saved = calib.get("scan_ticks")
        if isinstance(st_saved, dict) and len(st_saved) >= 5:
            calib = refresh_6dof_calib_for_pose(
                calib,
                scan_ticks={int(k): int(v) for k, v in st_saved.items()},
                physical_table_plane=phys_plane,
            )
        _save_calib(calib)

    return {
        "ok": True,
        "sag_model": sag_model,
        "samples": {"near": near_left_clean, "near_right": near_right_clean, "far": far_clean},
        "calibration": calib,
        "robot": _live_robot_info(),
    }


