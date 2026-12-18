"""末端执行器（夹爪行程 + TCP 指尖偏置）标定子路由。"""
from __future__ import annotations

import math
import time
from typing import Any

from fastapi import APIRouter, Body, HTTPException
from pydantic import BaseModel, Field

from so101 import kinematics, motion
from so101.hardware.runtime import runtime
from so101.services.calibration_service import (
    _finite_float_or_none,
    _live_ee_robot_info,
    _lock,
    _require_ee_unlocked,
)

ee_router = APIRouter(tags=["calibration"])


def _sync_j6_eeprom_limits_if_needed(open_tick: int, close_tick: int) -> tuple[int, int] | None:
    """将实测夹爪行程同步写入 J6 舵机 EEPROM 限位，确保换任意陌生机械臂均可完整闭死/张开且不顶死堵转。"""
    span = abs(int(open_tick) - int(close_tick))
    if span < 100:
        return None
    try:
        bus = runtime.bus()
    except HTTPException:
        return None
    if not hasattr(bus, "write_angle_limits"):
        return None
    lo_phys = min(int(open_tick), int(close_tick))
    hi_phys = max(int(open_tick), int(close_tick))
    lo_ee = max(0, lo_phys - 20)
    hi_ee = min(4095, hi_phys + 20)
    from so101.motion.trajectory import get_hardware_joint_limits, update_hardware_joint_limit

    hw = get_hardware_joint_limits().get(6)
    if hw is None:
        try:
            hw = bus.read_angle_limits([6]).get(6)
        except Exception:
            hw = None
    need_write = (
        hw is None
        or hw[0] > lo_phys
        or hw[1] < hi_phys
        or abs(hw[0] - lo_ee) > 40
        or abs(hw[1] - hi_ee) > 40
    )
    if not need_write:
        return None
    try:
        written = bus.write_angle_limits(6, lo_ee, hi_ee)
        update_hardware_joint_limit(6, written[0], written[1])
        if not runtime.teach_mode():
            if hasattr(bus, "lock_in_place"):
                bus.lock_in_place(6, ignore_status=True)
            else:
                bus.set_torque(6, True, ignore_status=True)
        return written
    except Exception:
        return None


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


@ee_router.get("/end-effector/state")
def get_end_effector_state() -> dict[str, Any]:
    return {
        "ok": True,
        "calibration": kinematics.get_end_effector_calib(),
        "defaults": kinematics.default_end_effector_calib(),
        "robot": _live_ee_robot_info(),
    }


@ee_router.post("/end-effector/record-gripper")
def record_end_effector_gripper(req: EndEffectorRecordGripperRequest) -> dict[str, Any]:
    ticks = runtime.get_servo_ticks()
    g_tick = ticks.get(6)
    if g_tick is None:
        raise HTTPException(status_code=409, detail="未读取到 6 号夹爪舵机位置，请先连接串口")

    recorded_val = int(g_tick)
    margin_note = ""

    with _lock:
        calib = kinematics.get_end_effector_calib()
        _require_ee_unlocked(calib)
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
        if req.kind in ("open", "close") and stroke_health.get("level") != "error":
            _sync_j6_eeprom_limits_if_needed(int(saved["open_tick"]), int(saved["close_tick"]))

    return {
        "ok": True,
        "recorded_tick": recorded_val,
        "raw_tick": int(g_tick),
        "margin_note": margin_note,
        "stroke_health": stroke_health,
        "calibration": saved,
        "robot": _live_ee_robot_info(),
    }


@ee_router.post("/end-effector/save")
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
        if gripper_touched:
            _sync_j6_eeprom_limits_if_needed(int(saved["open_tick"]), int(saved["close_tick"]))
    return {"ok": True, "stroke_health": stroke_health, "calibration": saved, "robot": _live_ee_robot_info()}


@ee_router.post("/end-effector/test-gripper")
def test_end_effector_gripper(req: EndEffectorTestGripperRequest) -> dict[str, Any]:
    bus = runtime.bus()
    calib = kinematics.get_end_effector_calib()
    if calib.get("gripper_calibrated"):
        _sync_j6_eeprom_limits_if_needed(int(calib["open_tick"]), int(calib["close_tick"]))
    # 示教模式下也允许单独测试夹爪开合：仅对 J6 就地上力矩测试，不惊动已卸力的 J1~J5
    if runtime.teach_mode():
        try:
            if hasattr(bus, "lock_in_place"):
                bus.lock_in_place(6, ignore_status=True)
            else:
                bus.set_torque(6, True, ignore_status=True)
        except Exception:
            pass
    res = motion.execute_gripper(bus, open_gripper=req.open)
    return {"ok": True, "result": res, "robot": _live_ee_robot_info()}


@ee_router.post("/end-effector/tcp/record")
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


@ee_router.post("/end-effector/tcp/solve")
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


@ee_router.post("/end-effector/tcp/clear-samples")
def clear_end_effector_tcp_samples() -> dict[str, Any]:
    with _lock:
        calib = kinematics.get_end_effector_calib()
        _require_ee_unlocked(calib)
        calib["tcp_samples"] = {slot: None for slot in kinematics.TCP_SLOTS}
        calib["tcp_fit_error_mm"] = None
        saved = kinematics.save_end_effector_calib(calib)
    return {"ok": True, "calibration": saved}


@ee_router.post("/end-effector/finalize")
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
        if saved.get("gripper_calibrated"):
            _sync_j6_eeprom_limits_if_needed(int(saved["open_tick"]), int(saved["close_tick"]))
    return {"ok": True, "warning": warning, "calibration": saved, "robot": _live_ee_robot_info()}


@ee_router.post("/end-effector/reset")
def reset_end_effector() -> dict[str, Any]:
    with _lock:
        saved = kinematics.reset_end_effector_calib()
    return {"ok": True, "calibration": saved, "robot": _live_ee_robot_info()}


@ee_router.get("/end-effector/export")
def export_end_effector_calibration() -> dict[str, Any]:
    with _lock:
        calib = kinematics.get_end_effector_calib()
    return {
        "ok": True,
        "schema": "so101.end_effector_calibration.v1",
        "exported_at": time.strftime("%Y-%m-%d %H:%M:%S"),
        "calibration": calib,
    }


@ee_router.post("/end-effector/import")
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
