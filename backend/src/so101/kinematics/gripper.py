"""末端（夹爪行程 + TCP 指尖偏置）标定持久化、缓存与映射。"""
from __future__ import annotations

import json
import math
import threading
import time
from typing import Any

import numpy as np

from so101.core.auth import get_current_user_id
from so101.domain.servo import (
    GRIPPER_CLOSE,
    GRIPPER_HOLD_MAX,
    GRIPPER_HOLD_MIN,
    GRIPPER_OPEN,
    POSITION_MAX,
    POSITION_MIN,
)
from so101.kinematics.transforms import _FIXED_TIP_RPY, _FIXED_TIP_XYZ, transform
from so101.repositories import settings_repo

END_EFFECTOR_CALIB_KEY = "end_effector_calibration_json"
TCP_SLOTS = ("T1", "T2", "T3", "T4")

DEFAULT_TIP_X_MM = round(_FIXED_TIP_XYZ[0] * 1000.0, 2)
DEFAULT_TIP_Y_MM = round(_FIXED_TIP_XYZ[1] * 1000.0, 2)
DEFAULT_TIP_Z_MM = round(_FIXED_TIP_XYZ[2] * 1000.0, 2)

# 细物体灰区双因子判定参数：
# 1. 靠近空闭端（gap in [12, 24) ticks）须达到标准堵转负载 >= 140 才判持物，严防空闭漂移误报；
# 2. 远离空闭端（gap >= 24 ticks，约 2.1°）允许轻接触负载 >= 120 判持物，兼容细笔/吸管等极细轻物。
GRIPPER_HOLD_LOAD_THRESHOLD = 140
GRIPPER_THIN_OBJECT_MIN_DELTA_TICKS = 12
GRIPPER_LIGHT_CONTACT_LOAD = 120
GRIPPER_LIGHT_CONTACT_MIN_DELTA_TICKS = 24


def default_hold_min_margin(span_ticks: int) -> int:
    """基于夹爪总行程计算默认持物下限裕量（配合收紧后的闭爪收敛容差，约 30~40 ticks）。"""
    return max(30, min(40, int(max(1, int(span_ticks)) * 0.025)))

_lock = threading.Lock()
_cache: dict[str, dict[str, Any]] = {}
_tip_tf_cache: dict[str, list[list[float]]] = {}


def default_end_effector_calib() -> dict[str, Any]:
    return {
        "calibrated": False,
        "finalized": False,
        "gripper_calibrated": False,
        "tcp_calibrated": False,
        "open_tick": int(GRIPPER_OPEN),
        "close_tick": int(GRIPPER_CLOSE),
        "hold_min_tick": int(GRIPPER_HOLD_MIN),
        "hold_max_tick": int(GRIPPER_HOLD_MAX),
        "relief_ticks": 40,
        "tip_x_mm": DEFAULT_TIP_X_MM,
        "tip_y_mm": DEFAULT_TIP_Y_MM,
        "tip_z_mm": DEFAULT_TIP_Z_MM,
        "tcp_samples": {slot: None for slot in TCP_SLOTS},
        "tcp_fit_error_mm": None,
        "updated_at": None,
    }


def _sanitize_calib(raw_dict: dict[str, Any] | None) -> dict[str, Any]:
    data = default_end_effector_calib()
    if not isinstance(raw_dict, dict):
        return data

    def _int_clamped(key: str, default: int, lo: int = POSITION_MIN, hi: int = POSITION_MAX) -> int:
        try:
            val = int(round(float(raw_dict.get(key, default))))
            return max(lo, min(hi, val))
        except Exception:
            return default

    def _float_clamped(key: str, default: float, lo: float, hi: float) -> float:
        try:
            val = float(raw_dict.get(key, default))
            if not math.isfinite(val):
                return default
            return round(max(lo, min(hi, val)), 2)
        except Exception:
            return default

    open_tick = _int_clamped("open_tick", int(GRIPPER_OPEN))
    close_tick = _int_clamped("close_tick", int(GRIPPER_CLOSE))
    if abs(open_tick - close_tick) < 50:
        open_tick = int(GRIPPER_OPEN)
        close_tick = int(GRIPPER_CLOSE)

    lo_t, hi_t = (close_tick, open_tick) if close_tick <= open_tick else (open_tick, close_tick)
    span_t = max(1, hi_t - lo_t)
    # 配合闭爪收敛容差收紧（<=8 ticks），默认下限取 2.5%（30~40 ticks），既避开空闭噪声又能识别细笔/薄工具
    default_hmin = min(hi_t - 20, lo_t + default_hold_min_margin(span_t))
    default_hmax = max(lo_t + 20, hi_t - max(220, int(span_t * 0.28)))
    hold_min = _int_clamped("hold_min_tick", default_hmin, lo_t, hi_t)
    hold_max = _int_clamped("hold_max_tick", default_hmax, lo_t, hi_t)
    if hold_min > hold_max:
        hold_min, hold_max = hold_max, hold_min

    data["open_tick"] = open_tick
    data["close_tick"] = close_tick
    data["hold_min_tick"] = hold_min
    data["hold_max_tick"] = hold_max
    data["relief_ticks"] = _int_clamped("relief_ticks", 40, 0, 60)
    data["tip_x_mm"] = _float_clamped("tip_x_mm", DEFAULT_TIP_X_MM, -80.0, 80.0)
    data["tip_y_mm"] = _float_clamped("tip_y_mm", DEFAULT_TIP_Y_MM, -80.0, 80.0)
    data["tip_z_mm"] = _float_clamped("tip_z_mm", DEFAULT_TIP_Z_MM, -200.0, -20.0)
    data["gripper_calibrated"] = bool(raw_dict.get("gripper_calibrated", False))
    data["tcp_calibrated"] = bool(raw_dict.get("tcp_calibrated", False))
    data["calibrated"] = bool(
        raw_dict.get("calibrated", data["gripper_calibrated"] or data["tcp_calibrated"])
    )
    if "finalized" in raw_dict:
        data["finalized"] = bool(raw_dict["finalized"]) and data["calibrated"]
    else:
        # 兼容历史持久化或旧版导出文件：双项标定均完成且无显式未完成标记时视为已锁定
        data["finalized"] = bool(data["calibrated"] and data["gripper_calibrated"] and data["tcp_calibrated"])

    samples_in = raw_dict.get("tcp_samples")
    samples_out: dict[str, Any] = {slot: None for slot in TCP_SLOTS}
    if isinstance(samples_in, dict):
        for slot in TCP_SLOTS:
            item = samples_in.get(slot)
            if isinstance(item, dict) and isinstance(item.get("ticks"), dict):
                clean_ticks: dict[str, int] = {}
                for sid_k, t_val in item["ticks"].items():
                    try:
                        sid_i = int(sid_k)
                        if 1 <= sid_i <= 6:
                            clean_ticks[str(sid_i)] = max(POSITION_MIN, min(POSITION_MAX, int(round(float(t_val)))))
                    except Exception:
                        continue
                if len(clean_ticks) >= 5:
                    clean_item: dict[str, Any] = {"ticks": clean_ticks}
                    for fk in ("pitch_deg", "roll_deg", "x_mm", "y_mm", "z_mm", "error_mm"):
                        try:
                            fv = float(item[fk])
                            if math.isfinite(fv):
                                clean_item[fk] = round(fv, 2)
                        except Exception:
                            pass
                    samples_out[slot] = clean_item
    data["tcp_samples"] = samples_out

    err_val = raw_dict.get("tcp_fit_error_mm")
    if isinstance(err_val, (int, float)) and math.isfinite(err_val):
        data["tcp_fit_error_mm"] = round(float(err_val), 2)
    else:
        data["tcp_fit_error_mm"] = None

    upd = raw_dict.get("updated_at")
    data["updated_at"] = str(upd) if upd else None
    return data


def _load_from_repo() -> dict[str, Any]:
    try:
        raw = settings_repo.get(END_EFFECTOR_CALIB_KEY)
    except Exception:
        return default_end_effector_calib()
    if not raw:
        return default_end_effector_calib()
    try:
        parsed = json.loads(raw)
    except Exception:
        return default_end_effector_calib()
    return _sanitize_calib(parsed)


def _build_tip_tf(calib: dict[str, Any]) -> list[list[float]]:
    xyz_m = (
        float(calib["tip_x_mm"]) / 1000.0,
        float(calib["tip_y_mm"]) / 1000.0,
        float(calib["tip_z_mm"]) / 1000.0,
    )
    return transform(xyz_m, _FIXED_TIP_RPY)


def _ensure_user_cache_locked(uid: str) -> tuple[dict[str, Any], list[list[float]]]:
    cached = _cache.get(uid)
    tip_tf = _tip_tf_cache.get(uid)
    if cached is None or tip_tf is None:
        cached = _load_from_repo()
        tip_tf = _build_tip_tf(cached)
        _cache[uid] = cached
        _tip_tf_cache[uid] = tip_tf
    return cached, tip_tf


def get_end_effector_calib() -> dict[str, Any]:
    uid = get_current_user_id()
    with _lock:
        cached, _ = _ensure_user_cache_locked(uid)
        return json.loads(json.dumps(cached))


def refresh_end_effector_calib() -> dict[str, Any]:
    uid = get_current_user_id()
    fresh = _load_from_repo()
    tf = _build_tip_tf(fresh)
    with _lock:
        _cache[uid] = fresh
        _tip_tf_cache[uid] = tf
    return json.loads(json.dumps(fresh))


def save_end_effector_calib(data: dict[str, Any]) -> dict[str, Any]:
    uid = get_current_user_id()
    clean = _sanitize_calib(data)
    clean["updated_at"] = time.strftime("%Y-%m-%d %H:%M:%S")
    settings_repo.set(END_EFFECTOR_CALIB_KEY, json.dumps(clean, ensure_ascii=False))
    tf = _build_tip_tf(clean)
    with _lock:
        _cache[uid] = clean
        _tip_tf_cache[uid] = tf
    return json.loads(json.dumps(clean))


def reset_end_effector_calib() -> dict[str, Any]:
    uid = get_current_user_id()
    clean = default_end_effector_calib()
    settings_repo.delete(END_EFFECTOR_CALIB_KEY)
    tf = _build_tip_tf(clean)
    with _lock:
        _cache[uid] = clean
        _tip_tf_cache[uid] = tf
    return json.loads(json.dumps(clean))


def evict_user_cache(user_id: str) -> None:
    """清理指定账号在内存中的末端标定与指尖变换缓存。"""
    with _lock:
        _cache.pop(user_id, None)
        _tip_tf_cache.pop(user_id, None)


def get_tcp_tip_tf() -> list[list[float]]:
    """返回当前账号生效的末端指尖 4x4 静态变换（带按账号隔离的线程安全缓存）。"""
    uid = get_current_user_id()
    with _lock:
        _, tip_tf = _ensure_user_cache_locked(uid)
        return tip_tf


def gripper_open_tick() -> int:
    uid = get_current_user_id()
    with _lock:
        cached, _ = _ensure_user_cache_locked(uid)
        return int(cached["open_tick"])


def gripper_close_tick() -> int:
    uid = get_current_user_id()
    with _lock:
        cached, _ = _ensure_user_cache_locked(uid)
        return int(cached["close_tick"])


def gripper_hold_range() -> tuple[int, int]:
    uid = get_current_user_id()
    with _lock:
        cached, _ = _ensure_user_cache_locked(uid)
        return int(cached["hold_min_tick"]), int(cached["hold_max_tick"])


def gripper_relief_ticks() -> int:
    uid = get_current_user_id()
    with _lock:
        cached, _ = _ensure_user_cache_locked(uid)
        return int(cached["relief_ticks"])


# SO-101 标称夹爪行程（约 1475 ticks，即 3065 - 1590），用于 70%~130% 校准行程体检
NOMINAL_GRIPPER_SPAN_TICKS = 1475
STROKE_MIN_RATIO = 0.70
STROKE_MAX_RATIO = 1.30


def check_gripper_stroke_health(open_tick: int, close_tick: int) -> dict[str, Any]:
    """校准行程体检：检查张闭行程是否在标称行程 70%~130% 内，提前发现扫程不全或齿轮打滑。"""
    span = abs(int(open_tick) - int(close_tick))
    ratio = span / float(NOMINAL_GRIPPER_SPAN_TICKS)
    ratio_pct = round(ratio * 100.0, 1)
    if ratio < 0.35 or ratio > 1.80:
        return {
            "ok": False,
            "level": "error",
            "span_ticks": span,
            "nominal_ticks": NOMINAL_GRIPPER_SPAN_TICKS,
            "ratio_pct": ratio_pct,
            "warning": f"夹爪行程严重异常（{span} ticks，占标称 {ratio_pct}%），疑似未扫全或舵机齿轮打滑，请重新标定",
        }
    if ratio < STROKE_MIN_RATIO:
        return {
            "ok": False,
            "level": "warn",
            "span_ticks": span,
            "nominal_ticks": NOMINAL_GRIPPER_SPAN_TICKS,
            "ratio_pct": ratio_pct,
            "warning": f"夹爪行程偏小（{span} ticks，仅占标称 {ratio_pct}% < 70%），请确认张开/空闭到位或排查齿轮打滑",
        }
    if ratio > STROKE_MAX_RATIO:
        return {
            "ok": False,
            "level": "warn",
            "span_ticks": span,
            "nominal_ticks": NOMINAL_GRIPPER_SPAN_TICKS,
            "ratio_pct": ratio_pct,
            "warning": f"夹爪行程偏大（{span} ticks，占标称 {ratio_pct}% > 130%），请确认舵机中位与限位正常",
        }
    return {
        "ok": True,
        "level": "ok",
        "span_ticks": span,
        "nominal_ticks": NOMINAL_GRIPPER_SPAN_TICKS,
        "ratio_pct": ratio_pct,
        "warning": "",
    }


def gripper_contact_load_threshold(
    tick: int | float,
    *,
    effective_close_tick: int | float | None = None,
) -> int | None:
    """返回指定夹爪刻度确认有效持物所需的最小负载阈值。

    - 返回 0：刻度已落入标定位置持物区，单凭位置即可确认持物；
    - 返回 120：刻度远离空闭端点（>= 24 ticks）但未到位置持物区，适用于细笔/细杆等轻接触物体；
    - 返回 140：刻度接近空闭端点（12..23 ticks），要求较高负载防止空闭误报；
    - 返回 None：处于空闭或过张区间，不能确认持物。
    """
    hmin, hmax = gripper_hold_range()
    close_t = float(gripper_close_tick())
    open_t = float(gripper_open_tick())
    if effective_close_tick is not None:
        eff_close = float(effective_close_tick)
    else:
        eff_close = close_t
        try:
            from so101.motion.trajectory import get_hardware_joint_limits
            hw6 = get_hardware_joint_limits().get(6)
            if hw6 is not None and (hw6[1] - hw6[0]) >= 200:
                if open_t >= close_t:
                    eff_close = max(close_t, float(hw6[0]))
                else:
                    eff_close = min(close_t, float(hw6[1]))
        except Exception:
            pass

    t = float(tick)
    opens_up = open_t >= close_t
    gap = (t - eff_close) if opens_up else (eff_close - t)
    if (opens_up and t > float(hmax)) or (not opens_up and t < float(hmin)):
        return None
    if gap < float(GRIPPER_THIN_OBJECT_MIN_DELTA_TICKS):
        return None
    if opens_up:
        eff_hmin = max(float(hmin), eff_close + float(GRIPPER_THIN_OBJECT_MIN_DELTA_TICKS + 12))
        if t >= eff_hmin:
            return 0
    else:
        eff_hmax = min(float(hmax), eff_close - float(GRIPPER_THIN_OBJECT_MIN_DELTA_TICKS + 12))
        if t <= eff_hmax:
            return 0
    if gap >= float(GRIPPER_LIGHT_CONTACT_MIN_DELTA_TICKS):
        return GRIPPER_LIGHT_CONTACT_LOAD
    return GRIPPER_HOLD_LOAD_THRESHOLD


def is_gripper_holding(
    tick: int | float,
    *,
    load: int | float | None = None,
    effective_close_tick: int | float | None = None,
) -> bool:
    """判断给定夹爪刻度（及可选舵机负载）是否处于有效持物状态，兼容细轻物体与跨臂真实 EEPROM 限位。"""
    req_load = gripper_contact_load_threshold(tick, effective_close_tick=effective_close_tick)
    if req_load is None:
        return False
    if req_load == 0:
        return True
    if load is None:
        return False
    return float(load) >= float(req_load)


def gripper_tick_to_pct(tick: int | float) -> float:
    close_t = float(gripper_close_tick())
    open_t = float(gripper_open_tick())
    span = open_t - close_t
    if abs(span) < 1e-6:
        return 0.0
    pct = (float(tick) - close_t) / span * 100.0
    return round(max(0.0, min(100.0, pct)), 1)


def gripper_pct_to_tick(pct: float) -> int:
    p = max(0.0, min(100.0, float(pct)))
    close_t = gripper_close_tick()
    open_t = gripper_open_tick()
    val = int(round(close_t + (open_t - close_t) * (p / 100.0)))
    return max(POSITION_MIN, min(POSITION_MAX, val))


def solve_tcp_pivot_detailed(
    wrist_tfs: list[list[list[float]]],
    prior_tip_mm: tuple[float, float, float] = (DEFAULT_TIP_X_MM, DEFAULT_TIP_Y_MM, DEFAULT_TIP_Z_MM),
) -> tuple[tuple[float, float, float], tuple[float, float, float], float, list[float]]:
    """多姿态定点（Pivot）反算末端 TCP 偏置，同时返回每组样本残差（mm）。"""
    if len(wrist_tfs) < 3:
        raise ValueError("至少需要录入 3 组不同姿态才能解算 TCP 偏置")

    rows: list[list[float]] = []
    rhs: list[float] = []
    rot_list: list[np.ndarray] = []
    pos_list: list[np.ndarray] = []

    for T in wrist_tfs:
        mat = np.asarray(T, dtype=np.float64)
        R = mat[:3, :3]
        p_mm = mat[:3, 3] * 1000.0
        rot_list.append(R)
        pos_list.append(p_mm)
        for r in range(3):
            row = [R[r, 0], R[r, 1], R[r, 2], -1.0 if r == 0 else 0.0, -1.0 if r == 1 else 0.0, -1.0 if r == 2 else 0.0]
            rows.append(row)
            rhs.append(-float(p_mm[r]))

    A = np.asarray(rows, dtype=np.float64)
    b = np.asarray(rhs, dtype=np.float64)

    # 先验微弱正则 (weight = 0.08)，保持弱可观方向稳定且几乎不影响强可观方向
    w_prior = 0.08
    prior_rows = np.array([
        [w_prior, 0.0, 0.0, 0.0, 0.0, 0.0],
        [0.0, w_prior, 0.0, 0.0, 0.0, 0.0],
        [0.0, 0.0, w_prior, 0.0, 0.0, 0.0],
    ], dtype=np.float64)
    prior_rhs = np.array([
        w_prior * prior_tip_mm[0],
        w_prior * prior_tip_mm[1],
        w_prior * prior_tip_mm[2],
    ], dtype=np.float64)

    A_aug = np.vstack([A, prior_rows])
    b_aug = np.concatenate([b, prior_rhs])
    sol, _, _, _ = np.linalg.lstsq(A_aug, b_aug, rcond=None)
    tip_mm = sol[:3]
    pivot_mm = sol[3:6]

    errs = [round(float(np.linalg.norm(R @ tip_mm + p_mm - pivot_mm)), 2) for R, p_mm in zip(rot_list, pos_list)]
    mean_err = round(sum(errs) / len(errs), 2)
    return (
        (round(float(tip_mm[0]), 2), round(float(tip_mm[1]), 2), round(float(tip_mm[2]), 2)),
        (round(float(pivot_mm[0]), 1), round(float(pivot_mm[1]), 1), round(float(pivot_mm[2]), 1)),
        mean_err,
        errs,
    )


def solve_tcp_pivot(
    wrist_tfs: list[list[list[float]]],
    prior_tip_mm: tuple[float, float, float] = (DEFAULT_TIP_X_MM, DEFAULT_TIP_Y_MM, DEFAULT_TIP_Z_MM),
) -> tuple[tuple[float, float, float], tuple[float, float, float], float]:
    """多姿态定点（Pivot）反算末端 TCP 偏置: R_i * t_tip - P_world = -p_i。

    返回 (tip_xyz_mm, pivot_world_mm, mean_residual_mm)。
    带微弱先验正则，避免用户仅旋转单轴（如只转 J5）时轴向长度自由度病态发散。
    """
    tip_mm, pivot_mm, mean_err, _ = solve_tcp_pivot_detailed(wrist_tfs, prior_tip_mm=prior_tip_mm)
    return tip_mm, pivot_mm, mean_err
