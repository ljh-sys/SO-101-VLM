"""垂直腕部回归 t4 = a*t2 + b*t3 + c（兼容任意装机偏置）。"""
from __future__ import annotations

import threading

from so101.domain.servo import JOINT_LIMITS_DEG, POSITION_MAX, POSITION_MIN
from so101.kinematics.fk import joint_deg_to_tick, joint_tick_to_deg

_A = -1.0
_B = -1.0
_C = 7190.0
_LOADED = False
_lock = threading.Lock()


def refresh_vertical_calib() -> tuple[float, float, float, bool]:
    global _A, _B, _C, _LOADED
    try:
        from so101.repositories import vertical_repo
        info = vertical_repo.get_calib()
    except Exception:
        with _lock:
            return _A, _B, _C, False
    with _lock:
        _A = info["a"]
        _B = info["b"]
        _C = info["c"]
        _LOADED = True
        return _A, _B, _C, info["calibrated"]


def compute_vertical_wrist_tick(t2: int, t3: int) -> int:
    """计算保持夹爪竖直的 J4 刻度（按当前机械臂标定的 J4 限位裁剪，不写死单机 950~3300）。"""
    if not _LOADED:
        refresh_vertical_calib()
    t4 = int(round(_A * t2 + _B * t3 + _C))
    lo_deg, hi_deg = JOINT_LIMITS_DEG[3]
    t_a = joint_deg_to_tick(4, lo_deg)
    t_b = joint_deg_to_tick(4, hi_deg)
    j_lo, j_hi = (t_a, t_b) if t_a <= t_b else (t_b, t_a)
    j_lo = max(POSITION_MIN, j_lo)
    j_hi = min(POSITION_MAX, j_hi)
    return max(j_lo, min(j_hi, t4))


def pitch_target_deg() -> float:
    """返回标定得到的俯仰角（基于当前机械臂标定零位而非硬编码 2048）。"""
    if not _LOADED:
        refresh_vertical_calib()
    t2_zero = joint_deg_to_tick(2, 0.0)
    t3_zero = joint_deg_to_tick(3, 0.0)
    t4_mid = _A * t2_zero + _B * t3_zero + _C
    pitch_deg = joint_tick_to_deg(4, t4_mid)
    return max(82.0, min(98.0, pitch_deg))
