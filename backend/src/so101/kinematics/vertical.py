"""垂直腕部回归 t4 = a*t2 + b*t3 + c。"""
from __future__ import annotations

import threading

from so101.kinematics.fk import tick_to_deg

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
    """计算保持夹爪竖直的 J4 刻度。"""
    if not _LOADED:
        refresh_vertical_calib()
    t4 = int(round(_A * t2 + _B * t3 + _C))
    return max(950, min(3300, t4))


def pitch_target_deg() -> float:
    """返回标定得到的俯仰角。"""
    if not _LOADED:
        refresh_vertical_calib()
    # 在中位姿态上估算经验俯仰角
    t4_mid = _A * 2048 + _B * 2048 + _C
    pitch_deg = tick_to_deg(t4_mid)
    return max(82.0, min(98.0, pitch_deg))
