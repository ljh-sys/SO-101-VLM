"""夹爪刻度与开度映射。"""
from __future__ import annotations

from so101.domain.servo import GRIPPER_CLOSE, GRIPPER_OPEN


def gripper_tick_to_pct(tick: int | float) -> float:
    pct = (float(tick) - GRIPPER_CLOSE) / float(GRIPPER_OPEN - GRIPPER_CLOSE) * 100.0
    return round(max(0.0, min(100.0, pct)), 1)
