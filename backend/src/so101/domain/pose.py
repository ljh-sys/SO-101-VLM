"""位姿与运动结果。"""
from __future__ import annotations

from dataclasses import dataclass


@dataclass
class MotionResult:
    achieved_ticks: dict[int, int]
    achieved_pose: dict[str, float]
    elapsed_s: float
    blocked: bool
    aborted: bool
