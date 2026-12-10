"""通用手眼标定抓取与放置运动原语门面（向后兼容导出，内部按职责拆分至 3 个内聚模块）。

模块划分：
- `cartesian_primitives.py`：笛卡尔插补、端点逆解预检与单铰链夹爪几何退让/预张口计算；
- `pick_primitives.py`：悬停对准、垂直下探抓取与单步抓取（`execute_hover_xy` / `execute_descend_and_pick` / `execute_pick_xy`）；
- `place_primitives.py`：原地轻放、越障精准投放与抓放一体（`execute_place_here` / `execute_place_xy` / `execute_pick_and_place_xy`）。
"""
from __future__ import annotations

import time

from so101 import kinematics, motion
from so101.motion.cartesian_primitives import (
    _clamp_xy,
    _compute_grasp_z,
    _move_cart_step,
    _move_cartesian_linear,
    _moving_pad_span,
    _projected_grasp_gaps,
    _target_on_closing_line,
    compute_fixed_jaw_clearance_mm,
    compute_pre_grasp_tick,
    preflight_cartesian_waypoints,
)
from so101.motion.pick_primitives import (
    execute_descend_and_pick,
    execute_hover_xy,
    execute_pick_xy,
)
from so101.motion.place_primitives import (
    execute_pick_and_place_xy,
    execute_place_here,
    execute_place_xy,
)

__all__ = [
    "kinematics",
    "motion",
    "time",
    "_clamp_xy",
    "_compute_grasp_z",
    "_move_cart_step",
    "_move_cartesian_linear",
    "_moving_pad_span",
    "_projected_grasp_gaps",
    "_target_on_closing_line",
    "compute_fixed_jaw_clearance_mm",
    "compute_pre_grasp_tick",
    "preflight_cartesian_waypoints",
    "execute_hover_xy",
    "execute_descend_and_pick",
    "execute_pick_xy",
    "execute_place_here",
    "execute_place_xy",
    "execute_pick_and_place_xy",
]
