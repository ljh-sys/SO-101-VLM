"""安全位姿与巡航高度对齐。"""
from __future__ import annotations

from typing import Callable

from so101.domain.pose import MotionResult
from so101.domain.servo import (
    DEFAULT_CRUISE_Z,
    GRIPPER_OPEN,
    Y_MAX_MM,
    Y_MIN_MM,
    Z_FLOOR_MM,
    Z_MAX_MM,
)
from so101.hardware.servo_bus import ServoBus
from so101.kinematics.fk import estimate_cartesian_position, fk_ticks
from so101.kinematics.ik import solve_ik_flexible_pitch
from so101.kinematics.vertical import pitch_target_deg
from so101.motion.trajectory import execute_safe_trajectory


def adjust_to_cruise_height(
    current_ticks: dict[int, int],
    target_cruise_z: float = DEFAULT_CRUISE_Z,
) -> tuple[dict[int, int], tuple[float, float, float]]:
    """计算到巡航高度的目标刻度。"""
    pose = fk_ticks(current_ticks)
    tx = max(130.0, min(280.0, pose["x_mm"]))
    ty = max(Y_MIN_MM, min(Y_MAX_MM, pose["y_mm"]))
    tz = max(Z_FLOOR_MM, min(Z_MAX_MM, float(target_cruise_z)))
    pitch_v = pitch_target_deg()

    sol, _, _ = solve_ik_flexible_pitch(tx, ty, tz, preferred_pitch_deg=pitch_v, roll_deg=0.0, seed_ticks=current_ticks)
    target = dict(current_ticks)
    if sol is not None:
        target.update(sol)
    else:
        # 当前 xy 不可达时的中心安全位
        sol_safe, _, _ = solve_ik_flexible_pitch(190.0, 0.0, tz, preferred_pitch_deg=pitch_v, roll_deg=0.0, seed_ticks=current_ticks)
        if sol_safe is not None:
            target.update(sol_safe)
    target.setdefault(6, current_ticks.get(6, GRIPPER_OPEN))
    return target, estimate_cartesian_position(target)


def safe_move_to_preset(
    bus: ServoBus,
    start_ticks: dict[int, int],
    preset_ticks: dict[int, int],
    abort_fn: Callable[[], bool] | None = None,
    timeout_s: float = 5.5,
) -> tuple[bool, MotionResult]:
    """低位先抬升，再移动到预设位姿。"""
    ticks = dict(start_ticks)
    if all(abs(ticks.get(sid, 0) - preset_ticks[sid]) <= 22 for sid in range(1, 7)):
        return True, MotionResult(
            achieved_ticks=ticks,
            achieved_pose=fk_ticks(ticks),
            elapsed_s=0.0,
            blocked=False,
            aborted=False,
        )

    bus.sync_set_torque([1, 2, 3, 4, 5, 6], True)
    pose = fk_ticks(ticks)
    if pose["z_mm"] < 35.0:
        lift_z = min(95.0, max(55.0, pose["z_mm"] + 65.0))
        sol_up, _, _ = solve_ik_flexible_pitch(
            pose["x_mm"], pose["y_mm"], lift_z, preferred_pitch_deg=85.0, roll_deg=0.0, seed_ticks=ticks
        )
        if sol_up is not None:
            mr_lift = execute_safe_trajectory(
                bus,
                ticks,
                {**sol_up, 6: ticks.get(6, GRIPPER_OPEN)},
                timeout_s=3.0,
                keep_vertical=False,
                abort_fn=abort_fn,
            )
            ticks = mr_lift.achieved_ticks

    mr = execute_safe_trajectory(
        bus, ticks, preset_ticks, timeout_s=timeout_s, keep_vertical=False, abort_fn=abort_fn
    )
    return False, mr
