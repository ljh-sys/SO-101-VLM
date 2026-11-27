"""安全位姿与预设运动。"""
from __future__ import annotations

from typing import Callable

from so101.domain.pose import MotionResult
from so101.hardware.servo_bus import ServoBus
from so101.kinematics.fk import fk_ticks
from so101.kinematics.gripper import gripper_open_tick
from so101.kinematics.ik import solve_ik_flexible_pitch
from so101.motion.trajectory import execute_safe_trajectory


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
            pose["x_mm"], pose["y_mm"], lift_z, preferred_pitch_deg=85.0, roll_deg=pose["roll_deg"], seed_ticks=ticks
        )
        if sol_up is not None:
            mr_lift = execute_safe_trajectory(
                bus,
                ticks,
                {**sol_up, 6: ticks.get(6, gripper_open_tick())},
                timeout_s=3.0,
                keep_vertical=False,
                abort_fn=abort_fn,
            )
            ticks = mr_lift.achieved_ticks

    mr = execute_safe_trajectory(
        bus, ticks, preset_ticks, timeout_s=timeout_s, keep_vertical=False, abort_fn=abort_fn
    )
    return False, mr
