"""自然语言指令转 IK 目标刻度。"""
from __future__ import annotations

from so101.domain.servo import (
    DEFAULT_CRUISE_Z,
    DEFAULT_GRASP_Z,
    DEFAULT_STEP_MM,
    MAX_STEP_MM,
    POSITION_CENTER,
    Y_MAX_MM,
    Y_MIN_MM,
    Z_FLOOR_MM,
    Z_MAX_MM,
)
from so101.kinematics.fk import estimate_cartesian_position, fk_ticks
from so101.kinematics.gripper import gripper_close_tick, gripper_open_tick
from so101.kinematics.ik import solve_ik_flexible_pitch, solve_vertical_descent_ik
from so101.kinematics.vertical import pitch_target_deg


def parse_and_apply_command(
    action: str,
    value_mm: float,
    current_ticks: dict[int, int],
) -> tuple[dict[int, int] | None, tuple[float, float, float], str]:
    """把方向指令转成目标刻度。"""
    cruise_z = DEFAULT_CRUISE_Z
    grasp_z = DEFAULT_GRASP_Z
    val = max(5.0, min(MAX_STEP_MM, float(value_mm) if value_mm else DEFAULT_STEP_MM))
    action_clean = action.strip().lower()

    pose = fk_ticks(current_ticks)
    tx, ty = pose["x_mm"], pose["y_mm"]
    tz = max(Z_FLOOR_MM, pose["z_mm"])
    pitch_v = pitch_target_deg()
    # 方向指令下 J5 固定居中
    roll_curr = 0.0

    target = dict(current_ticks)
    for sid in range(1, 7):
        target.setdefault(sid, POSITION_CENTER)

    if action_clean in ("向前", "forward", "front"):
        sol, err, msg = solve_ik_flexible_pitch(tx + val, ty, tz, pitch_v, 0.0, target)
        if sol is None:
            return None, (tx, ty, tz), f"无法向前移动 {val:.0f}mm: {msg}"
        target.update(sol)
        desc = f"向前直线移动 {val:.0f} mm"

    elif action_clean in ("向后", "backward", "back"):
        sol, err, msg = solve_ik_flexible_pitch(tx - val, ty, tz, pitch_v, 0.0, target)
        if sol is None:
            return None, (tx, ty, tz), f"无法向后移动 {val:.0f}mm: {msg}"
        target.update(sol)
        desc = f"向后直线移动 {val:.0f} mm"

    elif action_clean in ("向左", "left"):
        sol, err, msg = solve_ik_flexible_pitch(tx, ty + val, tz, pitch_v, 0.0, target)
        if sol is None:
            return None, (tx, ty, tz), f"无法向左移动 {val:.0f}mm: {msg}"
        target.update(sol)
        desc = f"向左直线移动 {val:.0f} mm"

    elif action_clean in ("向右", "right"):
        sol, err, msg = solve_ik_flexible_pitch(tx, ty - val, tz, pitch_v, 0.0, target)
        if sol is None:
            return None, (tx, ty, tz), f"无法向右移动 {val:.0f}mm: {msg}"
        target.update(sol)
        desc = f"向右直线移动 {val:.0f} mm"

    elif action_clean in ("下探", "下潜", "dive"):
        target[6] = gripper_open_tick()
        sol, err, msg = solve_ik_flexible_pitch(tx, ty, grasp_z, pitch_v, roll_curr, target)
        if sol is None:
            return None, (tx, ty, tz), f"无法下探至 Z={grasp_z:.0f}mm: {msg}"
        target.update(sol)
        desc = f"张爪并垂直下探至抓取深度 (Z={grasp_z:.0f} mm)"

    elif action_clean in ("向下", "down"):
        step_z = max(2.0, float(value_mm) if value_mm else 10.0)
        new_z = max(Z_FLOOR_MM, tz - step_z)
        sol, err, msg = solve_vertical_descent_ik(tx, ty, new_z, pitch_v, roll_curr, target)
        if sol is None:
            return None, (tx, ty, tz), f"无法继续下降 {step_z:.0f}mm (目标 Z={new_z:.1f}mm): {msg}"
        target.update(sol)
        actual_z = fk_ticks(target)["z_mm"]
        desc = f"垂直下降 {step_z:.0f} mm (Z={actual_z:.1f} mm)"

    elif action_clean in ("向上", "up"):
        step_z = max(2.0, float(value_mm) if value_mm else 10.0)
        new_z = min(Z_MAX_MM, tz + step_z)
        sol, err, msg = solve_ik_flexible_pitch(tx, ty, new_z, pitch_v, roll_curr, target)
        if sol is None:
            return None, (tx, ty, tz), f"无法上升 {step_z:.0f}mm: {msg}"
        target.update(sol)
        desc = f"垂直上升 {step_z:.0f} mm (Z={new_z:.1f} mm)"

    elif action_clean in ("闭爪", "抓爪", "抓取", "close", "grip"):
        target[6] = gripper_close_tick()
        desc = "闭合夹爪抓紧物品"

    elif action_clean in ("抬起", "拿起", "lift"):
        lift_mm = float(value_mm) if value_mm and value_mm > 0 else 50.0
        new_z = min(Z_MAX_MM, max(cruise_z + 10.0, tz + lift_mm))
        sol, err, msg = solve_ik_flexible_pitch(tx, ty, new_z, pitch_v, roll_curr, target)
        if sol is None:
            return None, (tx, ty, tz), f"无法抬起至 Z={new_z:.0f}mm: {msg}"
        target.update(sol)
        target[6] = gripper_close_tick()
        desc = f"垂直抬起至 Z={new_z:.0f} mm"

    elif action_clean in ("张爪", "松爪", "open", "release"):
        target[6] = gripper_open_tick()
        desc = "张开末端夹爪"

    elif action_clean in ("完成", "结束", "done", "complete"):
        desc = "保持当前位姿"

    else:
        return None, (tx, ty, tz), f"未知动作指令: {action}"

    new_xyz = estimate_cartesian_position(target)
    return target, new_xyz, desc
