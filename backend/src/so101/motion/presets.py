"""安全位姿与预设运动（含防自碰 pre-park 过渡位姿）。"""
from __future__ import annotations

from typing import Callable

from so101.domain.pose import MotionResult
from so101.hardware.servo_bus import ServoBus
from so101.kinematics.fk import fk_ticks, joint_deg_to_tick, joint_tick_to_deg
from so101.kinematics.gripper import gripper_open_tick
from so101.kinematics.ik import solve_ik_flexible_pitch
from so101.motion.trajectory import (
    clamp_joint_tick_to_limits,
    execute_cartesian_path,
    execute_safe_trajectory,
)

# 防自碰过渡位姿：仅收展 J2/J3/J4 展平腕部，不强行把 J5 拉向 2048（兼容不同装机 J5 偏置）
PRE_PARK_JOINT_DEG: dict[int, float] = {
    2: -45.0,
    3: 45.0,
    4: 20.0,
}


def build_pre_park_ticks(
    curr_ticks: dict[int, int],
    preset_ticks: dict[int, int] | None = None,
) -> dict[int, int]:
    """基于当前底座偏航、目标腕翻角与夹爪开度构造防自碰 pre-park 中间刻度。"""
    out = dict(curr_ticks)
    for sid, deg in PRE_PARK_JOINT_DEG.items():
        out[sid] = clamp_joint_tick_to_limits(sid, joint_deg_to_tick(sid, deg))
    # J5 直接朝目标位姿过渡（无目标时保持当前 J5），避免绕路 2048 触发不同装机机械臂 J5 堵转
    if preset_ticks is not None and 5 in preset_ticks:
        out[5] = clamp_joint_tick_to_limits(5, int(preset_ticks[5]))
    elif 5 in curr_ticks:
        out[5] = clamp_joint_tick_to_limits(5, int(curr_ticks[5]))
    out.setdefault(6, gripper_open_tick())
    return out


def _needs_pre_park(curr_ticks: dict[int, int], preset_ticks: dict[int, int]) -> bool:
    """当目标为折叠停靠/初始位姿且当前手腕大角度下折或相对目标大翻转时，先走 pre-park 避免自碰。"""
    curr_j4 = joint_tick_to_deg(4, curr_ticks.get(4, joint_deg_to_tick(4, 0.0)))
    curr_j5 = joint_tick_to_deg(5, curr_ticks.get(5, joint_deg_to_tick(5, 0.0)))
    tgt_j2 = joint_tick_to_deg(2, preset_ticks.get(2, joint_deg_to_tick(2, 0.0)))
    tgt_j4 = joint_tick_to_deg(4, preset_ticks.get(4, joint_deg_to_tick(4, 0.0)))
    tgt_j5 = joint_tick_to_deg(5, preset_ticks.get(5, curr_ticks.get(5, joint_deg_to_tick(5, 0.0))))
    # 目标肩部后仰折叠（如 home/park），且当前腕俯仰偏大（>=55°）或 J5 相对目标跨度大（>=60°）
    folding_home = tgt_j2 <= -25.0 and tgt_j4 <= 65.0
    steep_wrist = curr_j4 >= 55.0 or abs(curr_j5 - tgt_j5) >= 60.0
    return folding_home and steep_wrist


def safe_move_to_preset(
    bus: ServoBus,
    start_ticks: dict[int, int],
    preset_ticks: dict[int, int],
    abort_fn: Callable[[], bool] | None = None,
    timeout_s: float = 5.5,
    use_pre_park: bool | None = None,
    enable_gravity_trim: bool = False,
    settle_after_s: float = 0.06,
    require_exact_j5: bool = False,
    max_speed_rad_s: float | None = None,
) -> tuple[bool, MotionResult]:
    """低位先抬升、大腕角折叠前先过 pre-park 过渡位姿，再移动到预设位姿。

    - 归位/停靠保持 `enable_gravity_trim=False` 以获得丝滑零抽动动作；
    - 回到标定扫描位（`scan_ticks`）必须显式传 `enable_gravity_trim=True`，确保消除承重轴 4~5° 重力下垂，
      防止腕部相机偏离标定位姿导致后续手眼映射出现 15~25mm 系统性偏移。
    """
    ticks = dict(start_ticks)
    already_tol = 10 if enable_gravity_trim else 22
    wrist_at_target = not require_exact_j5 or ticks.get(5) == preset_ticks[5]
    if wrist_at_target and all(abs(ticks.get(sid, 0) - preset_ticks[sid]) <= already_tol for sid in range(1, 7)):
        return True, MotionResult(
            achieved_ticks=ticks,
            achieved_pose=fk_ticks(ticks),
            elapsed_s=0.0,
            blocked=False,
            aborted=False,
        )

    arm_only_pre = preset_ticks.get(6) == ticks.get(6)
    pre_sids = [1, 2, 3, 4, 5] if arm_only_pre else [1, 2, 3, 4, 5, 6]
    init_lock = {sid: int(ticks[sid]) for sid in pre_sids if sid in ticks}
    if init_lock:
        bus.sync_set_goals(init_lock)
    bus.sync_set_torque(pre_sids, True)
    pose = fk_ticks(ticks)
    waypoints: list[dict[int, int]] = []
    wp_blends: list[int] = []
    cur_ref = dict(ticks)
    if pose["z_mm"] < 35.0:
        lift_z = min(95.0, max(55.0, pose["z_mm"] + 65.0))
        roll = pose["roll_deg"]
        if require_exact_j5:
            roll = (roll + 180.0) % 360.0 - 180.0
        sol_up, _, _ = solve_ik_flexible_pitch(
            pose["x_mm"], pose["y_mm"], lift_z, preferred_pitch_deg=85.0, roll_deg=roll, seed_ticks=cur_ref
        )
        if sol_up is not None:
            # 空爪回扫描位时，夹爪开度在抬升瞬间即同步朝预设目标过渡；低位（<15mm，可能仍在桌面/容器附近）保持原腕角垂直离桌防刮壁，
            # 较高位（>=15mm）可平滑开始旋转 J5 融合进抬升飞行，消除回扫末段甩腕顿挫。
            up_grip = cur_ref.get(6, gripper_open_tick()) if arm_only_pre else preset_ticks.get(6, gripper_open_tick())
            up_wp = {**sol_up, 6: up_grip}
            if require_exact_j5 or pose["z_mm"] < 15.0:
                up_wp[5] = cur_ref[5]
            elif not arm_only_pre and 5 in preset_ticks and 5 in cur_ref:
                up_wp[5] = clamp_joint_tick_to_limits(5, int(round(0.5 * (int(cur_ref[5]) + int(preset_ticks[5])))))
            waypoints.append(up_wp)
            wp_blends.append(35)
            cur_ref = up_wp

    should_pre_park = use_pre_park if use_pre_park is not None else _needs_pre_park(cur_ref, preset_ticks)
    if should_pre_park:
        pre_ticks = build_pre_park_ticks(cur_ref, preset_ticks)
        if not arm_only_pre:
            pre_ticks[6] = preset_ticks.get(6, gripper_open_tick())
        if any(abs(cur_ref.get(sid, 0) - pre_ticks[sid]) > 45 for sid in (2, 3, 4, 5)):
            waypoints.append(pre_ticks)
            wp_blends.append(85)

    waypoints.append(dict(preset_ticks))
    wp_blends.append(16)
    # 合并抬升 / pre-park / 最终预设位为单次连续融合轨迹（低位抬升路点用紧半径保垂直脱障，高空转弯用宽半径保丝滑）
    total_timeout = max(float(timeout_s), 3.0 * len(waypoints))
    eff_speed_rad_s = float(max_speed_rad_s) if max_speed_rad_s is not None else 2.65
    preset_extra_kw: dict[str, object] = {}
    if len(waypoints) > 1 and len(wp_blends) == len(waypoints):
        preset_extra_kw["waypoint_blends"] = wp_blends
    mr = execute_cartesian_path(
        bus,
        ticks,
        waypoints,
        timeout_s=total_timeout,
        keep_vertical=False,
        abort_fn=abort_fn,
        settle_after_s=settle_after_s,
        blend_ticks=85,
        enable_gravity_trim=enable_gravity_trim,
        max_speed_rad_s=eff_speed_rad_s,
        **preset_extra_kw,  # type: ignore[arg-type]
    )
    return False, mr
