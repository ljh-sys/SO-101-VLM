"""笛卡尔空间与关节空间通用微调运动工具：move_joints / move_to / move_relative。"""
from __future__ import annotations

import math
from typing import Any

from so101 import kinematics
from so101.agent.context import SessionContext
from so101.agent.tool_registry import ToolReturn, tool_registry
from so101.domain.handeye import eval_table_z


def _run_cartesian_or_joint(
    tool_name: str,
    ctx: SessionContext,
    args: dict[str, Any],
    curr_ticks: dict[int, int],
) -> ToolReturn:
    curr_pose = kinematics.fk_ticks(curr_ticks)
    safe_clear_z = min(kinematics.Z_MAX_MM, max(ctx.cruise_z, ctx.grasp_z + 48.0))
    known_obj_h = ctx.held_object_height_mm
    if known_obj_h is None and ctx.depth_measured_height_mm is not None and ctx.depth_measured_height_mm > 0.0:
        known_obj_h = ctx.depth_measured_height_mm
    target_xyz_meta: dict[str, float] | None = None
    ik_err = 0.0
    safety_note = ""
    total_elapsed = 0.0

    if tool_name == "move_joints":
        ctx.at_scan_pose = False
        ctx.clear_hover_state()
        joint_map = {1: "shoulder_pan", 2: "shoulder_lift", 3: "elbow_flex", 4: "wrist_flex", 5: "wrist_roll"}
        updates = {sid: float(args[k]) for sid, k in joint_map.items() if args.get(k) is not None}
        grip_pct = float(args["gripper_pct"]) if args.get("gripper_pct") is not None else None
        if not updates and grip_pct is None:
            return {"error": "move_joints 至少需指定一个关节角度或 gripper_pct", "achieved": curr_pose}, 0.0, False, False, False
        target_ticks = kinematics.clamp_joint_targets(updates, grip_pct, curr_ticks)
        if grip_pct is not None:
            ctx.close_commanded = grip_pct < 60.0
        mr = ctx.run_ticks(curr_ticks, target_ticks)
        total_elapsed = mr.elapsed_s
    else:
        ctx.at_scan_pose = False
        ctx.clear_hover_state()
        if tool_name == "move_to":
            tx = float(args.get("x_mm", curr_pose["x_mm"]))
            ty = float(args.get("y_mm", curr_pose["y_mm"]))
            tz = float(args.get("z_mm", curr_pose["z_mm"]))
            pitch = float(args.get("pitch_deg", 90.0))
            roll = float(args.get("roll_deg", curr_pose["roll_deg"]))
        elif tool_name == "move_relative":
            direction = str(args.get("direction", "")).strip().lower()
            dist = max(5.0, min(120.0, float(args.get("distance_mm", 20.0))))
            tx, ty = curr_pose["x_mm"], curr_pose["y_mm"]
            tz = max(kinematics.Z_FLOOR_MM, curr_pose["z_mm"])
            pitch = 90.0 if curr_pose["pitch_deg"] > 65.0 else curr_pose["pitch_deg"]
            roll = curr_pose["roll_deg"]
            if direction in ("forward", "向前"):
                tx += dist
            elif direction in ("backward", "向后"):
                tx -= dist
            elif direction in ("left", "向左"):
                ty += dist
            elif direction in ("right", "向右"):
                ty -= dist
            elif direction in ("up", "向上", "抬起"):
                tz += dist
            elif direction in ("down", "向下", "下探"):
                tz -= dist
            else:
                return {"error": f"不支持的移动方向: {direction}", "achieved": curr_pose}, 0.0, False, False, False
        else:
            return {"error": f"未知工具: {tool_name}", "achieved": curr_pose}, 0.0, False, False, False

        xy_dist = math.hypot(tx - curr_pose["x_mm"], ty - curr_pose["y_mm"])
        if ctx.surface_z_mm is not None or ctx.table_plane is not None:
            fallback_table_z = float(ctx.surface_z_mm) if ctx.surface_z_mm is not None else float(ctx.grasp_z)
            local_table_z = max(
                eval_table_z(ctx.table_plane, curr_pose["x_mm"], curr_pose["y_mm"], fallback_table_z),
                eval_table_z(ctx.table_plane, tx, ty, fallback_table_z),
            )
            obj_h = float(known_obj_h) if (known_obj_h is not None and float(known_obj_h) > 0.0) else 30.0
            horiz_clear_z = max(
                kinematics.Z_FLOOR_MM,
                min(safe_clear_z, local_table_z + max(65.0, obj_h + 35.0)),
            )
        else:
            horiz_clear_z = safe_clear_z
        low_zone_z = horiz_clear_z - 5.0
        if not ctx.close_commanded and xy_dist > 15.0 and (curr_pose["z_mm"] < low_zone_z or tz < low_zone_z):
            step_ticks = dict(curr_ticks)
            if curr_pose["z_mm"] < low_zone_z:
                sol_up, _, _ = kinematics.solve_ik_flexible_pitch(
                    curr_pose["x_mm"], curr_pose["y_mm"], horiz_clear_z, pitch, roll, step_ticks
                )
                if sol_up is not None:
                    up_target = {**step_ticks, **sol_up, 6: kinematics.gripper_open_tick()}
                    mr_up = ctx.run_ticks(step_ticks, up_target)
                    total_elapsed += mr_up.elapsed_s
                    step_ticks = mr_up.achieved_ticks
            if tool_name == "move_relative" and tz < low_zone_z:
                tz = horiz_clear_z
                safety_note = (
                    f"为防低空横扫碰倒桌面物体，已先抬升至安全净空高度 {horiz_clear_z:.1f} 毫米再平移，请观察新画面后垂直下探"
                )
            if tz < low_zone_z:
                transit_z = min(safe_clear_z, max(horiz_clear_z, curr_pose["z_mm"]))
                sol_xy, _, _ = kinematics.solve_ik_flexible_pitch(tx, ty, transit_z, pitch, roll, step_ticks)
                if sol_xy is not None:
                    mr_xy = ctx.run_ticks(step_ticks, {**step_ticks, **sol_xy, 6: kinematics.gripper_open_tick()})
                    total_elapsed += mr_xy.elapsed_s
                    step_ticks = mr_xy.achieved_ticks
            sol, ik_err, msg = kinematics.solve_ik_flexible_pitch(
                tx, ty, tz, preferred_pitch_deg=pitch, roll_deg=roll, seed_ticks=step_ticks
            )
            if sol is None:
                cur_after = kinematics.fk_ticks(step_ticks)
                return {
                    "unreachable": True,
                    "error": f"目标位置 ({tx:.1f}, {ty:.1f}, {tz:.1f}, pitch={pitch:.0f}) 不可达: {msg}",
                    "achieved": cur_after,
                }, round(total_elapsed, 2), False, False, False
            target_xyz_meta = {"x_mm": round(tx, 1), "y_mm": round(ty, 1), "z_mm": round(tz, 1)}
            target_ticks = {**step_ticks, **sol, 6: kinematics.gripper_open_tick()}
            mr = ctx.run_ticks(step_ticks, target_ticks)
            total_elapsed += mr.elapsed_s
        else:
            sol, ik_err, msg = kinematics.solve_ik_flexible_pitch(
                tx, ty, tz, preferred_pitch_deg=pitch, roll_deg=roll, seed_ticks=curr_ticks
            )
            if sol is None:
                return {
                    "unreachable": True,
                    "error": f"目标位置 ({tx:.1f}, {ty:.1f}, {tz:.1f}, pitch={pitch:.0f}) 不可达: {msg}",
                    "achieved": curr_pose,
                }, 0.0, False, False, False
            target_xyz_meta = {"x_mm": round(tx, 1), "y_mm": round(ty, 1), "z_mm": round(tz, 1)}
            target_ticks = dict(curr_ticks)
            target_ticks.update(sol)
            if not ctx.close_commanded and tz <= ctx.grasp_z + 25.0:
                target_ticks[6] = kinematics.gripper_open_tick()
            mr = ctx.run_ticks(curr_ticks, target_ticks)
            total_elapsed = mr.elapsed_s

    g_after = mr.achieved_ticks.get(6, kinematics.gripper_open_tick())
    holding_now = ctx.close_commanded and (
        kinematics.is_gripper_holding(g_after)
        or (
            ctx.last_holding
            and kinematics.is_gripper_holding(g_after, load=kinematics.GRIPPER_HOLD_LOAD_THRESHOLD)
        )
    )
    ctx.last_holding = holding_now
    ctx.ever_held = ctx.ever_held or holding_now
    ctx.last_blocked = bool(mr.blocked)
    ap = mr.achieved_pose
    mismatch_mm = (
        round(
            math.sqrt(
                (ap["x_mm"] - target_xyz_meta["x_mm"]) ** 2
                + (ap["y_mm"] - target_xyz_meta["y_mm"]) ** 2
                + (ap["z_mm"] - target_xyz_meta["z_mm"]) ** 2
            ),
            1,
        )
        if target_xyz_meta is not None
        else 0.0
    )
    out: dict[str, Any] = {
        "unreachable": False,
        "blocked": mr.blocked,
        "aborted": mr.aborted,
        "ik_error_mm": ik_err,
        "position_mismatch_mm": mismatch_mm,
        "achieved": ap,
        "joints_deg": kinematics.joints_deg_from_ticks(mr.achieved_ticks),
        "holding": holding_now,
    }
    if target_xyz_meta is not None:
        out["target"] = target_xyz_meta
    if safety_note:
        out["safety_note"] = safety_note
    return out, round(total_elapsed, 2), False, False, holding_now


@tool_registry.register("move_joints", category="motion")
def handle_move_joints(ctx: SessionContext, args: dict[str, Any], curr_ticks: dict[int, int]) -> ToolReturn:
    return _run_cartesian_or_joint("move_joints", ctx, args, curr_ticks)


@tool_registry.register("move_to", category="motion")
def handle_move_to(ctx: SessionContext, args: dict[str, Any], curr_ticks: dict[int, int]) -> ToolReturn:
    return _run_cartesian_or_joint("move_to", ctx, args, curr_ticks)


@tool_registry.register("move_relative", category="motion")
def handle_move_relative(ctx: SessionContext, args: dict[str, Any], curr_ticks: dict[int, int]) -> ToolReturn:
    return _run_cartesian_or_joint("move_relative", ctx, args, curr_ticks)
