"""夹爪开合与原地轻放工具：place_here / open_gripper / close_gripper。"""
from __future__ import annotations

from typing import Any

from so101 import kinematics
from so101.agent.context import SessionContext
from so101.agent.handlers.helpers import _OPEN_CONTAINER_DROP_RE, _dp, _holding_live
from so101.agent.tool_registry import ToolReturn, tool_registry
from so101.domain.handeye import eval_table_z


@tool_registry.register("place_here", category="gripper", requires_holding=True)
def handle_place_here(ctx: SessionContext, args: dict[str, Any], curr_ticks: dict[int, int]) -> ToolReturn:
    place_h = float(args.get("place_height_mm", 28.0))
    ctx.at_scan_pose = False
    if ctx.dry_arm is not None:
        ctx.placed_ok = True
        ctx.close_commanded = False
        ctx.last_holding = False
        ctx.last_blocked = False
        ctx.held_object_width_mm = None
        ctx.held_object_height_mm = None
        ctx.held_object_height_mm = None
        new_ticks = ctx.read_ticks_now()
        return {
            "ok": True,
            "dry_run": True,
            "placed": True,
            "holding": False,
            "achieved": kinematics.fk_ticks(new_ticks),
            "elapsed_s": 0.9,
        }, 0.9, False, False, False
    if ctx.bus is None:
        return {"ok": False, "error": "place_here 需要已连接机械臂"}, 0.0, False, False, ctx.last_holding
    res_ph = _dp().execute_place_here(
        ctx.bus,
        curr_ticks,
        surface_z_mm=float(ctx.surface_z_mm) if ctx.surface_z_mm is not None else 0.0,
        table_plane=ctx.table_plane,
        place_height_mm=place_h,
        abort_fn=ctx.abort_fn(),
    )
    ctx.last_blocked = bool(res_ph.get("blocked", False))
    if res_ph.get("ok"):
        ctx.placed_ok = True
        ctx.close_commanded = False
        ctx.last_holding = False
        ctx.held_object_width_mm = None
        ctx.held_object_height_mm = None
    return res_ph, float(res_ph.get("elapsed_s", 0.0)), False, False, False


@tool_registry.register("open_gripper", category="gripper")
def handle_open_gripper(ctx: SessionContext, args: dict[str, Any], curr_ticks: dict[int, int]) -> ToolReturn:
    curr_pose = kinematics.fk_ticks(curr_ticks)
    holding_live = _holding_live(ctx, curr_ticks)
    if holding_live and ctx.surface_z_mm is not None:
        local_z_now = eval_table_z(ctx.table_plane, curr_pose["x_mm"], curr_pose["y_mm"], ctx.surface_z_mm)
        height_above = curr_pose["z_mm"] - local_z_now
        is_container_drop = bool(_OPEN_CONTAINER_DROP_RE.search(ctx.active_instruction or ctx.spec.instruction))
        if height_above > 80.0 and not is_container_drop:
            ctx.metrics.guardrail_blocks += 1
            return {
                "ok": False,
                "guardrail_blocked": True,
                "holding": True,
                "error": (
                    f"高空防摔拦截：当前持物距桌面高达 {height_above:.0f}mm，直接张爪会让物体摔落！"
                    "请调用 `place_here(place_height_mm=30)` 稳稳下降到桌面后再松爪。"
                ),
                "achieved": curr_pose,
            }, 0.0, False, False, True
    was_holding_before_open = holding_live
    ctx.close_commanded = False
    ctx.last_holding = False
    ctx.last_blocked = False
    ctx.held_object_width_mm = None
    ctx.held_object_height_mm = None
    if ctx.dry_arm is not None:
        res = ctx.dry_arm.gripper(True)
    else:
        try:
            res = _dp().execute_gripper(
                ctx.bus, open_gripper=True, abort_fn=ctx.abort_fn(), fast_release=True  # type: ignore[arg-type]
            )
        except TypeError:
            res = _dp().execute_gripper(ctx.bus, open_gripper=True, abort_fn=ctx.abort_fn())  # type: ignore[arg-type]
    if was_holding_before_open:
        ctx.placed_ok = True
    new_ticks = ctx.read_ticks_now()
    return {
        "achieved": kinematics.fk_ticks(new_ticks),
        "joints_deg": kinematics.joints_deg_from_ticks(new_ticks),
        "placed": was_holding_before_open,
        **res,
    }, float(res["elapsed_s"]), False, False, False


@tool_registry.register("close_gripper", category="gripper")
def handle_close_gripper(ctx: SessionContext, args: dict[str, Any], curr_ticks: dict[int, int]) -> ToolReturn:
    ctx.close_commanded = True
    ctx.last_blocked = False
    res = (
        ctx.dry_arm.gripper(False)
        if ctx.dry_arm is not None
        else _dp().execute_gripper(ctx.bus, open_gripper=False, abort_fn=ctx.abort_fn())  # type: ignore[arg-type]
    )
    ctx.last_holding = bool(res["holding"])
    ctx.ever_held = ctx.ever_held or ctx.last_holding
    if ctx.last_holding and res.get("gripper_tick") is not None:
        ctx.held_object_width_mm = kinematics.estimate_jaw_opening_mm(res["gripper_tick"])
    elif not ctx.last_holding:
        # 闭合复核确认为空爪时，立即清除遗留的持物/闭合标记，解除护栏锁定
        ctx.close_commanded = False
        ctx.held_object_width_mm = None
        ctx.held_object_height_mm = None
    new_ticks = ctx.read_ticks_now()
    return {
        "achieved": kinematics.fk_ticks(new_ticks),
        "joints_deg": kinematics.joints_deg_from_ticks(new_ticks),
        **res,
    }, float(res["elapsed_s"]), False, False, bool(res["holding"])


