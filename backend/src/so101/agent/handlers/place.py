"""精准投放与抓放一体工具：place_pixel / pick_and_place_xy。"""
from __future__ import annotations

import math
from typing import Any, Callable

from so101 import kinematics
from so101.agent.context import SessionContext
from so101.agent.handlers.helpers import (
    _CONTAINER_INSTR_RE,
    _COVER_OR_STACK_RE,
    _OPEN_CONTAINER_DROP_RE,
    _WALLED_CONTAINER_RE,
    _dp,
    _refine_container_place_xy_from_3d,
    _resolve_auto_place_roll,
    _workspace_reach_error,
    resolve_default_grasp_roll,
)
from so101.agent.state import state
from so101.agent.tool_registry import ToolReturn, tool_registry
from so101.domain.vision import correct_ray_height_parallax, norm_pixel_to_robot_xyz


@tool_registry.register("place_pixel", category="calibrated", requires_holding=True)
def handle_place_pixel(ctx: SessionContext, args: dict[str, Any], curr_ticks: dict[int, int]) -> ToolReturn:
    curr_pose = kinematics.fk_ticks(curr_ticks)
    if ctx.handeye_calib is None:
        return {"ok": False, "error": "尚未完成手眼标定，无法将像素坐标转为机械臂坐标"}, 0.0, False, False, ctx.last_holding
    abort_ev = ctx.abort_event or state.abort_event
    u_init = float(args["u"])
    v_init = float(args["v"])
    u_use, v_use = u_init, v_init
    place_h = float(args.get("place_height_mm", 35.0))
    eff_w_est = float(ctx.held_object_width_mm or 30.0)
    active_instr = ctx.active_instruction or ctx.spec.instruction
    is_container_instr = bool(_CONTAINER_INSTR_RE.search(active_instr))
    if args.get("place_target_height_mm") is not None:
        place_target_h = float(args["place_target_height_mm"])
    elif ctx.saved_place_target_height_mm is not None:
        place_target_h = float(ctx.saved_place_target_height_mm)
    elif is_container_instr and place_h >= 65.0:
        place_target_h = round(max(0.0, place_h - max(25.0, eff_w_est * 0.55)), 1)
    else:
        place_target_h = 0.0
    depth_rim_meta_pl: dict[str, Any] | None = None
    rim_elevated_pl = False
    if ctx.scan_depth_frame is not None and ctx.dry_arm is None:
        depth_rim_meta_pl = _dp().measure_container_rim_3d(ctx.scan_depth_frame, ctx.handeye_calib, u_init, v_init)
        if depth_rim_meta_pl.get("reliable"):
            if depth_rim_meta_pl.get("is_elevated"):
                rim_elevated_pl = True
                rim_h = float(depth_rim_meta_pl["rim_height_mm"])
                if (
                    args.get("place_target_height_mm") is None
                    and ctx.saved_place_target_height_mm is None
                ) or (
                    float(depth_rim_meta_pl.get("valid_ratio", 0.0)) >= 0.45
                    and abs(place_target_h - rim_h) > 12.0
                ):
                    place_target_h = rim_h
                min_safe_drop = round(rim_h + max(15.0, min(35.0, eff_w_est * 0.45)), 1)
                if place_h < min_safe_drop:
                    place_h = min_safe_drop
            elif not is_container_instr and float(depth_rim_meta_pl.get("valid_ratio", 0.0)) >= 0.55:
                place_target_h = 0.0
    if (
        _WALLED_CONTAINER_RE.search(active_instr)
        and not _COVER_OR_STACK_RE.search(active_instr)
        and place_target_h < 38.0
    ):
        place_target_h = 38.0
        min_walled_pl = round(place_target_h + max(18.0, min(35.0, eff_w_est * 0.45)), 1)
        if place_h < min_walled_pl:
            place_h = min_walled_pl
    refine_meta: dict[str, Any] | None = None
    refine_cb_pl: Callable[[], tuple[float, float, dict[str, Any] | None] | None] | None = None
    # 非阻塞检查精读缓存/后台预取；未就绪时立即起飞与精读并行重叠，绝不原地发呆等待
    if ctx.dry_arm is None and ctx.scan_raw_primary and ctx.refine_pixel_fn is not None:
        ready_pl, peek_res = ctx.peek_place_pixel(u_init, v_init, target_height_mm=place_target_h)
        if ready_pl and isinstance(peek_res, dict):
            refine_meta = peek_res
            if peek_res.get("ok"):
                u_use = float(peek_res["u"])
                v_use = float(peek_res["v"])
        else:
            ctx.start_place_prefetch(
                u_init, v_init, str(args.get("why") or ""), target_height_mm=place_target_h
            )
            calib_pl = ctx.handeye_calib

            def _late_refine_pl() -> tuple[float, float, dict[str, Any] | None] | None:
                late_r = ctx.resolve_place_pixel(
                    u_init,
                    v_init,
                    str(args.get("why") or ""),
                    target_height_mm=place_target_h,
                    max_wait_s=0.65,
                )
                if isinstance(late_r, dict) and late_r.get("ok"):
                    lu, lv = float(late_r["u"]), float(late_r["v"])
                    r_dx, r_dy, r_lz = norm_pixel_to_robot_xyz(calib_pl, lu, lv)
                    c_dx, c_dy, c_par = correct_ray_height_parallax(
                        calib_pl, r_dx, r_dy, r_lz, object_center_height_mm=place_target_h
                    )
                    c_dx, c_dy, c_3d = _refine_container_place_xy_from_3d(
                        c_dx,
                        c_dy,
                        depth_rim_meta_pl,
                        calib_pl,
                        is_container_target=bool(is_container_instr or place_target_h >= 20.0),
                    )
                    if _workspace_reach_error(c_dx, c_dy) is None:
                        late_r["_parallax"] = c_par
                        if c_3d is not None:
                            late_r["_center_3d"] = c_3d
                        return c_dx, c_dy, late_r
                return None

            refine_cb_pl = _late_refine_pl

    raw_dx, raw_dy, local_z = norm_pixel_to_robot_xyz(ctx.handeye_calib, u_use, v_use)
    dx, dy, place_parallax = correct_ray_height_parallax(
        ctx.handeye_calib,
        raw_dx,
        raw_dy,
        local_z,
        object_center_height_mm=place_target_h,
    )
    dx, dy, place_center_3d_meta_pl = _refine_container_place_xy_from_3d(
        dx,
        dy,
        depth_rim_meta_pl,
        ctx.handeye_calib,
        is_container_target=bool(is_container_instr or place_target_h >= 20.0),
    )
    # 当 D405 已完整锁定双侧容器口沿 3D 中心时，无需在容器上方空中刹停等待 2D 精读回调，直接走单次融合投放轨
    if isinstance(place_center_3d_meta_pl, dict) and place_center_3d_meta_pl.get("mode") == "rim_center_3d":
        refine_cb_pl = None
    reach_err = _workspace_reach_error(dx, dy)
    if reach_err is not None:
        return {
            "ok": False,
            "unreachable": True,
            "holding": True,
            "placed": False,
            "initial_uv": [round(u_init, 1), round(v_init, 1)],
            "pixel_uv": [round(u_use, 1), round(v_use, 1)],
            "destination_xy_mm": [dx, dy],
            "error": reach_err,
            "achieved": curr_pose,
        }, 0.0, False, False, True
    ctx.at_scan_pose = False
    pl_roll_val, pl_tip_drop, pl_align_meta = _resolve_auto_place_roll(
        ctx,
        args,
        place_x_mm=dx,
        place_y_mm=dy,
        place_z_mm=local_z + place_h,
        place_target_height_mm=place_target_h,
        curr_ticks=curr_ticks,
    )
    if ctx.dry_arm is not None:
        ctx.placed_ok = True
        ctx.close_commanded = False
        ctx.last_holding = False
        ctx.last_blocked = False
        ctx.clear_held_object_state()
        ctx.saved_place_axis_uv = None
        new_ticks = ctx.read_ticks_now()
        out_pl_dry: dict[str, Any] = {
            "ok": True,
            "dry_run": True,
            "placed": True,
            "holding": False,
            "pixel_uv": [round(u_use, 1), round(v_use, 1)],
            "place_target_height_mm": round(place_target_h, 1),
            "place_parallax_shift_mm": [place_parallax[0], place_parallax[1]],
            "placed_xy_mm": [dx, dy],
            "local_table_z_mm": local_z,
            "achieved": kinematics.fk_ticks(new_ticks),
            "elapsed_s": 1.0,
        }
        if pl_align_meta is not None:
            out_pl_dry["place_align"] = pl_align_meta
            if pl_roll_val is not None:
                out_pl_dry["roll_deg"] = pl_roll_val
            if pl_tip_drop > 0.0:
                out_pl_dry["shaft_tip_drop_mm"] = pl_tip_drop
        return out_pl_dry, 1.0, False, False, False
    if ctx.bus is None:
        return {"ok": False, "error": "place_pixel 需要已连接机械臂"}, 0.0, False, False, ctx.last_holding
    fuse_scan_pl = ctx.scan_ticks_map if ctx.next_subtask_needs_rescan else None
    pl_corridor_obs = 0.0
    if ctx.elevation_map is not None:
        try:
            pl_corridor_obs = float(
                ctx.elevation_map.query_corridor_max_z(
                    (curr_pose["x_mm"], curr_pose["y_mm"]),
                    (dx, dy),
                    half_width_mm=max(36.0, eff_w_est * 0.65 + 14.0),
                )
            )
        except Exception:
            pl_corridor_obs = 0.0
    res_pl = _dp().execute_place_xy(
        ctx.bus,
        curr_ticks,
        place_x_mm=dx,
        place_y_mm=dy,
        surface_z_mm=float(ctx.surface_z_mm) if ctx.surface_z_mm is not None else 0.0,
        table_plane=ctx.table_plane,
        place_height_mm=place_h,
        held_width_mm=ctx.held_object_width_mm,
        held_height_mm=ctx.held_object_height_mm,
        shaft_tip_drop_mm=pl_tip_drop,
        target_height_mm=place_target_h,
        roll_deg=pl_roll_val,
        abort_fn=abort_ev.is_set,
        refine_xy_callback=refine_cb_pl,
        post_release_scan_ticks=fuse_scan_pl,
        corridor_obstacle_z_mm=pl_corridor_obs if pl_corridor_obs > 15.0 else None,
    )
    if pl_align_meta is not None:
        res_pl["place_align"] = pl_align_meta
    if pl_corridor_obs > 15.0:
        res_pl["corridor_obstacle_z_mm"] = pl_corridor_obs
    late_meta_pl = res_pl.pop("_late_refine_meta", None)
    if isinstance(late_meta_pl, dict) and late_meta_pl.get("ok"):
        refine_meta = late_meta_pl
        u_use = float(late_meta_pl["u"])
        v_use = float(late_meta_pl["v"])
        if "_parallax" in late_meta_pl:
            place_parallax = late_meta_pl.pop("_parallax")
    res_pl["pixel_uv"] = [round(u_use, 1), round(v_use, 1)]
    res_pl["place_target_height_mm"] = round(place_target_h, 1)
    res_pl["place_parallax_shift_mm"] = [place_parallax[0], place_parallax[1]]
    if depth_rim_meta_pl is not None:
        res_pl["depth_rim_3d"] = depth_rim_meta_pl
    if place_center_3d_meta_pl is not None:
        res_pl["place_center_3d"] = place_center_3d_meta_pl
    if refine_meta is not None:
        if refine_meta.get("ok"):
            res_pl["initial_uv"] = [round(u_init, 1), round(v_init, 1)]
            res_pl["refine_delta_uv"] = [round(u_use - u_init, 1), round(v_use - v_init, 1)]
            res_pl["refine_status"] = str(refine_meta.get("status") or "ok")
            res_pl["refine_latency_ms"] = int(refine_meta.get("latency_ms", 0))
            res_pl["refine_wait_ms"] = int(refine_meta.get("wait_ms", 0))
            res_pl["refine_prefetched"] = bool(refine_meta.get("prefetched", False))
            if refine_meta.get("why"):
                res_pl["refine_why"] = str(refine_meta["why"])
        else:
            res_pl["refine_status"] = str(refine_meta.get("status") or "fallback")
            res_pl["refine_wait_ms"] = int(refine_meta.get("wait_ms", 0))
            if refine_meta.get("latency_ms") is not None:
                res_pl["refine_latency_ms"] = int(refine_meta["latency_ms"])
    ctx.last_blocked = bool(res_pl.get("blocked", False))
    if res_pl.get("ok"):
        ctx.placed_ok = True
        ctx.close_commanded = False
        ctx.last_holding = False
        ctx.clear_held_object_state()
        ctx.saved_place_axis_uv = None
        if res_pl.get("at_scan_pose"):
            ctx.at_scan_pose = True
            ctx.has_initial_empty_scan = True
    return res_pl, float(res_pl.get("elapsed_s", 0.0)), False, False, False


@tool_registry.register("pick_and_place_xy", category="calibrated", requires_empty_gripper=True)
def handle_pick_and_place_xy(ctx: SessionContext, args: dict[str, Any], curr_ticks: dict[int, int]) -> ToolReturn:
    surface_z_val = float(ctx.surface_z_mm) if ctx.surface_z_mm is not None else 0.0
    obj_h = float(args.get("object_height_mm", 25.0))
    obj_w = float(args.get("object_width_mm", 25.0))
    place_h = float(args.get("place_height_mm", 35.0))
    ctx.at_scan_pose = False
    if ctx.dry_arm is not None:
        if ctx.scan_ticks_map is not None:
            ctx.dry_arm.move_to_ticks(ctx.scan_ticks_map)
            ctx.at_scan_pose = True
        ctx.ever_held = True
        ctx.placed_ok = True
        ctx.close_commanded = False
        ctx.last_holding = False
        ctx.last_blocked = False
        new_ticks = ctx.read_ticks_now()
        return {
            "ok": True,
            "dry_run": True,
            "holding": False,
            "placed": True,
            "pick_xy_mm": [args["pick_x_mm"], args["pick_y_mm"]],
            "place_xy_mm": [args["place_x_mm"], args["place_y_mm"]],
            "achieved": kinematics.fk_ticks(new_ticks),
            "elapsed_s": 1.2,
        }, 1.2, False, False, False
    if ctx.bus is None:
        return {"ok": False, "error": "pick_and_place_xy 需要已连接机械臂或启用仿真试跑"}, 0.0, False, False, ctx.last_holding
    res_pp = _dp().execute_pick_and_place_xy(
        ctx.bus,
        curr_ticks,
        pick_x_mm=float(args["pick_x_mm"]),
        pick_y_mm=float(args["pick_y_mm"]),
        place_x_mm=float(args["place_x_mm"]),
        place_y_mm=float(args["place_y_mm"]),
        surface_z_mm=surface_z_val,
        table_plane=ctx.table_plane,
        object_height_mm=obj_h,
        object_width_mm=obj_w,
        place_height_mm=place_h,
        place_z_mm=float(args["place_z_mm"]) if args.get("place_z_mm") is not None else None,
        roll_deg=resolve_default_grasp_roll(ctx, args, curr_ticks),
        scan_ticks=ctx.scan_ticks_map,
        abort_fn=ctx.abort_fn(),
    )
    ctx.last_blocked = bool(res_pp.get("blocked", False))
    if res_pp.get("ok"):
        ctx.ever_held = True
        ctx.placed_ok = True
        ctx.close_commanded = False
        ctx.last_holding = False
        ctx.held_object_width_mm = None
        ctx.held_object_height_mm = None
        if ctx.scan_ticks_map is not None and not res_pp.get("blocked"):
            ctx.at_scan_pose = True
    else:
        ctx.close_commanded = False
        ctx.last_holding = False
        ctx.held_object_width_mm = None
        ctx.held_object_height_mm = None
    return res_pp, float(res_pp.get("elapsed_s", 0.0)), False, False, False


