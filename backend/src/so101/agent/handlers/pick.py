"""抓取执行工具：descend_and_pick（含无缝接力投放）/ pick_pixel / pick_xy。"""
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
    _extract_place_axis_uv,
    _fuse_homography_object_size,
    _is_depth_height_plausible,
    _is_off_center_grasp,
    _record_held_axis_from_grasp,
    _refine_container_place_xy_from_3d,
    _resolve_auto_grasp_roll,
    _resolve_auto_place_roll,
    _workspace_reach_error,
    resolve_default_grasp_roll,
)
from so101.agent.state import state
from so101.agent.tool_registry import ToolReturn, tool_registry
from so101.domain.handeye import eval_table_z
from so101.domain.vision import correct_ray_height_parallax, norm_pixel_to_robot_xyz
from so101.motion.calibrated_pick import compute_fixed_jaw_clearance_mm


@tool_registry.register("descend_and_pick", category="calibrated", requires_empty_gripper=True)
def handle_descend_and_pick(ctx: SessionContext, args: dict[str, Any], curr_ticks: dict[int, int]) -> ToolReturn:
    curr_pose = kinematics.fk_ticks(curr_ticks)
    if ctx.dry_arm is None and ctx.hover_incomplete_error:
        ctx.metrics.guardrail_blocks += 1
        return {
            "ok": False,
            "guardrail_blocked": True,
            "blocked": True,
            "holding": False,
            "error": ctx.hover_incomplete_error,
            "reason": ctx.hover_incomplete_error,
            "achieved": curr_pose,
        }, 0.0, False, True, False
    surface_z_val = float(ctx.surface_z_mm) if ctx.surface_z_mm is not None else 0.0
    obj_h = float(args.get("object_height_mm", 25.0))
    eff_obj_h = obj_h
    auto_lowered_h: float | None = None
    depth_guarded_h: float | None = None
    depth_h_ref = ctx.depth_measured_height_mm
    ctx.depth_measured_height_mm = None
    # 若上步已通过 D405 双目深度可靠实测物体高度，且未处于抓空降深重试，同时防御 VLM 大幅估高与大幅估低
    if (
        depth_h_ref is not None
        and ctx.consecutive_empty_grasps == 0
        and (
            eff_obj_h > depth_h_ref * 1.35 + 5.0
            or eff_obj_h < depth_h_ref * 0.65 - 5.0
        )
    ):
        eff_obj_h = round(depth_h_ref, 1)
        depth_guarded_h = eff_obj_h
    # 纯单目回退：若上步通过标定单应矩阵实测物理尺寸，防止下探时 VLM 再次大幅估高导致擦顶
    elif (
        ctx.size_measured_by_homography
        and ctx.held_object_height_mm is not None
        and eff_obj_h > ctx.held_object_height_mm * 1.45 + 6.0
    ):
        eff_obj_h = round(ctx.held_object_height_mm, 1)
        auto_lowered_h = eff_obj_h
    # 抓空自动降深兜底：若上次未触桌抓空且本步仍重复偏高估算高度，自动降深（最低可降至 6mm 触发贴桌抓取），防指尖反复擦顶
    if (
        ctx.consecutive_empty_grasps >= 1
        and not ctx.last_descent_contact
        and ctx.last_grasp_height_mm is not None
        and eff_obj_h >= max(16.0, ctx.last_grasp_height_mm - 3.0)
    ):
        eff_obj_h = max(6.0, round(min(eff_obj_h, ctx.last_grasp_height_mm) * 0.62, 1))
        auto_lowered_h = eff_obj_h
    hover_ref_meta = ctx.hover_3d_refinement
    ctx.hover_3d_refinement = None
    if args.get("roll_deg") is not None:
        roll_opt = float(args["roll_deg"])
    elif isinstance(hover_ref_meta, dict) and hover_ref_meta.get("recommended_roll_deg") is not None:
        roll_opt = float(hover_ref_meta["recommended_roll_deg"])
    else:
        roll_opt = None
    place_h_opt = float(args["place_height_mm"]) if args.get("place_height_mm") is not None else None
    hover_tgt_xy = ctx.last_hover_target_xy
    ctx.last_hover_target_xy = None
    hover_table_z = ctx.hover_table_z_mm
    ctx.hover_table_z_mm = None
    # 物体真实中心与实测外缘（悬停/扫描阶段由单应/3D 贴边伺服写入；move_relative 微调后会清空避免拿旧坐标反拉）
    obj_center_xy = ctx.hover_obj_center_xy_mm
    ctx.hover_obj_center_xy_mm = None
    jaw_edges_xy = ctx.hover_jaw_edges_xy_mm
    ctx.hover_jaw_edges_xy_mm = None
    if args.get("place_u") is not None and args.get("place_v") is not None:
        new_pu = round(float(args["place_u"]), 1)
        new_pv = round(float(args["place_v"]), 1)
        prev_uv = ctx.saved_place_uv
        ctx.saved_place_uv = (new_pu, new_pv)
        if args.get("place_target_height_mm") is not None:
            ctx.saved_place_target_height_mm = round(float(args["place_target_height_mm"]), 1)
        elif prev_uv is not None and (abs(prev_uv[0] - new_pu) > 45.0 or abs(prev_uv[1] - new_pv) > 45.0):
            ctx.saved_place_target_height_mm = None
        if _extract_place_axis_uv(args) is not None:
            ctx.saved_place_axis_uv = _extract_place_axis_uv(args)
        elif prev_uv is not None and (abs(prev_uv[0] - new_pu) > 45.0 or abs(prev_uv[1] - new_pv) > 45.0):
            ctx.saved_place_axis_uv = None
        pref_cur = ctx._place_prefetch
        if isinstance(pref_cur, dict) and (
            abs(float(pref_cur["u0"]) - new_pu) > 45.0 or abs(float(pref_cur["v0"]) - new_pv) > 45.0
        ):
            ctx._place_prefetch = None
    elif _extract_place_axis_uv(args) is not None:
        ctx.saved_place_axis_uv = _extract_place_axis_uv(args)
    can_chain_place = bool(
        place_h_opt is not None
        and ctx.saved_place_uv is not None
        and ctx.handeye_calib is not None
    )
    abort_ev = ctx.abort_event or state.abort_event
    ctx.at_scan_pose = False
    ctx.placed_ok = False
    if ctx.dry_arm is not None:
        ctx.ever_held = True
        ctx.last_blocked = False
        _record_held_axis_from_grasp(ctx, ctx.read_ticks_now(), hover_ref_meta=hover_ref_meta)
        if can_chain_place:
            assert ctx.saved_place_uv is not None and ctx.handeye_calib is not None and place_h_opt is not None
            u_pl, v_pl = ctx.saved_place_uv
            dx, dy, local_z = norm_pixel_to_robot_xyz(ctx.handeye_calib, u_pl, v_pl)
            dry_place_target_h = float(
                args.get("place_target_height_mm")
                if args.get("place_target_height_mm") is not None
                else (ctx.saved_place_target_height_mm or 0.0)
            )
            dry_place_roll, dry_tip_drop, dry_place_align = _resolve_auto_place_roll(
                ctx,
                args,
                place_x_mm=dx,
                place_y_mm=dy,
                place_z_mm=local_z + float(place_h_opt),
                place_target_height_mm=dry_place_target_h,
                curr_ticks=ctx.read_ticks_now(),
            )
            ctx.placed_ok = True
            ctx.close_commanded = False
            ctx.last_holding = False
            ctx.clear_held_object_state()
            ctx.saved_place_axis_uv = None
            new_ticks = ctx.read_ticks_now()
            out_dp_dry: dict[str, Any] = {
                "ok": True,
                "dry_run": True,
                "holding": False,
                "placed": True,
                "chained_place": True,
                "object_height_mm": obj_h,
                "pixel_uv": [u_pl, v_pl],
                "placed_xy_mm": [dx, dy],
                "local_table_z_mm": local_z,
                "achieved": kinematics.fk_ticks(new_ticks),
                "elapsed_s": 1.6,
            }
            if dry_place_align is not None:
                out_dp_dry["place_align"] = dry_place_align
                if dry_place_roll is not None:
                    out_dp_dry["roll_deg"] = dry_place_roll
                if dry_tip_drop > 0.0:
                    out_dp_dry["shaft_tip_drop_mm"] = dry_tip_drop
            return out_dp_dry, 1.6, False, False, False
        ctx.close_commanded = True
        ctx.last_holding = True
        new_ticks = ctx.read_ticks_now()
        return {
            "ok": True,
            "dry_run": True,
            "holding": True,
            "object_height_mm": obj_h,
            "achieved": kinematics.fk_ticks(new_ticks),
            "elapsed_s": 0.9,
        }, 0.9, False, False, True
    if ctx.bus is None:
        return {"ok": False, "error": "descend_and_pick 需要已连接机械臂"}, 0.0, False, False, ctx.last_holding
    # 抓放无缝接力时一次直爬至容器口沿+悬垂+桌面坡差安全净空高度，避免先停在低位再二次爬升导致明显停顿
    chain_lift_clearance = 95.0
    pre_depth_rim_meta: dict[str, Any] | None = None
    if can_chain_place and place_h_opt is not None and ctx.saved_place_uv is not None and ctx.handeye_calib is not None:
        est_w = float(ctx.held_object_width_mm or 25.0)
        est_prot = max(15.0, est_w * 0.50, eff_obj_h * 0.58)
        pre_eff_place_h = float(place_h_opt)
        u_pre, v_pre = ctx.saved_place_uv
        if ctx.scan_depth_frame is not None and ctx.dry_arm is None:
            pre_depth_rim_meta = _dp().measure_container_rim_3d(ctx.scan_depth_frame, ctx.handeye_calib, u_pre, v_pre)
            if pre_depth_rim_meta.get("reliable") and pre_depth_rim_meta.get("is_elevated"):
                rim_h_pre = float(pre_depth_rim_meta["rim_height_mm"])
                min_safe_drop_pre = round(rim_h_pre + max(15.0, min(35.0, est_w * 0.45)), 1)
                if pre_eff_place_h < min_safe_drop_pre:
                    pre_eff_place_h = min_safe_drop_pre
        dx_pre, dy_pre, local_z_pl_pre = norm_pixel_to_robot_xyz(ctx.handeye_calib, u_pre, v_pre)
        pre_corridor_obs = 0.0
        if ctx.elevation_map is not None:
            try:
                pre_corridor_obs = float(
                    ctx.elevation_map.query_corridor_max_z(
                        (curr_pose["x_mm"], curr_pose["y_mm"]),
                        (dx_pre, dy_pre),
                        half_width_mm=max(36.0, est_w * 0.65 + 14.0),
                    )
                )
            except Exception:
                pre_corridor_obs = 0.0
        corridor_clear_pre = (pre_corridor_obs + est_prot + 24.0) if pre_corridor_obs > 15.0 else 0.0
        local_z_pick_pre = (
            float(hover_table_z)
            if hover_table_z is not None
            else eval_table_z(ctx.table_plane, float(curr_pose["x_mm"]), float(curr_pose["y_mm"]), surface_z_val)
        )
        z_delta = max(0.0, float(local_z_pl_pre) - local_z_pick_pre)
        chain_lift_clearance = min(
            195.0,
            max(95.0, pre_eff_place_h + est_prot + z_delta + 55.0, corridor_clear_pre + z_delta),
        )
    dp_fn = _dp().execute_descend_and_pick
    dp_kwargs = dict(
        surface_z_mm=surface_z_val,
        table_plane=ctx.table_plane,
        object_height_mm=eff_obj_h,
        object_width_mm=ctx.held_object_width_mm,
        roll_deg=roll_opt,
        lift_clearance_mm=chain_lift_clearance,
        settle_after_lift_s=0.0 if can_chain_place else 0.14,
        target_xy_mm=hover_tgt_xy,
        max_target_xy_shift_mm=38.0 if hover_ref_meta is not None else 18.0,
        min_table_z_mm=hover_table_z,
        fast_approach=bool(args.get("_fast_approach") or (depth_h_ref is not None)),
        object_center_xy_mm=obj_center_xy,
        object_jaw_edges_xy_mm=jaw_edges_xy,
        empty_return_scan_ticks=ctx.scan_ticks_map,
        abort_fn=abort_ev.is_set,
    )
    if can_chain_place:
        try:
            res_dp = dp_fn(ctx.bus, curr_ticks, skip_lift_for_chained_place=True, **dp_kwargs)
        except TypeError:
            res_dp = dp_fn(ctx.bus, curr_ticks, **dp_kwargs)
    else:
        res_dp = dp_fn(ctx.bus, curr_ticks, **dp_kwargs)
    if auto_lowered_h is not None:
        res_dp["auto_lowered_object_height_mm"] = auto_lowered_h
    if depth_guarded_h is not None:
        res_dp["depth_guarded_object_height_mm"] = depth_guarded_h
    ctx.last_holding = bool(res_dp.get("holding", False))
    ctx.close_commanded = ctx.last_holding
    if ctx.last_holding and res_dp.get("gripper_tick") is not None:
        # 夹稳后用 6 号舵机实时编码器实测宽度覆盖 VLM 预估宽度，消除放置补偿的估算偏差
        ctx.held_object_width_mm = kinematics.estimate_jaw_opening_mm(float(res_dp["gripper_tick"]))
        ctx.held_object_height_mm = eff_obj_h
        _record_held_axis_from_grasp(ctx, ctx.read_ticks_now(), hover_ref_meta=hover_ref_meta)
        ctx.consecutive_empty_grasps = 0
        ctx.last_grasp_height_mm = None
        ctx.last_descent_contact = False
    elif not ctx.last_holding:
        # 抓空重试若未重新 hover_pixel，保留已测物宽以维持自适应预张口，仅清高度避免干扰自动降深逻辑
        ctx.held_object_height_mm = None
        if not res_dp.get("aborted") and not res_dp.get("unreachable"):
            ctx.consecutive_empty_grasps += 1
            ctx.last_grasp_height_mm = eff_obj_h
            ctx.last_descent_contact = bool(res_dp.get("descent_contact", False))
            if res_dp.get("returned_to_scan"):
                # 空爪已迅速回到初始扫描位：清空旧悬停态并标记 at_scan_pose=True，下一步立即以最新全景图继续抓取
                ctx.clear_hover_state()
                ctx.size_measured_by_homography = False
                ctx.at_scan_pose = True
            else:
                # 未回到扫描位时保留原标定悬停 XY 与外缘约束，避免原地重抓因轻微机械欠程累积漂移
                if hover_tgt_xy is not None:
                    ctx.last_hover_target_xy = hover_tgt_xy
                if hover_table_z is not None:
                    ctx.hover_table_z_mm = hover_table_z
                if obj_center_xy is not None:
                    ctx.hover_obj_center_xy_mm = obj_center_xy
                if jaw_edges_xy is not None:
                    ctx.hover_jaw_edges_xy_mm = jaw_edges_xy
    ctx.ever_held = ctx.ever_held or ctx.last_holding
    ctx.last_blocked = bool(res_dp.get("blocked", False))
    total_elapsed = float(res_dp.get("elapsed_s", 0.0))

    deferred_lift = bool(res_dp.get("deferred_lift_for_place") and ctx.last_holding and not res_dp.get("aborted"))
    post_pick_contact_t = res_dp.get("contact_tick")
    post_pick_goal_t = res_dp.get("gripper_goal_tick")

    def _verify_holding_mid_lift() -> tuple[bool, int | None, int | None]:
        """连续抬升离地瞬间在线复核持物并保压：不减速、不刹停，发现滑落立刻终止横飞投放。"""
        assert ctx.bus is not None
        try:
            r6 = ctx.bus.read_status(6)
        except Exception:
            return True, res_dp.get("gripper_tick"), res_dp.get("gripper_load")
        if getattr(r6, "error", None) or r6.position is None:
            return True, res_dp.get("gripper_tick"), res_dp.get("gripper_load")
        pos_val = int(r6.position)
        raw_load = getattr(r6, "load", None)
        load_val: int | None = None
        if isinstance(raw_load, (int, float)) and not isinstance(raw_load, bool):
            lv = int(raw_load)
            load_val = (lv & 0x03FF) if lv >= 1024 else abs(lv)
        reached_unloaded_goal = False
        if isinstance(post_pick_contact_t, int) and isinstance(post_pick_goal_t, int):
            close_t = kinematics.gripper_close_tick()
            open_t = kinematics.gripper_open_tick()
            close_dir = 1 if close_t > open_t else -1
            if (post_pick_goal_t - post_pick_contact_t) * close_dir > 8:
                reached_unloaded_goal = (
                    (pos_val - post_pick_contact_t) * close_dir > 8
                    and (pos_val - post_pick_goal_t) * close_dir >= -8
                    and load_val is not None
                    and load_val < kinematics.GRIPPER_LIGHT_CONTACT_LOAD
                )
        ok_hold = (not reached_unloaded_goal) and kinematics.is_gripper_holding(pos_val, load=load_val)
        if ok_hold and load_val is not None:
            try:
                from so101.motion.gripper import GRIPPER_GRIP_LOAD_MIN, maintain_grip_force_step
                if load_val < GRIPPER_GRIP_LOAD_MIN:
                    g_pos_re, _ = maintain_grip_force_step(
                        ctx.bus, current_goal=post_pick_goal_t if isinstance(post_pick_goal_t, int) else None
                    )
                    if g_pos_re is not None:
                        pos_val = g_pos_re
            except Exception:
                pass
        return ok_hold, pos_val, load_val

    def _finish_deferred_lift_fallback() -> None:
        """若接力投放未进入连续轨迹（如目标不可达或急停），兜底垂直抬离桌面并更新遥测，绝不把物体留在桌面。"""
        nonlocal total_elapsed, deferred_lift
        if not deferred_lift or ctx.bus is None or abort_ev.is_set():
            return
        deferred_lift = False
        try:
            from so101.motion import calibrated_pick as _cp_mod
            t_cur = ctx.read_ticks_now()
            p_cur = kinematics.fk_ticks(t_cur)
            xy_def = res_dp.get("deferred_pick_xy_mm")
            lx = float(xy_def[0]) if isinstance(xy_def, (list, tuple)) and len(xy_def) == 2 else float(p_cur["x_mm"])
            ly = float(xy_def[1]) if isinstance(xy_def, (list, tuple)) and len(xy_def) == 2 else float(p_cur["y_mm"])
            lz = float(res_dp.get("deferred_lift_z_mm") or max(float(p_cur["z_mm"]) + 75.0, surface_z_val + 95.0))
            lp = float(res_dp.get("deferred_lift_pitch_deg") or 85.0)
            lr = float(res_dp.get("deferred_lift_roll_deg") or p_cur["roll_deg"])
            t_up, dt_up, ab_up, _, _ = _cp_mod._move_cartesian_linear(
                ctx.bus,
                t_cur,
                tx=lx,
                ty=ly,
                tz=lz,
                pitch_deg=lp,
                roll_deg=lr,
                keep_grip=True,
                abort=abort_ev.is_set,
                timeout_s=5.0,
                settle_after_s=0.06,
                max_speed_rad_s=2.35,
                enable_gravity_trim=False,
                maintain_grip=True,
            )
            total_elapsed = round(total_elapsed + float(dt_up), 2)
            res_dp["elapsed_s"] = total_elapsed
            res_dp["achieved"] = kinematics.fk_ticks(t_up)
            res_dp["joints_deg"] = kinematics.joints_deg_from_ticks(t_up)
            if not ab_up:
                ok_v, tick_v, load_v = _verify_holding_mid_lift()
                if not ok_v:
                    ctx.last_holding = False
                    ctx.close_commanded = False
                    res_dp["ok"] = False
                    res_dp["holding"] = False
                    res_dp["slipped_after_lift"] = True
                    res_dp["reason"] = "抬升中物体滑落，需重新对准抓取"
                    if tick_v is not None:
                        res_dp["gripper_tick"] = tick_v
                        res_dp["gripper_pct"] = kinematics.gripper_tick_to_pct(tick_v)
                    if load_v is not None:
                        res_dp["gripper_load"] = load_v
        except Exception:
            pass

    # 抓放无缝接力：闭爪后零等待直接起飞进入「垂直离地复核 → 越障爬升 → 高空横飞转腕 → 垂直落框」单条连续轨迹！
    if can_chain_place and ctx.last_holding and not res_dp.get("aborted") and not abort_ev.is_set():
        assert ctx.saved_place_uv is not None and ctx.handeye_calib is not None and place_h_opt is not None
        u_init, v_init = ctx.saved_place_uv
        u_use, v_use = u_init, v_init
        eff_w_est = float(ctx.held_object_width_mm or 30.0)
        active_instr = ctx.active_instruction or ctx.spec.instruction
        is_container_instr = bool(_CONTAINER_INSTR_RE.search(active_instr))
        if args.get("place_target_height_mm") is not None:
            place_target_h = float(args["place_target_height_mm"])
        elif ctx.saved_place_target_height_mm is not None:
            place_target_h = float(ctx.saved_place_target_height_mm)
        elif is_container_instr and place_h_opt >= 65.0:
            # 兜底：若模型未显式传 place_target_height_mm，按释放指尖高度扣除被夹物突出高度反推容器口沿高度
            place_target_h = round(max(0.0, place_h_opt - max(25.0, eff_w_est * 0.55)), 1)
        else:
            place_target_h = 0.0

        depth_rim_meta: dict[str, Any] | None = pre_depth_rim_meta
        eff_place_h_chain = float(place_h_opt)
        if depth_rim_meta is None and ctx.scan_depth_frame is not None and ctx.dry_arm is None:
            depth_rim_meta = _dp().measure_container_rim_3d(ctx.scan_depth_frame, ctx.handeye_calib, u_init, v_init)
        rim_elevated_chain = False
        if depth_rim_meta is not None and depth_rim_meta.get("reliable"):
            if depth_rim_meta.get("is_elevated"):
                rim_elevated_chain = True
                rim_h = float(depth_rim_meta["rim_height_mm"])
                explicit_target_h = (
                    args.get("place_target_height_mm") is not None
                    or ctx.saved_place_target_height_mm is not None
                )
                if not explicit_target_h:
                    place_target_h = max(place_target_h, rim_h) if is_container_instr else rim_h
                elif float(depth_rim_meta.get("valid_ratio", 0.0)) >= 0.45:
                    # 上调口沿高度始终安全（防撞高筐沿）；下调仅允许小幅修正（<=20mm）或仍处于高容器合理区间（>=55mm 且 >=0.55x），
                    # 严禁镂空筐内底深度把 80mm 框口腰斩成 35mm 导致夹爪探入筐内撞壁。
                    if (
                        rim_h >= place_target_h
                        or (place_target_h - rim_h) <= 20.0
                        or (rim_h >= 55.0 and rim_h >= place_target_h * 0.55)
                    ):
                        place_target_h = rim_h
                min_safe_drop = round(place_target_h + max(15.0, min(35.0, eff_w_est * 0.45)), 1)
                if eff_place_h_chain < min_safe_drop:
                    eff_place_h_chain = min_safe_drop
            elif not is_container_instr and float(depth_rim_meta.get("valid_ratio", 0.0)) >= 0.55:
                place_target_h = 0.0
        if (
            _WALLED_CONTAINER_RE.search(active_instr)
            and not _COVER_OR_STACK_RE.search(active_instr)
            and place_target_h < 38.0
        ):
            place_target_h = 38.0
            min_walled_drop = round(place_target_h + max(18.0, min(35.0, eff_w_est * 0.45)), 1)
            if eff_place_h_chain < min_walled_drop:
                eff_place_h_chain = min_walled_drop

        # 非阻塞检查精读是否已就绪；若尚未完成不原地发呆，立即向初估点起飞，高空抵达后再收口精读结果
        ready_now, refine_meta = ctx.peek_place_pixel(u_init, v_init, target_height_mm=place_target_h)
        refine_cb: Callable[[], tuple[float, float, dict[str, Any] | None] | None] | None = None
        if ready_now and isinstance(refine_meta, dict) and refine_meta.get("ok"):
            u_use = float(refine_meta["u"])
            v_use = float(refine_meta["v"])
        elif not ready_now and ctx.dry_arm is None and ctx.scan_raw_primary and ctx.refine_pixel_fn is not None:
            # 若尚未触发预取（如 descend_and_pick 才传 place_u/v），立即后台启动与飞行并行
            if ctx._place_prefetch is None:
                ctx.start_place_prefetch(
                    u_init, v_init, str(args.get("why") or ""), target_height_mm=place_target_h
                )
            calib_ref = ctx.handeye_calib

            def _late_refine_cb() -> tuple[float, float, dict[str, Any] | None] | None:
                late_res = ctx.resolve_place_pixel(
                    u_init,
                    v_init,
                    str(args.get("why") or ""),
                    target_height_mm=place_target_h,
                    max_wait_s=0.55,
                )
                if isinstance(late_res, dict) and late_res.get("ok"):
                    lu, lv = float(late_res["u"]), float(late_res["v"])
                    r_dx, r_dy, r_lz = norm_pixel_to_robot_xyz(calib_ref, lu, lv)
                    c_dx, c_dy, c_par = correct_ray_height_parallax(
                        calib_ref, r_dx, r_dy, r_lz, object_center_height_mm=place_target_h
                    )
                    c_dx, c_dy, c_3d = _refine_container_place_xy_from_3d(
                        c_dx,
                        c_dy,
                        depth_rim_meta,
                        calib_ref,
                        is_container_target=bool(is_container_instr or place_target_h >= 20.0),
                    )
                    if _workspace_reach_error(c_dx, c_dy) is None:
                        late_res["_parallax"] = c_par
                        if c_3d is not None:
                            late_res["_center_3d"] = c_3d
                        return c_dx, c_dy, late_res
                return None

            refine_cb = _late_refine_cb

        if not abort_ev.is_set():
            raw_dx, raw_dy, local_z_pl = norm_pixel_to_robot_xyz(ctx.handeye_calib, u_use, v_use)
            dx, dy, place_parallax = correct_ray_height_parallax(
                ctx.handeye_calib,
                raw_dx,
                raw_dy,
                local_z_pl,
                object_center_height_mm=place_target_h,
            )
            dx, dy, place_center_3d_meta = _refine_container_place_xy_from_3d(
                dx,
                dy,
                depth_rim_meta,
                ctx.handeye_calib,
                is_container_target=bool(is_container_instr or place_target_h >= 20.0),
            )
            # 当 D405 已完整锁定双侧容器口沿 3D 中心时，无需在容器上方空中刹停等待 2D 精读回调，直接走单次融合投放轨
            if isinstance(place_center_3d_meta, dict) and place_center_3d_meta.get("mode") == "rim_center_3d":
                refine_cb = None
            if _workspace_reach_error(dx, dy) is None:
                post_pick_ticks = ctx.read_ticks_now()
                fuse_scan = ctx.scan_ticks_map if ctx.next_subtask_needs_rescan else None
                chain_cur_pose = kinematics.fk_ticks(post_pick_ticks)
                chain_corridor_obs = 0.0
                if ctx.elevation_map is not None:
                    try:
                        chain_corridor_obs = float(
                            ctx.elevation_map.query_corridor_max_z(
                                (chain_cur_pose["x_mm"], chain_cur_pose["y_mm"]),
                                (dx, dy),
                                half_width_mm=max(36.0, eff_w_est * 0.65 + 14.0),
                            )
                        )
                    except Exception:
                        chain_corridor_obs = 0.0
                chain_place_roll, chain_tip_drop, chain_place_align = _resolve_auto_place_roll(
                    ctx,
                    args,
                    place_x_mm=dx,
                    place_y_mm=dy,
                    place_z_mm=local_z_pl + eff_place_h_chain,
                    place_target_height_mm=place_target_h,
                    curr_ticks=post_pick_ticks,
                )
                pl_fn = _dp().execute_place_xy
                pl_kwargs = dict(
                    place_x_mm=dx,
                    place_y_mm=dy,
                    surface_z_mm=surface_z_val,
                    table_plane=ctx.table_plane,
                    place_height_mm=eff_place_h_chain,
                    held_width_mm=ctx.held_object_width_mm,
                    held_height_mm=ctx.held_object_height_mm,
                    shaft_tip_drop_mm=chain_tip_drop,
                    target_height_mm=place_target_h,
                    roll_deg=chain_place_roll,
                    abort_fn=abort_ev.is_set,
                    refine_xy_callback=refine_cb,
                    post_release_scan_ticks=fuse_scan,
                    corridor_obstacle_z_mm=chain_corridor_obs if chain_corridor_obs > 15.0 else None,
                )
                if deferred_lift:
                    try:
                        res_pl = pl_fn(
                            ctx.bus,
                            post_pick_ticks,
                            post_pick_verify_fn=_verify_holding_mid_lift,
                            slip_return_scan_ticks=ctx.scan_ticks_map,
                            **pl_kwargs,
                        )
                        if not res_pl.get("unreachable"):
                            deferred_lift = False
                    except TypeError:
                        _finish_deferred_lift_fallback()
                        if not ctx.last_holding:
                            return res_dp, total_elapsed, False, False, False
                        post_pick_ticks = ctx.read_ticks_now()
                        res_pl = pl_fn(ctx.bus, post_pick_ticks, **pl_kwargs)
                else:
                    res_pl = pl_fn(ctx.bus, post_pick_ticks, **pl_kwargs)
                if deferred_lift and res_pl.get("unreachable"):
                    _finish_deferred_lift_fallback()
                    res_pl["achieved"] = res_dp.get("achieved", res_pl.get("achieved"))
                    res_pl["holding"] = ctx.last_holding
                if chain_place_align is not None:
                    res_pl["place_align"] = chain_place_align
                if chain_corridor_obs > 15.0:
                    res_pl["corridor_obstacle_z_mm"] = chain_corridor_obs
                if place_center_3d_meta is not None:
                    res_pl["place_center_3d"] = place_center_3d_meta
                late_meta = res_pl.pop("_late_refine_meta", None)
                if isinstance(late_meta, dict) and late_meta.get("ok"):
                    refine_meta = late_meta
                    u_use = float(late_meta["u"])
                    v_use = float(late_meta["v"])
                    if "_parallax" in late_meta:
                        place_parallax = late_meta.pop("_parallax")
                total_elapsed = round(total_elapsed + float(res_pl.get("elapsed_s", 0.0)), 2)
                res_pl["chained_place"] = True
                res_pl["pick_grasp_z_mm"] = res_dp.get("grasp_z_mm")
                # 独立键名保存抓取段自身遥测，避免覆盖 place 段的同名字段造成日志串台
                res_pl["pick_local_table_z_mm"] = res_dp.get("local_table_z_mm")
                res_pl["pick_descent_start_z_mm"] = res_dp.get("descent_start_z_mm")
                res_pl["pick_descent_final_z_mm"] = res_dp.get("descent_final_z_mm")
                res_pl["pick_descent_shortfall_mm"] = res_dp.get("descent_shortfall_mm")
                res_pl["pick_descent_stop_reason"] = res_dp.get("descent_stop_reason")
                res_pl["pick_gripper_tick"] = res_dp.get("gripper_tick")
                res_pl["pixel_uv"] = [round(u_use, 1), round(v_use, 1)]
                res_pl["place_target_height_mm"] = round(place_target_h, 1)
                res_pl["place_parallax_shift_mm"] = [place_parallax[0], place_parallax[1]]
                if depth_rim_meta is not None:
                    res_pl["depth_rim_3d"] = depth_rim_meta
                res_pl["elapsed_s"] = total_elapsed
                if res_pl.get("ok"):
                    res_pl["reason"] = "已完成抓取并投放至目标位置"
                if isinstance(refine_meta, dict) and refine_meta.get("ok"):
                    res_pl["initial_uv"] = [round(u_init, 1), round(v_init, 1)]
                    res_pl["refine_delta_uv"] = [round(u_use - u_init, 1), round(v_use - v_init, 1)]
                    res_pl["refine_status"] = str(refine_meta.get("status") or "ok")
                    res_pl["refine_latency_ms"] = int(refine_meta.get("latency_ms", 0))
                    res_pl["refine_wait_ms"] = int(refine_meta.get("wait_ms", 0))
                    res_pl["refine_prefetched"] = bool(refine_meta.get("prefetched", False))
                    if refine_meta.get("why"):
                        res_pl["refine_why"] = str(refine_meta["why"])
                elif isinstance(refine_meta, dict):
                    res_pl["refine_status"] = str(refine_meta.get("status") or "fallback")
                    res_pl["refine_wait_ms"] = int(refine_meta.get("wait_ms", 0))
                    if refine_meta.get("latency_ms") is not None:
                        res_pl["refine_latency_ms"] = int(refine_meta["latency_ms"])
                if res_pl.get("ok"):
                    ctx.last_blocked = bool(res_pl.get("blocked", False))
                    ctx.placed_ok = True
                    ctx.close_commanded = False
                    ctx.last_holding = False
                    ctx.clear_held_object_state()
                    ctx.saved_place_axis_uv = None
                    if res_pl.get("at_scan_pose"):
                        ctx.at_scan_pose = True
                        ctx.has_initial_empty_scan = True
                elif res_pl.get("slipped_after_lift"):
                    ctx.last_holding = False
                    ctx.close_commanded = False
                    ctx.held_object_height_mm = None
                    ctx.consecutive_empty_grasps += 1
                    ctx.last_grasp_height_mm = eff_obj_h
                    ctx.last_descent_contact = bool(res_dp.get("descent_contact", False))
                    if res_pl.get("returned_to_scan"):
                        ctx.clear_hover_state()
                        ctx.size_measured_by_homography = False
                        ctx.at_scan_pose = True
                else:
                    ctx.last_blocked = ctx.last_blocked or bool(res_pl.get("blocked", False))
                    ctx.last_holding = bool(res_pl.get("holding", True))
                    ctx.close_commanded = ctx.last_holding
                return res_pl, total_elapsed, False, False, ctx.last_holding

    if deferred_lift:
        _finish_deferred_lift_fallback()
    return res_dp, total_elapsed, False, False, ctx.last_holding


@tool_registry.register("pick_pixel", category="calibrated", requires_empty_gripper=True)
def handle_pick_pixel(ctx: SessionContext, args: dict[str, Any], curr_ticks: dict[int, int]) -> ToolReturn:
    curr_pose = kinematics.fk_ticks(curr_ticks)
    if ctx.handeye_calib is None:
        return {"ok": False, "error": "尚未完成手眼标定，无法将像素坐标转为机械臂坐标"}, 0.0, False, False, ctx.last_holding
    if ctx.dry_arm is None and not ctx.at_scan_pose and not ctx.has_initial_empty_scan:
        ctx.metrics.guardrail_blocks += 1
        return {
            "ok": False,
            "guardrail_blocked": True,
            "error": "当前未处于标定扫描位且缺少本阶段空爪扫描图，严禁直接对非扫描位画面做单应投影！请先调用 `scan_tabletop` 回到标定扫描位后再调用 `pick_pixel`。",
            "achieved": curr_pose,
        }, 0.0, False, False, ctx.last_holding
    obj_h = float(args.get("object_height_mm", 25.0))
    obj_w = float(args.get("object_width_mm", 25.0))
    has_axis_pp = all(args.get(k) is not None for k in ("axis_u1", "axis_v1", "axis_u2", "axis_v2"))
    explicit_off_center_pp = bool(args.get("off_center_grasp"))
    obj_w, fused_h, footprint_pp = _fuse_homography_object_size(
        ctx.handeye_calib,
        float(args["u"]),
        float(args["v"]),
        args,
        obj_w,
        obj_h,
        preserve_local_width=(has_axis_pp or explicit_off_center_pp),
    )
    if fused_h is not None:
        obj_h = fused_h
    depth_pp_meta: dict[str, Any] | None = None
    if ctx.scan_depth_frame is not None and ctx.dry_arm is None:
        depth_pp_res = _dp().measure_scan_target_3d(
            ctx.scan_depth_frame,
            ctx.handeye_calib,
            float(args["u"]),
            float(args["v"]),
            span_u_norm=args.get("span_u"),
            span_v_norm=args.get("span_v"),
        )
        depth_pp_meta = depth_pp_res
        if depth_pp_res.get("reliable"):
            d_h = float(depth_pp_res["height_mm"])
            d_w = float(depth_pp_res["width_mm"])
            vlm_pp_h = float(args["object_height_mm"]) if args.get("object_height_mm") is not None else None
            if not _is_depth_height_plausible(d_h, footprint_pp, vlm_pp_h):
                depth_pp_meta = {**depth_pp_res, "reliable": False, "reason": "height_conflicts_with_footprint"}
            else:
                if footprint_pp is not None and not (has_axis_pp or explicit_off_center_pp):
                    fp_short = float(footprint_pp["short_mm"])
                    if d_w < fp_short * 0.72 and d_h > fp_short * 1.8:
                        d_w = max(d_w, fp_short * 0.90)
                obj_h = round(max(5.0, min(150.0, d_h)), 1)
                if explicit_off_center_pp:
                    if d_w < obj_w:
                        obj_w = round(max(6.0, min(100.0, d_w)), 1)
                else:
                    obj_w = round(max(6.0, min(100.0, d_w)), 1)
    raw_px, raw_py, local_z = norm_pixel_to_robot_xyz(ctx.handeye_calib, float(args["u"]), float(args["v"]))
    px, py, parallax_shift = correct_ray_height_parallax(
        ctx.handeye_calib, raw_px, raw_py, local_z, object_center_height_mm=obj_h * 0.5
    )
    reach_err = _workspace_reach_error(px, py)
    if reach_err is not None:
        return {
            "ok": False,
            "unreachable": True,
            "pixel_uv": [args["u"], args["v"]],
            "pick_xy_used_mm": [px, py],
            "error": reach_err,
            "achieved": curr_pose,
        }, 0.0, False, False, False
    roll_val, auto_roll_meta = _resolve_auto_grasp_roll(
        ctx,
        args,
        target_x_mm=px,
        target_y_mm=py,
        target_z_mm=local_z + max(55.0, obj_h + 35.0),
        center_height_mm=obj_h * 0.5,
        curr_ticks=curr_ticks,
    )
    ctx.at_scan_pose = False
    ctx.last_pick_scan_uv = (round(float(args["u"]), 1), round(float(args["v"]), 1))
    ctx.placed_ok = False
    ctx.clear_hover_state()
    ctx.last_pick_obj_xy_mm = (px, py)
    ctx.held_object_width_mm = obj_w
    if auto_roll_meta is not None and float(auto_roll_meta.get("axis_len_mm", 0.0)) >= 25.0:
        ctx.pending_pick_axis_world_xy = (
            float(auto_roll_meta["axis_dx_mm"]),
            float(auto_roll_meta["axis_dy_mm"]),
        )
        ctx.pending_pick_length_mm = float(auto_roll_meta["axis_len_mm"])
    if ctx.dry_arm is not None:
        ctx.ever_held = True
        ctx.close_commanded = True
        ctx.last_holding = True
        ctx.last_blocked = False
        new_ticks = ctx.read_ticks_now()
        _record_held_axis_from_grasp(ctx, new_ticks)
        out_pp_dry: dict[str, Any] = {
            "ok": True,
            "dry_run": True,
            "holding": True,
            "pixel_uv": [args["u"], args["v"]],
            "pick_xy_used_mm": [px, py],
            "roll_deg": roll_val,
            "local_table_z_mm": local_z,
            "achieved": kinematics.fk_ticks(new_ticks),
            "elapsed_s": 1.0,
        }
        if auto_roll_meta is not None:
            out_pp_dry["auto_roll"] = auto_roll_meta
        return out_pp_dry, 1.0, False, False, True
    if ctx.bus is None:
        return {"ok": False, "error": "pick_pixel 需要已连接机械臂"}, 0.0, False, False, ctx.last_holding
    pick_corridor_obs = 0.0
    if ctx.elevation_map is not None:
        try:
            pick_corridor_obs = float(
                ctx.elevation_map.query_corridor_max_z(
                    (curr_pose["x_mm"], curr_pose["y_mm"]), (px, py), half_width_mm=34.0
                )
            )
        except Exception:
            pick_corridor_obs = 0.0
    res_ppix = _dp().execute_pick_xy(
        ctx.bus,
        curr_ticks,
        pick_x_mm=px,
        pick_y_mm=py,
        surface_z_mm=float(ctx.surface_z_mm) if ctx.surface_z_mm is not None else 0.0,
        table_plane=ctx.table_plane,
        object_height_mm=obj_h,
        object_width_mm=obj_w,
        roll_deg=roll_val,
        corridor_obstacle_z_mm=pick_corridor_obs if pick_corridor_obs > 15.0 else None,
        abort_fn=ctx.abort_fn(),
    )
    if pick_corridor_obs > 15.0:
        res_ppix["corridor_obstacle_z_mm"] = pick_corridor_obs
    if depth_pp_meta is not None:
        res_ppix["depth_3d_measure"] = depth_pp_meta
        res_ppix["depth_measured"] = bool(depth_pp_meta.get("reliable"))
    res_ppix["pixel_uv"] = [args["u"], args["v"]]
    res_ppix["roll_deg"] = roll_val
    if auto_roll_meta is not None:
        res_ppix["auto_roll"] = auto_roll_meta
    ctx.last_holding = bool(res_ppix.get("holding", False))
    ctx.close_commanded = ctx.last_holding
    if ctx.last_holding and res_ppix.get("gripper_tick") is not None:
        ctx.held_object_width_mm = kinematics.estimate_jaw_opening_mm(float(res_ppix["gripper_tick"]))
        ctx.held_object_height_mm = obj_h
        _record_held_axis_from_grasp(ctx, ctx.read_ticks_now())
    elif not ctx.last_holding:
        ctx.clear_held_object_state()
        if (
            not res_ppix.get("aborted")
            and not res_ppix.get("unreachable")
            and ctx.scan_ticks_map is not None
            and not ctx.abort_fn()()
        ):
            ctx.consecutive_empty_grasps += 1
            ctx.clear_hover_state()
            ctx.size_measured_by_homography = False
            scan_tgt = {int(k): int(v) for k, v in ctx.scan_ticks_map.items()}
            scan_tgt[6] = int(ctx.scan_ticks_map.get(6, kinematics.gripper_close_tick()))
            _, mr_ret = _dp().safe_move_to_preset(
                ctx.bus,
                ctx.read_ticks_now(),
                scan_tgt,
                abort_fn=ctx.abort_fn(),
                enable_gravity_trim=True,
                settle_after_s=0.10,
                max_speed_rad_s=2.2,
            )
            ret_ok = (not mr_ret.aborted) and (not mr_ret.blocked)
            ctx.at_scan_pose = ret_ok
            res_ppix["elapsed_s"] = round(float(res_ppix.get("elapsed_s", 0.0)) + float(mr_ret.elapsed_s), 2)
            res_ppix["achieved"] = kinematics.fk_ticks(mr_ret.achieved_ticks)
            res_ppix["joints_deg"] = kinematics.joints_deg_from_ticks(mr_ret.achieved_ticks)
            if ret_ok:
                res_ppix["returned_to_scan"] = True
                res_ppix["at_scan_pose"] = True
                res_ppix["reason"] = "未抓到物体，已回扫描位重试"
            else:
                res_ppix["blocked"] = bool(res_ppix.get("blocked") or mr_ret.blocked)
    ctx.ever_held = ctx.ever_held or ctx.last_holding
    ctx.last_blocked = bool(res_ppix.get("blocked", False))
    return res_ppix, float(res_ppix.get("elapsed_s", 0.0)), False, False, ctx.last_holding


@tool_registry.register("pick_xy", category="calibrated", requires_empty_gripper=True)
def handle_pick_xy(ctx: SessionContext, args: dict[str, Any], curr_ticks: dict[int, int]) -> ToolReturn:
    surface_z_val = float(ctx.surface_z_mm) if ctx.surface_z_mm is not None else 0.0
    obj_h = float(args.get("object_height_mm", 25.0))
    obj_w = float(args.get("object_width_mm", 25.0))
    roll_val = resolve_default_grasp_roll(ctx, args, curr_ticks)
    ctx.at_scan_pose = False
    ctx.held_object_width_mm = obj_w
    if ctx.dry_arm is not None:
        ctx.ever_held = True
        ctx.close_commanded = True
        ctx.last_holding = True
        ctx.last_blocked = False
        new_ticks = ctx.read_ticks_now()
        return {
            "ok": True,
            "dry_run": True,
            "holding": True,
            "pick_xy_used_mm": [args["pick_x_mm"], args["pick_y_mm"]],
            "achieved": kinematics.fk_ticks(new_ticks),
            "elapsed_s": 0.9,
        }, 0.9, False, False, True
    if ctx.bus is None:
        return {"ok": False, "error": "pick_xy 需要已连接机械臂或启用仿真试跑"}, 0.0, False, False, ctx.last_holding
    res_p = _dp().execute_pick_xy(
        ctx.bus,
        curr_ticks,
        pick_x_mm=float(args["pick_x_mm"]),
        pick_y_mm=float(args["pick_y_mm"]),
        surface_z_mm=surface_z_val,
        table_plane=ctx.table_plane,
        object_height_mm=obj_h,
        object_width_mm=obj_w,
        roll_deg=roll_val,
        abort_fn=ctx.abort_fn(),
    )
    ctx.last_holding = bool(res_p.get("holding", False))
    ctx.close_commanded = ctx.last_holding
    if ctx.last_holding and res_p.get("gripper_tick") is not None:
        ctx.held_object_width_mm = kinematics.estimate_jaw_opening_mm(float(res_p["gripper_tick"]))
        ctx.held_object_height_mm = obj_h
    elif not ctx.last_holding:
        ctx.held_object_width_mm = None
        ctx.held_object_height_mm = None
    ctx.ever_held = ctx.ever_held or ctx.last_holding
    ctx.last_blocked = bool(res_p.get("blocked", False))
    return res_p, float(res_p.get("elapsed_s", 0.0)), False, False, ctx.last_holding


