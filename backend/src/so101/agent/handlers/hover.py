"""标定悬停对准与 D405 悬停 3D 精伺服/自动垂降工具：hover_pixel。"""
from __future__ import annotations

import logging
import math
import time
from typing import Any

from so101 import kinematics
from so101.agent.context import SessionContext
from so101.agent.handlers.helpers import (
    _CONTAINER_INSTR_RE,
    _COVER_OR_STACK_RE,
    _dp,
    _extract_place_axis_uv,
    _fuse_homography_object_size,
    _is_depth_height_plausible,
    _is_off_center_grasp,
    _resolve_auto_grasp_roll,
    _workspace_reach_error,
)
from so101.agent.tool_registry import ToolReturn, tool_registry
from so101.domain.vision import correct_ray_height_parallax, norm_pixel_to_robot_xyz
from so101.motion.calibrated_pick import compute_fixed_jaw_clearance_mm

logger = logging.getLogger(__name__)


@tool_registry.register("hover_pixel", category="calibrated", requires_empty_gripper=True)
def handle_hover_pixel(ctx: SessionContext, args: dict[str, Any], curr_ticks: dict[int, int]) -> ToolReturn:
    curr_pose = kinematics.fk_ticks(curr_ticks)
    if ctx.handeye_calib is None:
        return {"ok": False, "error": "尚未完成手眼标定，无法将像素坐标转为机械臂坐标"}, 0.0, False, False, ctx.last_holding
    if ctx.dry_arm is None and not ctx.at_scan_pose and not ctx.has_initial_empty_scan:
        ctx.metrics.guardrail_blocks += 1
        return {
            "ok": False,
            "guardrail_blocked": True,
            "error": "当前未处于标定扫描位且缺少本阶段空爪扫描图，严禁直接对非扫描位画面做单应投影！请先调用 `scan_tabletop` 回到标定扫描位后再调用 `hover_pixel`。",
            "achieved": curr_pose,
        }, 0.0, False, False, ctx.last_holding
    clearance = float(args.get("height_above_table_mm", 95.0))
    obj_w = float(args.get("object_width_mm", 25.0))
    vlm_h_orig = float(args["object_height_mm"]) if args.get("object_height_mm") is not None else None
    obj_h_opt = vlm_h_orig
    u_init = float(args["u"])
    v_init = float(args["v"])
    u_use, v_use = u_init, v_init
    # 0ms 抢跑：刚进入 hover_pixel 即后台并行拉起放置点 3x 放大精读，与扫描 3D、悬停飞行、近距伺服和垂降抓物全程重叠
    if args.get("place_u") is not None and args.get("place_v") is not None:
        ctx.saved_place_uv = (round(float(args["place_u"]), 1), round(float(args["place_v"]), 1))
        ctx.saved_place_target_height_mm = (
            round(float(args["place_target_height_mm"]), 1)
            if args.get("place_target_height_mm") is not None
            else None
        )
        ctx.saved_place_axis_uv = _extract_place_axis_uv(args)
        ctx.start_place_prefetch(
            ctx.saved_place_uv[0],
            ctx.saved_place_uv[1],
            str(args.get("why") or ""),
            target_height_mm=float(ctx.saved_place_target_height_mm or 0.0),
        )
    elif _extract_place_axis_uv(args) is not None:
        ctx.saved_place_axis_uv = _extract_place_axis_uv(args)
    pick_refine_meta: dict[str, Any] | None = None
    has_axis_arg = all(args.get(k) is not None for k in ("axis_u1", "axis_v1", "axis_u2", "axis_v2"))
    explicit_off_center = bool(args.get("off_center_grasp"))
    # 若 VLM 报出物体网格跨度 (span_u, span_v)，先用标定单应矩阵实测物理尺寸校准，杜绝未知小物体被估大；
    # 若为斜放细长物或偏心重心抓点，仅截断估大，不让轴对齐外接框短边反向拉胖局部抓宽
    obj_w, obj_h_opt, footprint_meta = _fuse_homography_object_size(
        ctx.handeye_calib,
        u_init,
        v_init,
        args,
        obj_w,
        obj_h_opt,
        preserve_local_width=(has_axis_arg or explicit_off_center),
    )
    # 若当前机身配对深度双目相机可用且扫描位深度图有效，用真实 3D 点云实测高度与短边宽度覆盖 VLM 估值
    depth_target_meta: dict[str, Any] | None = None
    depth_measured_h: float | None = None
    if ctx.scan_depth_frame is not None and ctx.dry_arm is None:
        depth_res = _dp().measure_scan_target_3d(
            ctx.scan_depth_frame,
            ctx.handeye_calib,
            u_init,
            v_init,
            span_u_norm=args.get("span_u"),
            span_v_norm=args.get("span_v"),
        )
        depth_target_meta = depth_res
        if depth_res.get("reliable"):
            d_h = float(depth_res["height_mm"])
            d_w = float(depth_res["width_mm"])
            if not _is_depth_height_plausible(d_h, footprint_meta, vlm_h_orig):
                depth_res = {**depth_res, "reliable": False, "reason": "height_conflicts_with_footprint"}
                depth_target_meta = depth_res
            else:
                # 若单应跨度与深度宽度同时存在且深度被边缘遮挡显著压窄，避免把大物体预张口误收窄
                if footprint_meta is not None and not (has_axis_arg or explicit_off_center):
                    fp_short = float(footprint_meta["short_mm"])
                    if d_w < fp_short * 0.72 and d_h > fp_short * 1.8:
                        d_w = max(d_w, fp_short * 0.90)
                obj_h_opt = round(max(5.0, min(150.0, d_h)), 1)
                if explicit_off_center:
                    # 偏心重心抓点：仅防局部宽度估大，不用整物聚类宽度拉胖局部抓宽
                    if d_w < obj_w:
                        obj_w = round(max(6.0, min(100.0, d_w)), 1)
                else:
                    obj_w = round(max(6.0, min(100.0, d_w)), 1)
                depth_measured_h = obj_h_opt
                # 自动抬高悬停净空下限：兼顾防高物擦顶与 D405 72mm+ 黄金立体测距区
                clearance = round(max(clearance, min(152.0, obj_h_opt + 46.0)), 1)
    # 立体物体视觉中心距桌面高度 h ≈ height/2（未传 height 时按宽度保守估计，上限 35mm）
    center_h = (obj_h_opt * 0.5) if obj_h_opt is not None else min(35.0, obj_w * 0.45)
    raw_tx0, raw_ty0, local_z0 = norm_pixel_to_robot_xyz(ctx.handeye_calib, u_init, v_init)
    tx0, ty0, _ = correct_ray_height_parallax(
        ctx.handeye_calib, raw_tx0, raw_ty0, local_z0, object_center_height_mm=center_h
    )
    off_center_grasp = _is_off_center_grasp(args, ctx.handeye_calib, tx0, ty0, center_h)
    # 抓空后重定位时，自动用扫描位原图做局部 4x 放大精读，将第二次定位锁定至 ±2mm 内（常规首抓零额外耗时）；
    # 若为有意偏心重心抓点，禁止几何中心精读把抓点拉回整物几何中点
    if (
        not off_center_grasp
        and ctx.consecutive_empty_grasps >= 1
        and ctx.dry_arm is None
        and ctx.scan_raw_primary
        and ctx.refine_pick_fn is not None
        and (obj_w <= 95.0 or (obj_h_opt is not None and obj_h_opt <= 95.0))
    ):
        pref_pick = ctx.refine_pick_fn(
            ctx.scan_raw_primary, u_init, v_init, str(args.get("why") or ""), object_width_mm=obj_w
        )
        if isinstance(pref_pick, dict):
            pick_refine_meta = pref_pick
            if pref_pick.get("ok"):
                u_use = float(pref_pick["u"])
                v_use = float(pref_pick["v"])
    raw_tx, raw_ty, local_z = norm_pixel_to_robot_xyz(ctx.handeye_calib, u_use, v_use)
    tx, ty, parallax_shift = correct_ray_height_parallax(
        ctx.handeye_calib, raw_tx, raw_ty, local_z, object_center_height_mm=center_h
    )
    reach_err = _workspace_reach_error(tx, ty, local_z)
    if reach_err is not None:
        return {
            "ok": False,
            "unreachable": True,
            "pixel_uv": [args["u"], args["v"]],
            "object_center_xy_mm": [tx, ty],
            "error": reach_err,
            "achieved": curr_pose,
        }, 0.0, False, False, False

    roll_val, auto_roll_meta = _resolve_auto_grasp_roll(
        ctx,
        args,
        target_x_mm=tx,
        target_y_mm=ty,
        target_z_mm=local_z + clearance,
        center_height_mm=center_h,
        curr_ticks=curr_ticks,
    )
    ctx.at_scan_pose = False
    ctx.placed_ok = False
    ctx.close_commanded = False
    ctx.last_holding = False
    ctx.held_object_width_mm = obj_w
    ctx.held_object_height_mm = float(obj_h_opt) if obj_h_opt is not None else float(args.get("object_height_mm", 35.0))
    ctx.depth_measured_height_mm = depth_measured_h
    ctx.pending_off_center_grasp = off_center_grasp
    if auto_roll_meta is not None and float(auto_roll_meta.get("axis_len_mm", 0.0)) >= 25.0:
        ctx.pending_pick_axis_world_xy = (
            float(auto_roll_meta["axis_dx_mm"]),
            float(auto_roll_meta["axis_dy_mm"]),
        )
        ctx.pending_pick_length_mm = float(auto_roll_meta["axis_len_mm"])
    else:
        ctx.pending_pick_axis_world_xy = None
        ctx.pending_pick_length_mm = None
    ctx.size_measured_by_homography = (footprint_meta is not None) or bool(
        depth_target_meta and depth_target_meta.get("reliable")
    )
    if ctx.dry_arm is not None:
        open_span_mm = kinematics.estimate_jaw_opening_mm(kinematics.gripper_open_tick())
        dry_clear = compute_fixed_jaw_clearance_mm(obj_w, open_span_mm)
        cmd_x, cmd_y, jaw_shift = kinematics.compensate_single_jaw_xy(
            tx, ty, local_z + clearance, object_width_mm=obj_w, pitch_deg=90.0, roll_deg=roll_val, seed_ticks=curr_ticks, clearance_mm=dry_clear
        )
        ctx.last_hover_target_xy = (cmd_x, cmd_y)
        sol_h, err_h, msg_h = kinematics.solve_ik_flexible_pitch(
            cmd_x, cmd_y, local_z + clearance, preferred_pitch_deg=90.0, roll_deg=roll_val, seed_ticks=curr_ticks
        )
        if sol_h is None or err_h > 6.0:
            return {
                "ok": False,
                "dry_run": True,
                "unreachable": True,
                "pixel_uv": [args["u"], args["v"]],
                "object_center_xy_mm": [tx, ty],
                "target_xy_mm": [cmd_x, cmd_y],
                "error": msg_h if sol_h is None else f"悬停逆解误差过大 ({err_h:.1f}mm)",
                "achieved": curr_pose,
            }, 0.0, False, False, False
        ctx.dry_arm.move_to_ticks({**curr_ticks, **sol_h, 6: kinematics.gripper_open_tick()})
        new_ticks = ctx.read_ticks_now()
        out_dry: dict[str, Any] = {
            "ok": True,
            "dry_run": True,
            "pixel_uv": [args["u"], args["v"]],
            "object_center_xy_mm": [tx, ty],
            "parallax_shift_mm": [parallax_shift[0], parallax_shift[1]],
            "target_xy_mm": [cmd_x, cmd_y],
            "jaw_shift_mm": [jaw_shift[0], jaw_shift[1]],
            "roll_deg": roll_val,
            "local_table_z_mm": local_z,
            "hover_z_mm": round(local_z + clearance, 1),
            "achieved": kinematics.fk_ticks(new_ticks),
        }
        if auto_roll_meta is not None:
            out_dry["auto_roll"] = auto_roll_meta
        return out_dry, 0.8, False, False, False
    if ctx.bus is None:
        return {"ok": False, "error": "hover_pixel 需要已连接机械臂"}, 0.0, False, False, ctx.last_holding
    hover_corridor_obs = 0.0
    if ctx.elevation_map is not None:
        try:
            hover_corridor_obs = float(
                ctx.elevation_map.query_corridor_max_z(
                    (curr_pose["x_mm"], curr_pose["y_mm"]), (tx, ty), half_width_mm=34.0
                )
            )
        except Exception:
            hover_corridor_obs = 0.0
    res_h = _dp().execute_hover_xy(
        ctx.bus,
        curr_ticks,
        target_x_mm=tx,
        target_y_mm=ty,
        surface_z_mm=float(ctx.surface_z_mm) if ctx.surface_z_mm is not None else 0.0,
        table_plane=ctx.table_plane,
        hover_clearance_mm=clearance,
        object_width_mm=obj_w,
        roll_deg=roll_val,
        open_gripper=True,
        corridor_obstacle_z_mm=hover_corridor_obs if hover_corridor_obs > 15.0 else None,
        abort_fn=ctx.abort_fn(),
    )
    if hover_corridor_obs > 15.0:
        res_h["corridor_obstacle_z_mm"] = hover_corridor_obs
    res_h["pixel_uv"] = [round(u_use, 1), round(v_use, 1)]
    res_h["parallax_shift_mm"] = [parallax_shift[0], parallax_shift[1]]
    res_h["roll_deg"] = roll_val
    if footprint_meta is not None:
        res_h["homography_footprint_mm"] = footprint_meta
    if depth_target_meta is not None:
        res_h["depth_3d_measure"] = depth_target_meta
        res_h["depth_measured"] = bool(depth_target_meta.get("reliable"))
    if pick_refine_meta is not None:
        if pick_refine_meta.get("ok"):
            res_h["initial_uv"] = [round(u_init, 1), round(v_init, 1)]
            res_h["pick_refine_delta_uv"] = [round(u_use - u_init, 1), round(v_use - v_init, 1)]
        res_h["pick_refine_status"] = str(pick_refine_meta.get("status") or "fallback")
    if auto_roll_meta is not None:
        res_h["auto_roll"] = auto_roll_meta
    raw_tgt = res_h.get("target_xy_mm")
    ctx.last_hover_target_xy = (
        (float(raw_tgt[0]), float(raw_tgt[1]))
        if res_h.get("ok") and isinstance(raw_tgt, (list, tuple)) and len(raw_tgt) == 2
        else None
    )
    ctx.last_blocked = bool(res_h.get("blocked", False))
    ctx.hover_depth_frame = None
    ctx.hover_3d_refinement = None
    ctx.last_pick_obj_xy_mm = (tx, ty)

    # 阶段 2：悬停 7-15cm 黄金区自动近距 3D 精对准（零 VLM 延迟），自动锁真实质心、尺寸与细长物主轴 roll_deg
    if res_h.get("ok") and not res_h.get("aborted") and ctx.primary_camera:
        try:
            from so101.hardware.camera_hub import camera_hub as _cam_hub
            from so101.hardware.depth_cam import depth_hub as _dep_hub

            _, cw, ch, crot = _cam_hub.get_camera_params_for_device(ctx.primary_camera)
            h_dframe = _dep_hub.capture_for_rgb(
                ctx.primary_camera,
                width=cw,
                height=ch,
                rotate=crot,
                min_timestamp=time.monotonic(),
                timeout_s=0.8,
                temporal_frames=2,
            )
            if h_dframe is not None:
                ctx.hover_depth_frame = h_dframe
                hover_ticks_now = ctx.read_ticks_now()
                h3d = _dp().analyze_hover_target_3d(
                    h_dframe,
                    hover_ticks_now,
                    ctx.handeye_calib,
                    (tx, ty),
                    preferred_roll_deg=roll_val,
                    expected_obj_height_mm=obj_h_opt,
                    off_center_grasp=off_center_grasp,
                )
                if h3d.get("reliable") and not _is_depth_height_plausible(
                    float(h3d.get("height_mm", 0.0)), footprint_meta, vlm_h_orig
                ):
                    h3d = {**h3d, "reliable": False, "reason": "height_conflicts_with_footprint"}
                res_h["hover_3d_servo"] = h3d
                if not h3d.get("reliable"):
                    # 悬停 3D 检出异常/与脚印冲突时同步清空扫描期物高保护，防止错误高度带入下探
                    if h3d.get("reason") in (
                        "height_exceeds_tip_z",
                        "height_conflicts_with_footprint",
                        "no_hover_foreground",
                        "too_few_cluster_points",
                    ):
                        ctx.depth_measured_height_mm = None
                elif float(h3d.get("delta_norm_mm", 999.0)) <= 36.0:
                    delta_norm_h3 = float(h3d.get("delta_norm_mm", 999.0))
                    # 悬停位 5 点手眼单应中心已达 ±2mm 精度；T_wrist_cam 经扫描位推导在悬停大俯仰角下存在系统性 XY 偏置，
                    # 因此保持单应中心 (tx, ty) 不被拉偏，专注采纳 D405 精准的 3D 物高、物宽、自动 roll_deg 与前景在位确认
                    ref_cx, ref_cy = tx, ty
                    h3d["xy_shift_applied"] = False
                    ref_w = float(h3d["width_mm"])
                    ref_h = float(h3d["height_mm"])
                    # 偏心重心抓点：若局部 3D 宽度明显大于 VLM 局部抓宽，保留更紧致的局部抓宽，避免拉宽偏位
                    if off_center_grasp and ref_w > obj_w * 1.30 + 6.0:
                        ref_w = obj_w
                        h3d["width_mm"] = ref_w
                    # 悬停 3D 宽度与单应脚印交叉保护：若悬停宽度明显虚胖，优先回落至单应短边
                    if footprint_meta is not None and not off_center_grasp:
                        fp_long = float(footprint_meta["long_mm"])
                        fp_short = float(footprint_meta["short_mm"])
                        if ref_w > fp_long * 1.25 + 8.0:
                            ref_w = round(max(fp_short, min(ref_w, fp_long)), 1)
                            h3d["width_mm"] = ref_w
                    ref_roll = float(h3d["recommended_roll_deg"]) if h3d.get("recommended_roll_deg") is not None else roll_val
                    open_span_now = kinematics.estimate_jaw_opening_mm(kinematics.gripper_open_tick())
                    ref_clear = compute_fixed_jaw_clearance_mm(ref_w, open_span_now)
                    ref_tx, ref_ty, _ = kinematics.compensate_single_jaw_xy(
                        ref_cx,
                        ref_cy,
                        float(res_h.get("hover_z_mm", local_z + clearance)),
                        object_width_mm=ref_w,
                        pitch_deg=90.0,
                        roll_deg=ref_roll,
                        seed_ticks=hover_ticks_now,
                        clearance_mm=ref_clear,
                    )
                    if _workspace_reach_error(ref_tx, ref_ty) is None:
                        ctx.last_hover_target_xy = (ref_tx, ref_ty)
                        ctx.last_pick_obj_xy_mm = (ref_cx, ref_cy)
                        ctx.held_object_width_mm = ref_w
                        ctx.held_object_height_mm = ref_h
                        ctx.depth_measured_height_mm = ref_h
                        ctx.size_measured_by_homography = True
                        ctx.hover_3d_refinement = {
                            **h3d,
                            "refined_target_xy_mm": [round(ref_tx, 1), round(ref_ty, 1)],
                            "refined_roll_deg": ref_roll,
                        }
                        # D405 高置信 3D 锁定：直接无缝垂降抓取（若携带 place_height_mm 则一并接力投放），省去整轮 3~5s VLM 悬停复核！
                        auto_descend_ok = (
                            args.get("auto_descend", True) is not False
                            and not off_center_grasp
                            and ctx.consecutive_empty_grasps == 0
                            and not res_h.get("blocked")
                            and not ctx.abort_fn()()
                            and float(h3d.get("valid_ratio", 0.0)) >= 0.45
                            and int(h3d.get("fg_points", 0)) >= 120
                            and delta_norm_h3 <= 34.0
                            and 8.0 <= ref_h <= 115.0
                            and 8.0 <= ref_w <= 82.0
                            and not bool(h3d.get("is_hollow_container"))
                        )
                        if auto_descend_ok:
                            auto_dp_args: dict[str, Any] = {
                                "object_height_mm": ref_h,
                                "why": "D405高置信3D锁定自动垂降抓取",
                                "_fast_approach": True,
                            }
                            if args.get("place_height_mm") is not None:
                                auto_dp_args["place_height_mm"] = float(args["place_height_mm"])
                                if args.get("place_target_height_mm") is not None:
                                    auto_dp_args["place_target_height_mm"] = float(args["place_target_height_mm"])
                            elif ctx.saved_place_uv is not None:
                                # 若 VLM 已在首步给出 place_u/v（非罩盖/堆叠），自动依据口沿高度与 D405 实测物高推导安全释放高度，直接 1 步接力投放省去 S2 往返！
                                active_instr_h = ctx.active_instruction or ctx.spec.instruction
                                if not _COVER_OR_STACK_RE.search(active_instr_h):
                                    est_rim_h = float(ctx.saved_place_target_height_mm or 0.0)
                                    if ctx.scan_depth_frame is not None and ctx.handeye_calib is not None:
                                        rim_auto = _dp().measure_container_rim_3d(
                                            ctx.scan_depth_frame,
                                            ctx.handeye_calib,
                                            ctx.saved_place_uv[0],
                                            ctx.saved_place_uv[1],
                                        )
                                        if rim_auto.get("reliable") and rim_auto.get("is_elevated"):
                                            r_h = float(rim_auto["rim_height_mm"])
                                            if est_rim_h <= 5.0 and r_h >= 18.0:
                                                est_rim_h = r_h
                                            elif est_rim_h > 5.0 and abs(r_h - est_rim_h) <= 30.0:
                                                est_rim_h = r_h
                                    if est_rim_h >= 15.0:
                                        auto_place_h = round(min(170.0, max(est_rim_h + 26.0, est_rim_h + ref_h * 0.55)), 1)
                                        auto_dp_args["place_height_mm"] = auto_place_h
                                        auto_dp_args["place_target_height_mm"] = round(est_rim_h, 1)
                                    elif not _CONTAINER_INSTR_RE.search(active_instr_h):
                                        auto_place_h = round(max(18.0, min(65.0, ref_h * 0.55 + 6.0)), 1)
                                        auto_dp_args["place_height_mm"] = auto_place_h
                                        auto_dp_args["place_target_height_mm"] = 0.0
                            dp_out, dp_move_s, dp_done, dp_succ, dp_hold = _dp().dispatch_tool_call(
                                ctx, "descend_and_pick", auto_dp_args, hover_ticks_now
                            )
                            h_s = float(res_h.get("elapsed_s", 0.0))
                            merged_out = {
                                **res_h,
                                **dp_out,
                                "auto_descend": True,
                                "hover_elapsed_s": round(h_s, 2),
                                "elapsed_s": round(h_s + float(dp_move_s), 2),
                            }
                            return merged_out, round(h_s + float(dp_move_s), 2), dp_done, dp_succ, dp_hold
        except Exception as exc:
            logger.debug("悬停近距 3D 精对准跳过: %s", exc)
        # 兜底极速闭环：若悬停镜头过近触发盲区/无前景，但扫描位 D405 已高置信实测目标 3D 尺寸且 5 点单应已居中，直接自动垂降抓取（不白等 S2）
        if (
            args.get("auto_descend", True) is not False
            and not off_center_grasp
            and ctx.consecutive_empty_grasps == 0
            and not res_h.get("blocked")
            and not ctx.abort_fn()()
            and isinstance(depth_target_meta, dict)
            and depth_target_meta.get("reliable")
            and float(depth_target_meta.get("valid_ratio", 0.0)) >= 0.65
            and int(depth_target_meta.get("fg_points", 0)) >= 500
            and obj_h_opt is not None
            and 8.0 <= float(obj_h_opt) <= 115.0
            and 8.0 <= float(obj_w) <= 82.0
            and isinstance(res_h.get("hover_3d_servo"), dict)
            and res_h["hover_3d_servo"].get("reason") in ("no_hover_foreground", "inside_min_stereo_range")
        ):
            scan_ref_h = float(obj_h_opt)
            ctx.depth_measured_height_mm = scan_ref_h
            auto_dp_args_fb: dict[str, Any] = {
                "object_height_mm": scan_ref_h,
                "why": "扫描位D405高置信锁定自动垂降抓取",
                "_fast_approach": True,
            }
            if args.get("place_height_mm") is not None:
                auto_dp_args_fb["place_height_mm"] = float(args["place_height_mm"])
                if args.get("place_target_height_mm") is not None:
                    auto_dp_args_fb["place_target_height_mm"] = float(args["place_target_height_mm"])
            elif ctx.saved_place_uv is not None:
                active_instr_fb = ctx.active_instruction or ctx.spec.instruction
                if not _COVER_OR_STACK_RE.search(active_instr_fb):
                    est_rim_fb = float(ctx.saved_place_target_height_mm or 0.0)
                    if ctx.scan_depth_frame is not None and ctx.handeye_calib is not None:
                        rim_fb = _dp().measure_container_rim_3d(
                            ctx.scan_depth_frame,
                            ctx.handeye_calib,
                            ctx.saved_place_uv[0],
                            ctx.saved_place_uv[1],
                        )
                        if rim_fb.get("reliable") and rim_fb.get("is_elevated"):
                            r_h = float(rim_fb["rim_height_mm"])
                            if est_rim_fb <= 5.0 and r_h >= 18.0:
                                est_rim_fb = r_h
                            elif est_rim_fb > 5.0 and abs(r_h - est_rim_fb) <= 30.0:
                                est_rim_fb = r_h
                    if est_rim_fb >= 15.0:
                        auto_dp_args_fb["place_height_mm"] = round(min(170.0, max(est_rim_fb + 26.0, est_rim_fb + scan_ref_h * 0.55)), 1)
                        auto_dp_args_fb["place_target_height_mm"] = round(est_rim_fb, 1)
                    elif not _CONTAINER_INSTR_RE.search(active_instr_fb):
                        auto_dp_args_fb["place_height_mm"] = round(max(18.0, min(65.0, scan_ref_h * 0.55 + 6.0)), 1)
                        auto_dp_args_fb["place_target_height_mm"] = 0.0
            hover_ticks_fb = ctx.read_ticks_now()
            dp_out, dp_move_s, dp_done, dp_succ, dp_hold = _dp().dispatch_tool_call(
                ctx, "descend_and_pick", auto_dp_args_fb, hover_ticks_fb
            )
            h_s = float(res_h.get("elapsed_s", 0.0))
            merged_fb = {
                **res_h,
                **dp_out,
                "auto_descend": True,
                "auto_descend_source": "scan_3d_verified",
                "hover_elapsed_s": round(h_s, 2),
                "elapsed_s": round(h_s + float(dp_move_s), 2),
            }
            return merged_fb, round(h_s + float(dp_move_s), 2), dp_done, dp_succ, dp_hold
    return res_h, float(res_h.get("elapsed_s", 0.0)), False, False, False


