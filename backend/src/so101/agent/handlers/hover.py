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
    _WALLED_CONTAINER_RE,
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
from so101.motion.cartesian_primitives import _fixed_jaw_inward_mm, effective_open_span_mm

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
            "error": "当前不在扫描位，需先回到扫描位再定位目标",
            "achieved": curr_pose,
        }, 0.0, False, False, ctx.last_holding
    from_cached_scan = bool((not ctx.at_scan_pose) and ctx.has_initial_empty_scan)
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
                # 若单应跨度与深度宽度同时存在且深度被斜视自遮挡显著压窄，避免把近圆立体物预张口与定爪退让误收窄；
                # 但对于旋转卡壳已明确检出短边（长宽比 >=1.24 或短边较对角线收窄 >=8.5mm）的非圆物体，保留真实短边宽以配合短边转腕抓取
                d_l = float(depth_res.get("length_mm", d_w))
                d_max = float(depth_res.get("max_span_mm", d_l) or d_l)
                scan_has_clear_short_side = (
                    (d_l / max(1.0, d_w)) >= 1.24 and (d_l - d_w) >= 6.0
                ) or (
                    (d_l / max(1.0, d_w)) >= 1.12
                    and (d_l - d_w) >= 5.0
                    and (d_max - d_w) >= 8.5
                    and d_w <= d_max * 0.85
                )
                if not (has_axis_arg or explicit_off_center or scan_has_clear_short_side):
                    # 近圆等轴立体物（如球/果）在斜视扫描下沿视线方向易自遮挡压扁短轴 d_w，
                    # 但横向主轴 d_l 不受遮挡；结合单应长边上限还原真实外径，确保定爪退到物体外侧而不压肩
                    if d_l > d_w and (d_l / max(1.0, d_w)) <= 1.24:
                        cap_l = float(footprint_meta["long_mm"]) * 1.05 if footprint_meta is not None else d_l
                        d_w = max(d_w, min(d_l, cap_l))
                    if footprint_meta is not None:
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
                snapped_uv = depth_res.get("snapped_uv_norm")
                if (
                    isinstance(snapped_uv, (list, tuple))
                    and len(snapped_uv) == 2
                    and math.hypot(float(snapped_uv[0]) - u_init, float(snapped_uv[1]) - v_init) <= 180.0
                ):
                    # VLM 扫描点击落在弯曲物凹侧空桌面时，直接采纳 3D 最近实体截面中心作为抓点
                    u_use = float(snapped_uv[0])
                    v_use = float(snapped_uv[1])
    # 无论扫描位 3D 测高是否通过，只要配对深度相机在场，均按最高估计物高动态抬足悬停净空以跳出 70mm 立体盲区
    if ctx.scan_depth_frame is not None and ctx.dry_arm is None:
        hover_top_est = max(
            float(obj_h_opt or 0.0),
            (float(vlm_h_orig) * 0.90) if vlm_h_orig is not None else 0.0,
        )
        if hover_top_est > 0.0:
            clearance = round(max(clearance, min(162.0, hover_top_est + 52.0)), 1)
    # 立体物体视觉中心距桌面高度 h ≈ height/2（未传 height 时按宽度保守估计，上限 35mm）
    center_h = (obj_h_opt * 0.5) if obj_h_opt is not None else min(35.0, obj_w * 0.45)
    raw_tx0, raw_ty0, local_z0 = norm_pixel_to_robot_xyz(ctx.handeye_calib, u_use, v_use)
    tx0, ty0, _ = correct_ray_height_parallax(
        ctx.handeye_calib, raw_tx0, raw_ty0, local_z0, object_center_height_mm=center_h
    )
    off_center_grasp = _is_off_center_grasp(args, ctx.handeye_calib, tx0, ty0, center_h)
    # 抑制 VLM 在小型近圆对称物体（如 ~3cm 圆果）上无轴线误标的 off_center_grasp，避免误关 3D 纠偏与自动垂降
    if (
        off_center_grasp
        and not has_axis_arg
        and isinstance(depth_target_meta, dict)
        and depth_target_meta.get("reliable")
        and int(depth_target_meta.get("fg_points", 0)) >= 200
    ):
        sc_w = float(depth_target_meta.get("width_mm", 0.0) or 0.0)
        sc_l = float(depth_target_meta.get("length_mm", sc_w) or sc_w)
        sc_max = float(depth_target_meta.get("max_span_mm", sc_l) or sc_l)
        sc_elong = float(depth_target_meta.get("elongation", sc_l / max(1.0, sc_w)) or (sc_l / max(1.0, sc_w)))
        if sc_max <= 65.0 and sc_l <= 65.0 and sc_elong < 1.80:
            off_center_grasp = False
            explicit_off_center = False
            if sc_w >= 6.0:
                obj_w = round(max(6.0, min(100.0, sc_w)), 1)
            depth_target_meta = {
                **depth_target_meta,
                "off_center_suppressed": "compact_isotropic" if sc_elong < 1.32 else "compact_part",
            }
    # 局部 4x 放大精读触发条件（全通用，无物体硬编码）：
    # 1) 抓空后重定位（consecutive_empty_grasps >= 1）；
    # 2) 首抓但扫描位 3D 深度未检出前景且目标较细小（<=22mm，如透明/细矮件，全图读数易偏 10~18mm 吃掉定爪退让）。
    # 若为有意偏心重心抓点，禁止几何中心精读把抓点拉回整物几何中点。
    scan_3d_reliable = isinstance(depth_target_meta, dict) and bool(depth_target_meta.get("reliable"))
    need_first_pick_zoom = (not scan_3d_reliable) and obj_w <= 22.0
    if (
        not off_center_grasp
        and (ctx.consecutive_empty_grasps >= 1 or need_first_pick_zoom)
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
    # 扫描位 3D 质心前置融合：常规抓取若 D405 已在扫描位可靠测出真实 3D 中心（且与 VLM 单应点偏差在 3~28mm 内），
    # 直接采纳 3D 中心作为悬停目标，消除 10~20mm 初始单应/点击偏差；偏心抓点保持 VLM 指定的物理重心位置不拉回。
    if (
        not off_center_grasp
        and ctx.dry_arm is None
        and isinstance(depth_target_meta, dict)
        and depth_target_meta.get("reliable")
    ):
        sc_xy = depth_target_meta.get("center_xy_mm")
        if isinstance(sc_xy, (list, tuple)) and len(sc_xy) == 2:
            scx, scy = round(float(sc_xy[0]), 1), round(float(sc_xy[1]), 1)
            scan_shift = math.hypot(scx - tx, scy - ty)
            if 3.0 <= scan_shift <= 28.0 and _workspace_reach_error(scx, scy, local_z) is None:
                depth_target_meta = {
                    **depth_target_meta,
                    "scan_center_applied": True,
                    "scan_center_shift_mm": [round(scx - tx, 1), round(scy - ty, 1)],
                }
                tx, ty = scx, scy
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

    est_grasp_z = round(local_z + max(0.5, min(20.0, (obj_h_opt or 20.0) * 0.18 if (obj_h_opt or 20.0) > 40.0 else 0.5)), 1)
    roll_val, auto_roll_meta = _resolve_auto_grasp_roll(
        ctx,
        args,
        target_x_mm=tx,
        target_y_mm=ty,
        target_z_mm=local_z + clearance,
        center_height_mm=center_h,
        curr_ticks=curr_ticks,
        object_width_mm=obj_w,
        grasp_z_mm=est_grasp_z,
        scan_3d_meta=depth_target_meta,
        off_center_grasp=off_center_grasp,
    )
    # 动臂前预检单爪退让后的实际桌面抓取深度是否可达：避免高空悬停通过、下探瞬间报 unreachable 导致折返重扫
    if ctx.dry_arm is None:
        try:
            open_span_pre = effective_open_span_mm()
            pre_clr = compute_fixed_jaw_clearance_mm(obj_w, open_span_pre)
            pre_x, pre_y, _ = kinematics.compensate_single_jaw_xy(
                tx, ty, local_z + clearance,
                object_width_mm=obj_w, pitch_deg=90.0, roll_deg=roll_val,
                seed_ticks=curr_ticks, clearance_mm=pre_clr,
            )
            pre_ok, pre_msg = kinematics.check_spherical_reach(pre_x, pre_y, est_grasp_z, margin_mm=3.0)
            if not pre_ok:
                return {
                    "ok": False,
                    "unreachable": True,
                    "pixel_uv": [round(u_use, 1), round(v_use, 1)],
                    "object_center_xy_mm": [tx, ty],
                    "target_xy_mm": [round(pre_x, 1), round(pre_y, 1)],
                    "roll_deg": roll_val,
                    "error": "目标位置超出机械臂可达范围，请改选更靠近基座的位置",
                    "achieved": curr_pose,
                }, 0.0, False, False, False
        except Exception as exc:
            logger.debug("悬停可达性预检跳过: %s", exc)
    # 扫描位 3D 沿真实张合轴外缘贴边修正：只要扫描位有足够前景点云（哪怕外推桌面导致测高被拒），
    # 均直接投影点云到规划张合轴 e_x 实测固定爪侧真实外缘，消除 VLM 点击偏心或物体不对称
    scan_jaw_edge_meta: dict[str, Any] | None = None
    hover_obj_x, hover_obj_y, hover_obj_w = tx, ty, obj_w
    scan_has_fg = isinstance(depth_target_meta, dict) and (
        bool(depth_target_meta.get("reliable"))
        or (
            depth_target_meta.get("reason") == "height_conflicts_with_footprint"
            and int(depth_target_meta.get("fg_points", 0)) >= 200
        )
    )
    if (
        not off_center_grasp
        and ctx.scan_depth_frame is not None
        and ctx.dry_arm is None
        and scan_has_fg
    ):
        try:
            from so101.domain.rgbd_perception import measure_scan_jaw_edges_3d

            open_span_plan = effective_open_span_mm()
            plan_clear = compute_fixed_jaw_clearance_mm(obj_w, open_span_plan)
            plan_x, plan_y, _ = kinematics.compensate_single_jaw_xy(
                tx, ty, local_z + clearance, object_width_mm=obj_w, pitch_deg=90.0, roll_deg=roll_val, seed_ticks=curr_ticks, clearance_mm=plan_clear
            )
            sol_plan, _, _ = kinematics.solve_ik_flexible_pitch(
                plan_x, plan_y, local_z + clearance, preferred_pitch_deg=90.0, roll_deg=roll_val, seed_ticks=curr_ticks
            )
            if sol_plan is not None:
                pex, pey, _ = kinematics.jaw_opening_dir_world(sol_plan)
                band_mm = max(22.0, min(42.0, obj_w * 0.65))
                s_edge = measure_scan_jaw_edges_3d(
                    ctx.scan_depth_frame,
                    ctx.handeye_calib,
                    u_use,
                    v_use,
                    (tx, ty),
                    (pex, pey),
                    span_u_norm=args.get("span_u"),
                    span_v_norm=args.get("span_v"),
                    cross_band_mm=band_mm,
                )
                if isinstance(s_edge, dict):
                    scan_jaw_edge_meta = s_edge
                    s_fix = float(s_edge["s_fixed_mm"])
                    s_mov = float(s_edge["s_moving_mm"])
                    s_span = float(s_edge["span_mm"])
                    asym_mid = 0.5 * (s_fix + s_mov)
                    if s_fix < -2.0 and s_mov > 2.0 and 6.0 <= s_span <= 98.0 and abs(asym_mid) <= 18.0:
                        # 仅向外扩展不缩窄已测宽度，把单应中心与宽度精确对齐到固定爪侧真实外缘
                        s_fix_eff = min(s_fix, -obj_w * 0.5)
                        s_mov_eff = max(s_mov, obj_w * 0.5) if not has_axis_arg else s_mov
                        w_eff = round(max(6.0, min(96.0, s_mov_eff - s_fix_eff)), 1)
                        mid_eff = 0.5 * (s_fix_eff + s_mov_eff)
                        cand_x = round(tx + mid_eff * pex, 1)
                        cand_y = round(ty + mid_eff * pey, 1)
                        if _workspace_reach_error(cand_x, cand_y, local_z) is None:
                            hover_obj_x, hover_obj_y, hover_obj_w = cand_x, cand_y, w_eff
                            obj_w = w_eff
        except Exception as exc:
            logger.debug("扫描位 3D 外缘贴边修正跳过: %s", exc)
    ctx.at_scan_pose = False
    ctx.last_pick_scan_uv = (round(u_use, 1), round(v_use, 1))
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
                    (curr_pose["x_mm"], curr_pose["y_mm"]), (tx, ty), half_width_mm=36.0
                )
            )
        except Exception as exc:
            logger.debug("悬停走廊避障查询跳过: %s", exc)
            hover_corridor_obs = 0.0
    hover_fn = _dp().execute_hover_xy
    hover_kw = dict(
        target_x_mm=hover_obj_x,
        target_y_mm=hover_obj_y,
        surface_z_mm=float(ctx.surface_z_mm) if ctx.surface_z_mm is not None else 0.0,
        table_plane=ctx.table_plane,
        hover_clearance_mm=clearance,
        object_width_mm=hover_obj_w,
        roll_deg=roll_val,
        open_gripper=True,
        corridor_obstacle_z_mm=hover_corridor_obs if hover_corridor_obs > 15.0 else None,
        abort_fn=ctx.abort_fn(),
    )
    try:
        res_h = hover_fn(ctx.bus, curr_ticks, object_height_mm=obj_h_opt, **hover_kw)
    except TypeError:
        res_h = hover_fn(ctx.bus, curr_ticks, **hover_kw)
    if hover_corridor_obs > 15.0:
        res_h["corridor_obstacle_z_mm"] = hover_corridor_obs
    if scan_jaw_edge_meta is not None:
        res_h["scan_jaw_edge_3d"] = scan_jaw_edge_meta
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
    ctx.hover_incomplete_error = None
    if res_h.get("blocked") and not res_h.get("aborted") and isinstance(raw_tgt, (list, tuple)) and len(raw_tgt) == 2:
        ach_h = res_h.get("achieved") or {}
        if isinstance(ach_h, dict) and ach_h.get("x_mm") is not None and ach_h.get("y_mm") is not None:
            blk_xy_err = math.hypot(float(ach_h["x_mm"]) - float(raw_tgt[0]), float(ach_h["y_mm"]) - float(raw_tgt[1]))
            if blk_xy_err > 15.0:
                ctx.hover_incomplete_error = (
                    f"上一步悬停运动受阻未到达目标正上方（水平偏差 {blk_xy_err:.1f}mm），"
                    "禁止盲目垂降，请先回扫描位或调整抓点后再重新悬停对准。"
                )
                ctx.last_hover_target_xy = None
                res_h["hover_incomplete_xy_error_mm"] = round(blk_xy_err, 1)
    ctx.hover_depth_frame = None
    ctx.hover_3d_refinement = None
    ctx.hover_table_z_mm = round(float(local_z), 1)
    ctx.last_pick_obj_xy_mm = (hover_obj_x, hover_obj_y)
    ctx.hover_obj_center_xy_mm = (hover_obj_x, hover_obj_y)
    if (
        isinstance(scan_jaw_edge_meta, dict)
        and isinstance(scan_jaw_edge_meta.get("fixed_edge_xy_mm"), (list, tuple))
        and isinstance(scan_jaw_edge_meta.get("moving_edge_xy_mm"), (list, tuple))
    ):
        sfe = scan_jaw_edge_meta["fixed_edge_xy_mm"]
        sme = scan_jaw_edge_meta["moving_edge_xy_mm"]
        ctx.hover_jaw_edges_xy_mm = ((float(sfe[0]), float(sfe[1])), (float(sme[0]), float(sme[1])))
    else:
        ctx.hover_jaw_edges_xy_mm = None

    def _attach_auto_place_args(dp_args: dict[str, Any], obj_h_for_place: float) -> None:
        """为自动垂降补齐接力投放高度：覆盖浅口框/3D漏检低沿场景，杜绝抓起后悬空发呆调 place_pixel。"""
        if args.get("place_height_mm") is not None:
            dp_args["place_height_mm"] = float(args["place_height_mm"])
            if args.get("place_target_height_mm") is not None:
                dp_args["place_target_height_mm"] = float(args["place_target_height_mm"])
            return
        if ctx.saved_place_uv is None:
            return
        active_instr_p = ctx.active_instruction or ctx.spec.instruction
        if _COVER_OR_STACK_RE.search(active_instr_p):
            return
        est_rim_h = float(ctx.saved_place_target_height_mm or 0.0)
        rim_elevated_3d = False
        if ctx.scan_depth_frame is not None and ctx.handeye_calib is not None:
            rim_auto = _dp().measure_container_rim_3d(
                ctx.scan_depth_frame,
                ctx.handeye_calib,
                ctx.saved_place_uv[0],
                ctx.saved_place_uv[1],
            )
            if rim_auto.get("reliable") and rim_auto.get("is_elevated"):
                rim_elevated_3d = True
                r_h = float(rim_auto["rim_height_mm"])
                if est_rim_h <= 5.0 and r_h >= 18.0:
                    est_rim_h = r_h
                elif est_rim_h > 5.0 and (
                    r_h >= est_rim_h
                    or (est_rim_h - r_h) <= 20.0
                    or (r_h >= 55.0 and r_h >= est_rim_h * 0.55)
                ):
                    est_rim_h = r_h
        if _WALLED_CONTAINER_RE.search(active_instr_p) and est_rim_h < 38.0:
            # 有壁容器（框/盒/篮/杯等）严禁因浅框薄壁/反光底面导致 3D 测矮或模型低估而被压低至 38mm 以下撞壁
            est_rim_h = 38.0
        if est_rim_h >= 15.0:
            dp_args["place_height_mm"] = round(min(170.0, max(est_rim_h + 26.0, est_rim_h + obj_h_for_place * 0.55)), 1)
            dp_args["place_target_height_mm"] = round(est_rim_h, 1)
        elif _CONTAINER_INSTR_RE.search(active_instr_p):
            # 浅口框或 3D 深度未检出低矮边沿时，按安全浅框高度（>=35mm）直接接力投放，避免断链停在空中
            fallback_rim_h = round(max(est_rim_h, 35.0), 1)
            dp_args["place_height_mm"] = round(
                min(170.0, max(fallback_rim_h + 26.0, fallback_rim_h + obj_h_for_place * 0.55)), 1
            )
            dp_args["place_target_height_mm"] = fallback_rim_h
        else:
            dp_args["place_height_mm"] = round(max(18.0, min(65.0, obj_h_for_place * 0.55 + 6.0)), 1)
            dp_args["place_target_height_mm"] = 0.0

    # 阶段 2：悬停 7-15cm 黄金区自动近距 3D 精对准（零 VLM 延迟），悬停受阻时跳过以防歪姿误检
    if res_h.get("ok") and not res_h.get("aborted") and not res_h.get("blocked") and ctx.primary_camera:
        try:
            from so101.hardware.camera_hub import camera_hub as _cam_hub
            from so101.hardware.depth_cam import depth_hub as _dep_hub

            _, cw, ch, crot = _cam_hub.get_camera_params_for_device(ctx.primary_camera)
            h_dframe = _dep_hub.capture_for_rgb(
                ctx.primary_camera,
                width=cw,
                height=ch,
                rotate=crot,
                min_timestamp=time.monotonic() - 0.03,
                timeout_s=0.8,
                temporal_frames=1,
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
                elif (
                    h3d.get("reliable")
                    and has_axis_arg
                    and isinstance(auto_roll_meta, dict)
                    and float(auto_roll_meta.get("axis_len_mm", 0.0)) >= 40.0
                    and float(h3d.get("length_mm", 0.0)) < 15.0
                ):
                    # 明确长条物抓取（如笔/杆 >=40mm），悬停仅扫到 <15mm 孤立小点说明未完整扫到杆身，拒绝用噪点改写物高/物宽
                    h3d = {**h3d, "reliable": False, "reason": "slender_cluster_too_small"}
                res_h["hover_3d_servo"] = h3d
                # 动态实时桌面高度防护：
                # 6-DoF 标定已在扫描位通过 RANSAC 实时拟合真实桌面并完成下垂补偿，悬停近距常见的 +2~4mm table_bias_mm
                # 属于 D405 近距双目系统偏置而非桌面抬高；严禁据此把下探底板整体架高 4~12mm 导致夹爪悬空夹不到。
                # 6-DoF 标定或矮物统一将微抬上限压至 1.0mm（旧版非 6-DoF 标定封顶 4.0mm），真实触桌由负载触停兜底。
                h3_bias = h3d.get("table_bias_mm")
                if isinstance(h3_bias, (int, float)) and math.isfinite(float(h3_bias)) and float(h3_bias) > 1.0:
                    is_6dof_calib = isinstance(ctx.handeye_calib, dict) and ctx.handeye_calib.get("version") == "v2_6dof"
                    is_low_object = obj_h_opt is not None and float(obj_h_opt) <= 25.0
                    bias_cap = 1.0 if (is_6dof_calib or is_low_object) else 4.0
                    ctx.hover_table_z_mm = round(float(local_z) + min(bias_cap, float(h3_bias)), 1)
                if not h3d.get("reliable"):
                    # 悬停 3D 检出异常/与脚印冲突时同步清空扫描期物高保护，防止错误高度带入下探
                    if h3d.get("reason") in (
                        "height_exceeds_tip_z",
                        "height_conflicts_with_footprint",
                        "spurious_depth_spike",
                        "slender_cluster_too_small",
                        "no_hover_foreground",
                        "too_few_cluster_points",
                    ):
                        # 仅当扫描位没有可靠 3D 测高时才清空；若扫描位已可靠测出完整物高，保留扫描位测高
                        if not (isinstance(depth_target_meta, dict) and depth_target_meta.get("reliable")):
                            ctx.depth_measured_height_mm = None
                    # 即使高物体顶部进入 70mm 盲区导致测高不可信（height_conflicts_with_footprint / inside_min_stereo_range），
                    # 只要悬停点云捕获了 >=200 个中下部赤道外缘点，依然用实时 jaw_edge_3d 执行定爪贴边微调（不改写物高）！
                    jedge_fb = h3d.get("jaw_edge_3d")
                    is_tall_clipped_conflict = (
                        h3d.get("reason") == "height_conflicts_with_footprint"
                        and vlm_h_orig is not None
                        and float(vlm_h_orig) >= 35.0
                        and float(h3d.get("height_mm", 999.0)) < float(vlm_h_orig) * 0.70
                    )
                    if (
                        isinstance(jedge_fb, dict)
                        and not off_center_grasp
                        and (h3d.get("reason") == "inside_min_stereo_range" or is_tall_clipped_conflict)
                        and int(h3d.get("fg_points", 0)) >= 200
                        and float(h3d.get("delta_norm_mm", 999.0)) <= 36.0
                    ):
                        from so101.domain.rgbd_perception import compute_graze_margin_mm

                        open_span_fb = effective_open_span_mm()
                        live_clear = float(jedge_fb.get("s_fixed_mm", 0.0))
                        live_mov = float(jedge_fb.get("s_moving_mm", 0.0))
                        live_span = float(jedge_fb.get("span_mm", obj_w))
                        # 远端伸展臂下垂补偿（r>240mm 时平滑增加 0~3.5mm 外侧余量，防止无重力微调下探时拉近碰边）
                        tip_live = kinematics.fk_ticks(hover_ticks_now)
                        reach_r = math.hypot(float(tip_live["x_mm"]), float(tip_live["y_mm"]))
                        droop_pad = max(0.0, min(1.5, (reach_r - 250.0) * 0.025))
                        g_target = round(compute_graze_margin_mm(max(live_span, obj_w), open_span_fb) + droop_pad, 1)
                        shift_along = live_clear - g_target
                        new_mov_clear = open_span_fb - (live_mov - shift_along)
                        if (
                            6.0 <= live_span <= open_span_fb - 10.0
                            and isinstance(jedge_fb.get("fixed_edge_xy_mm"), (list, tuple))
                            and isinstance(jedge_fb.get("moving_edge_xy_mm"), (list, tuple))
                        ):
                            fe_fb = jedge_fb["fixed_edge_xy_mm"]
                            me_fb = jedge_fb["moving_edge_xy_mm"]
                            ctx.hover_jaw_edges_xy_mm = ((float(fe_fb[0]), float(fe_fb[1])), (float(me_fb[0]), float(me_fb[1])))
                        need_shift_fb = (live_clear < g_target - 1.2) or (live_clear > g_target + 2.5)
                        if (
                            6.0 <= live_span <= open_span_fb - 10.0
                            and abs(shift_along) <= 18.0
                            and new_mov_clear >= 10.0
                            and need_shift_fb
                        ):
                            jdir = jedge_fb.get("jaw_dir_xy") or [0.0, 0.0]
                            edge_tx = round(float(tip_live["x_mm"]) + shift_along * float(jdir[0]), 1)
                            edge_ty = round(float(tip_live["y_mm"]) + shift_along * float(jdir[1]), 1)
                            if _workspace_reach_error(edge_tx, edge_ty) is None:
                                ctx.last_hover_target_xy = (edge_tx, edge_ty)
                                h3d["edge_servo_shift_mm"] = round(shift_along, 1)
                                h3d["target_graze_mm"] = g_target
                                ctx.hover_3d_refinement = {
                                    **h3d,
                                    "refined_target_xy_mm": [edge_tx, edge_ty],
                                    "refined_roll_deg": roll_val,
                                }
                    # 若为细矮/扁平物体（深度无前景或出现深度尖刺，如笔/卡片/薄件），
                    # 用悬停 RGB 帧沿真实张合轴做 <4ms 自适应色差边缘实测，动态补齐固定爪到物体边缘的贴边闭环！
                    elif (
                        not off_center_grasp
                        and h3d.get("reason")
                        in ("no_hover_foreground", "spurious_depth_spike", "slender_cluster_too_small", "height_conflicts_with_footprint")
                        and not is_tall_clipped_conflict
                        and ctx.primary_camera
                    ):
                        try:
                            from so101.domain.rgbd_perception import (
                                compute_graze_margin_mm,
                                measure_hover_rgb_jaw_edges_mm,
                            )

                            rgb_hover_jpg = _cam_hub.capture_jpeg(ctx.primary_camera, fresh=True)
                            rgb_edge = measure_hover_rgb_jaw_edges_mm(
                                rgb_hover_jpg,
                                hover_ticks_now,
                                ctx.handeye_calib,
                                (hover_obj_x, hover_obj_y),
                                expected_width_mm=obj_w,
                                object_height_mm=float(obj_h_opt or 12.0),
                                cross_band_mm=max(18.0, min(32.0, obj_w * 0.9 + 8.0)),
                            )
                            if isinstance(rgb_edge, dict) and rgb_edge.get("reliable"):
                                res_h["hover_rgb_edge"] = rgb_edge
                                open_span_rgb = effective_open_span_mm()
                                live_clear_rgb = float(rgb_edge["s_fixed_mm"])
                                live_mov_rgb = float(rgb_edge["s_moving_mm"])
                                live_span_rgb = float(rgb_edge["span_mm"])
                                tip_live_rgb = kinematics.fk_ticks(hover_ticks_now)
                                reach_r_rgb = math.hypot(float(tip_live_rgb["x_mm"]), float(tip_live_rgb["y_mm"]))
                                droop_pad_rgb = max(0.0, min(1.5, (reach_r_rgb - 250.0) * 0.025))
                                g_target_rgb = round(
                                    compute_graze_margin_mm(max(live_span_rgb, obj_w), open_span_rgb) + droop_pad_rgb, 1
                                )
                                shift_rgb = live_clear_rgb - g_target_rgb
                                new_mov_rgb = open_span_rgb - (live_mov_rgb - shift_rgb)
                                if (
                                    4.0 <= live_span_rgb <= open_span_rgb - 12.0
                                    and isinstance(rgb_edge.get("fixed_edge_xy_mm"), (list, tuple))
                                    and isinstance(rgb_edge.get("moving_edge_xy_mm"), (list, tuple))
                                ):
                                    fe_rgb = rgb_edge["fixed_edge_xy_mm"]
                                    me_rgb = rgb_edge["moving_edge_xy_mm"]
                                    ctx.hover_jaw_edges_xy_mm = ((float(fe_rgb[0]), float(fe_rgb[1])), (float(me_rgb[0]), float(me_rgb[1])))
                                if (
                                    4.0 <= live_span_rgb <= open_span_rgb - 12.0
                                    and abs(shift_rgb) <= 16.0
                                    and new_mov_rgb >= 12.0
                                    and (live_clear_rgb < g_target_rgb - 1.2 or live_clear_rgb > g_target_rgb + 2.5)
                                ):
                                    jdir_rgb = rgb_edge.get("jaw_dir_xy") or [0.0, 0.0]
                                    edge_tx_rgb = round(float(tip_live_rgb["x_mm"]) + shift_rgb * float(jdir_rgb[0]), 1)
                                    edge_ty_rgb = round(float(tip_live_rgb["y_mm"]) + shift_rgb * float(jdir_rgb[1]), 1)
                                    if _workspace_reach_error(edge_tx_rgb, edge_ty_rgb) is None:
                                        ctx.last_hover_target_xy = (edge_tx_rgb, edge_ty_rgb)
                                        rgb_edge["edge_servo_shift_mm"] = round(shift_rgb, 1)
                                        rgb_edge["target_graze_mm"] = g_target_rgb
                                        ctx.hover_3d_refinement = {
                                            **rgb_edge,
                                            "refined_target_xy_mm": [edge_tx_rgb, edge_ty_rgb],
                                            "refined_roll_deg": roll_val,
                                        }
                        except Exception as exc:
                            logger.debug("悬停 RGB 边缘检测跳过: %s", exc)
                elif float(h3d.get("delta_norm_mm", 999.0)) <= 36.0:
                    delta_norm_h3 = float(h3d.get("delta_norm_mm", 999.0))
                    # 当悬停 3D 实测可靠（|table_bias_mm| <= 18mm）且非偏心抓点时，直接对齐正上方真实 3D 中心；
                    # 若悬停物高与扫描位实测一致（确认锁在同一物体而非邻物），纠偏上限放宽至 24mm，否则保持保守的 16mm 上限。
                    abs_h3_bias = abs(float(h3d.get("table_bias_mm", 0.0) or 0.0))
                    c_h3 = h3d.get("center_xy_mm")
                    eff_c_h3 = c_h3
                    if (
                        not off_center_grasp
                        and abs(roll_val) >= 45.0
                        and isinstance(depth_target_meta, dict)
                        and bool(depth_target_meta.get("reliable"))
                        and isinstance(c_h3, (list, tuple))
                        and len(c_h3) == 2
                    ):
                        jedge_pre = h3d.get("jaw_edge_3d")
                        jdir_pre = jedge_pre.get("jaw_dir_xy") if isinstance(jedge_pre, dict) else None
                        if isinstance(jdir_pre, (list, tuple)) and len(jdir_pre) == 2:
                            jx_pre, jy_pre = float(jdir_pre[0]), float(jdir_pre[1])
                            jh_pre = math.hypot(jx_pre, jy_pre)
                            if jh_pre > 0.5:
                                ux_j, uy_j = jx_pre / jh_pre, jy_pre / jh_pre
                                cx_j, cy_j = -uy_j, ux_j
                                dx_c = float(c_h3[0]) - hover_obj_x
                                dy_c = float(c_h3[1]) - hover_obj_y
                                d_along = dx_c * ux_j + dy_c * uy_j
                                d_cross = dx_c * cx_j + dy_c * cy_j
                                if 6.0 < abs(d_cross) <= 28.0:
                                    d_cross_eff = max(-5.0, min(5.0, d_cross))
                                    eff_c_h3 = [
                                        round(hover_obj_x + d_along * ux_j + d_cross_eff * cx_j, 1),
                                        round(hover_obj_y + d_along * uy_j + d_cross_eff * cy_j, 1),
                                    ]
                                    delta_norm_h3 = math.hypot(d_along, d_cross_eff)
                                    h3d["roll_cross_bias_clamped_mm"] = round(d_cross - d_cross_eff, 1)
                    h3_h_val = float(h3d.get("height_mm", 0.0) or 0.0)
                    h3_height_matches_scan = (
                        depth_measured_h is None
                        or abs(h3_h_val - float(depth_measured_h)) <= max(12.0, float(depth_measured_h) * 0.45)
                    )
                    max_xy_shift_mm = 24.0 if h3_height_matches_scan else 16.0
                    if (
                        not off_center_grasp
                        and abs_h3_bias <= 18.0
                        and 3.0 <= delta_norm_h3 <= max_xy_shift_mm
                        and isinstance(eff_c_h3, (list, tuple))
                        and len(eff_c_h3) == 2
                        and _workspace_reach_error(float(eff_c_h3[0]), float(eff_c_h3[1]), local_z) is None
                    ):
                        ref_cx, ref_cy = round(float(eff_c_h3[0]), 1), round(float(eff_c_h3[1]), 1)
                        h3d["xy_shift_applied"] = True
                    else:
                        ref_cx, ref_cy = hover_obj_x, hover_obj_y
                        h3d["xy_shift_applied"] = False
                    ref_w = float(h3d["width_mm"])
                    raw_h3_w = ref_w
                    ref_l = float(h3d.get("length_mm", ref_w))
                    ref_max = float(h3d.get("max_span_mm", ref_l) or ref_l)
                    ref_h = float(h3d["height_mm"])
                    has_short_roll = has_axis_arg or (
                        isinstance(auto_roll_meta, dict) and bool(auto_roll_meta.get("rotated"))
                    )
                    h3_has_short = ((ref_l / max(1.0, ref_w)) >= 1.24 and (ref_l - ref_w) >= 6.0) or (
                        (ref_l / max(1.0, ref_w)) >= 1.12
                        and (ref_l - ref_w) >= 5.0
                        and (ref_max - ref_w) >= 8.5
                        and ref_w <= ref_max * 0.85
                    )
                    if not (has_short_roll or off_center_grasp or h3_has_short) and ref_l > ref_w and (ref_l / max(1.0, ref_w)) <= 1.24:
                        cap_l = float(footprint_meta["long_mm"]) * 1.05 if footprint_meta is not None else ref_l
                        ref_w = round(max(ref_w, min(ref_l, cap_l)), 1)
                        h3d["width_mm"] = ref_w
                    # 若悬停近距盲区/自遮挡把高大物体顶部截矮（明显低于无遮挡的扫描位 3D 实测），保留扫描位完整尺寸防止压低抓深撞桌
                    if depth_measured_h is not None and ref_h < depth_measured_h * 0.75:
                        ref_h = round(float(depth_measured_h), 1)
                        h3d["height_mm"] = ref_h
                        if not (has_axis_arg or off_center_grasp) and ref_w < obj_w * 0.90:
                            ref_w = round(float(obj_w), 1)
                            h3d["width_mm"] = ref_w
                    # 反方向护栏：若悬停近距噪点/自反射把物高虚抬远超无遮挡扫描 3D 与 VLM 估值（如 68mm 物体报出 88mm），回退至可靠扫描高度
                    elif (
                        depth_measured_h is not None
                        and ref_h > depth_measured_h * 1.55 + 12.0
                        and (vlm_h_orig is None or ref_h > float(vlm_h_orig) * 1.15 + 4.0)
                    ):
                        ref_h = round(float(depth_measured_h), 1)
                        h3d["height_mm"] = ref_h
                    # 无论是否 off_center_grasp，沿实际张合轴实测到的局部真实跨度都应约束宽度下界，避免局部 PCA 切片腰斩宽度导致定爪挤进物体
                    jedge_span_check = h3d.get("jaw_edge_3d")
                    if isinstance(jedge_span_check, dict):
                        live_span_check = float(jedge_span_check.get("span_mm", 0.0))
                        if 6.0 <= live_span_check <= 98.0 and live_span_check > ref_w:
                            ref_w = round(live_span_check, 1)
                            h3d["width_mm"] = ref_w
                    # 悬停近距局部月牙自遮挡护栏：若无遮挡扫描位已通过 3D 实测出明显更宽的跨度（如 68mm），
                    # 严禁悬停残缺月牙把物体宽度砍半（如 35mm）导致定爪直落物体内部
                    has_scan_3d_width = (scan_jaw_edge_meta is not None) or (
                        isinstance(depth_target_meta, dict) and bool(depth_target_meta.get("reliable"))
                    )
                    if not (has_axis_arg or off_center_grasp) and has_scan_3d_width and obj_w > ref_w * 1.30 + 6.0:
                        ref_w = round(max(ref_w, obj_w * 0.90), 1)
                        h3d["width_mm"] = ref_w
                    # 偏心重心抓点：若局部 3D 宽度明显大于 VLM 局部抓宽，保留局部跨度，但不低于沿张合轴实测跨度
                    if off_center_grasp and ref_w > obj_w * 1.30 + 6.0:
                        jedge_span_floor = float(jedge_span_check.get("span_mm", 0.0)) if isinstance(jedge_span_check, dict) else 0.0
                        ref_w = round(max(obj_w, jedge_span_floor if 6.0 <= jedge_span_floor <= 98.0 else 0.0), 1)
                        h3d["width_mm"] = ref_w
                    # 悬停 3D 宽度与单应脚印交叉保护：若悬停宽度明显虚胖，优先回落至单应短边
                    if footprint_meta is not None and not off_center_grasp:
                        fp_long = float(footprint_meta["long_mm"])
                        fp_short = float(footprint_meta["short_mm"])
                        if ref_w > fp_long * 1.25 + 8.0:
                            ref_w = round(max(fp_short, min(ref_w, fp_long)), 1)
                            h3d["width_mm"] = ref_w
                    rec_roll_cand = h3d.get("recommended_roll_deg")
                    if rec_roll_cand is not None:
                        scan_roll_locked = (
                            (has_axis_arg and off_center_grasp)
                            or (
                                isinstance(auto_roll_meta, dict)
                                and auto_roll_meta.get("source") == "scan_3d_obb"
                                and bool(auto_roll_meta.get("rotated"))
                            )
                        )
                        if scan_roll_locked or (off_center_grasp and not (ref_l / max(1.0, raw_h3_w) >= 1.55)):
                            # 扫描位 3D 旋转框已完成短边转腕或偏心局部非细长切片时，保持当前规划腕角，防止局部裁断扭歪
                            rec_roll_cand = None
                            h3d["recommended_roll_deg"] = None
                            h3d["roll_suppressed_reason"] = "axis_or_off_center_locked"
                        else:
                            # 仅对真正各向同性的近圆物（长宽比 <1.22 且全向跨度差 <7mm）或严重月牙遮挡才抑制转腕；
                            # 若近距高置信悬停 3D 已清晰检出强细长结构且当前未转腕跨度偏宽，信任近距 3D 不被远景模糊扫描误压制。
                            scan_is_isotropic = (
                                isinstance(depth_target_meta, dict)
                                and bool(depth_target_meta.get("reliable"))
                                and (
                                    float(depth_target_meta.get("length_mm", 0.0))
                                    / max(1.0, float(depth_target_meta.get("width_mm", 1.0)))
                                    < 1.22
                                )
                                and float(depth_target_meta.get("span_saving_mm", 0.0) or 0.0) < 7.0
                            )
                            h3_jaw_span = (
                                float(jedge_span_check.get("span_mm", 0.0) or 0.0)
                                if isinstance(jedge_span_check, dict)
                                else 0.0
                            )
                            hover_high_conf_elongated = (
                                int(h3d.get("fg_points", 0) or 0) >= 1200
                                and float(h3d.get("valid_ratio", 0.0) or 0.0) >= 0.70
                                and float(h3d.get("elongation", ref_l / max(1.0, raw_h3_w)) or 1.0) >= 1.35
                                and float(h3d.get("span_saving_mm", 0.0) or 0.0) >= 14.0
                                and h3_jaw_span > 0.0
                                and (h3_jaw_span >= 50.0 or raw_h3_w <= h3_jaw_span * 0.80)
                            )
                            if hover_high_conf_elongated:
                                scan_is_isotropic = False
                            scan_max_span = 0.0
                            if isinstance(depth_target_meta, dict) and bool(depth_target_meta.get("reliable")):
                                scan_max_span = float(
                                    depth_target_meta.get("max_span_mm")
                                    or depth_target_meta.get("length_mm")
                                    or depth_target_meta.get("width_mm")
                                    or 0.0
                                )
                            elif isinstance(scan_jaw_edge_meta, dict):
                                scan_max_span = float(scan_jaw_edge_meta.get("span_mm", 0.0) or 0.0)
                            hover_overall_span = max(ref_max, ref_l, raw_h3_w)
                            hover_width_clipped = scan_max_span > 0.0 and hover_overall_span < scan_max_span * 0.72
                            if scan_is_isotropic or hover_width_clipped:
                                rec_roll_cand = None
                                h3d["recommended_roll_deg"] = None
                                h3d["roll_suppressed_reason"] = "isotropic_or_clipped_hover"
                            elif (
                                abs(float(rec_roll_cand) - roll_val) < 22.0
                                or (
                                    float(h3d.get("elongation", ref_l / max(1.0, raw_h3_w)) or 1.0) < 1.28
                                    and (h3_jaw_span <= 0.0 or h3_jaw_span < 54.0)
                                )
                            ):
                                rec_roll_cand = None
                                h3d["recommended_roll_deg"] = None
                                h3d["roll_suppressed_reason"] = "small_hover_roll_delta"
                    ref_roll = float(rec_roll_cand) if rec_roll_cand is not None else roll_val
                    if rec_roll_cand is not None and abs(ref_roll - roll_val) > 6.0 and 6.0 <= raw_h3_w <= 98.0:
                        ref_w = round(raw_h3_w, 1)
                        h3d["width_mm"] = ref_w
                        ctx.hover_jaw_edges_xy_mm = None
                    open_span_now = effective_open_span_mm()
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
                    # 悬停实时 3D 固定爪贴边闭环：直接按实测「当前定爪尖 → 物体固定爪侧真实外缘」净距微调，
                    # 使固定爪刚好擦着外缘下降（防顶边又防偏太远导致动爪包不住）；
                    # 偏心抓取模式下放开“定爪侧净隙不足时外退”保底，同时把真实外缘坐标写入上下文供下探闭环复用
                    jedge = h3d.get("jaw_edge_3d")
                    if isinstance(jedge, dict) and abs(ref_roll - roll_val) <= 6.0:
                        from so101.domain.rgbd_perception import compute_graze_margin_mm

                        live_clear = float(jedge.get("s_fixed_mm", 0.0))
                        live_mov = float(jedge.get("s_moving_mm", 0.0))
                        live_span = float(jedge.get("span_mm", ref_w))
                        tip_live = kinematics.fk_ticks(hover_ticks_now)
                        reach_r = math.hypot(float(tip_live["x_mm"]), float(tip_live["y_mm"]))
                        droop_pad = max(0.0, min(1.5, (reach_r - 250.0) * 0.025))
                        g_target = round(compute_graze_margin_mm(max(live_span, ref_w), open_span_now) + droop_pad, 1)
                        # 与下探阶段净隙口径保持一致（计入指身斜度 inward_h），杜绝「悬停拉近 → 下探又推远」
                        try:
                            wrist_live = kinematics.fk_wrist_tf_ticks(hover_ticks_now)
                            inward_h = _fixed_jaw_inward_mm(
                                tip_live,
                                wrist_live,
                                local_z + max(12.0, ref_h * 0.85, max(live_span, ref_w) * 0.65),
                            )
                        except Exception:
                            inward_h = 0.0
                        min_tip_clear = min(
                            11.5,
                            min(6.8, compute_fixed_jaw_clearance_mm(max(live_span, ref_w), open_span_now))
                            + droop_pad
                            + inward_h,
                        )
                        g_target = round(max(g_target, min_tip_clear), 1)
                        jdir = jedge.get("jaw_dir_xy") or [0.0, 0.0]
                        jx, jy = float(jdir[0]), float(jdir[1])
                        fe_3d = jedge.get("fixed_edge_xy_mm")
                        me_3d = jedge.get("moving_edge_xy_mm")
                        scan_fe_xy = (
                            scan_jaw_edge_meta.get("fixed_edge_xy_mm")
                            if isinstance(scan_jaw_edge_meta, dict)
                            else None
                        )
                        has_scan_fe = isinstance(scan_fe_xy, (list, tuple)) and len(scan_fe_xy) == 2
                        scan_fe_proj_drift = (
                            (float(fe_3d[0]) - float(scan_fe_xy[0])) * jx
                            + (float(fe_3d[1]) - float(scan_fe_xy[1])) * jy
                            if (
                                has_scan_fe
                                and math.hypot(jx, jy) > 0.5
                                and isinstance(fe_3d, (list, tuple))
                                and len(fe_3d) == 2
                            )
                            else 0.0
                        )
                        if 6.0 <= live_span <= open_span_now - 10.0 and isinstance(fe_3d, (list, tuple)) and isinstance(me_3d, (list, tuple)):
                            if scan_fe_proj_drift <= 6.0:
                                ctx.hover_jaw_edges_xy_mm = ((float(fe_3d[0]), float(fe_3d[1])), (float(me_3d[0]), float(me_3d[1])))
                            else:
                                h3d["hover_edge_inward_drift_mm"] = round(scan_fe_proj_drift, 1)
                            # 双向校核 ref_tx/ref_ty 相对实测外缘的净隙：过近则外退防撞边，过远(>g_target+2.5mm)则主动拉近贴边；
                            # 若扫描位已有无下垂真外缘（或悬停桌面偏置偏大），严禁正向拉近突破扫描安全净隙以免把定爪拉进物体内部。
                            eff_fe = scan_fe_xy if (has_scan_fe and scan_fe_proj_drift > 6.0) else fe_3d
                            ref_edge_gap = (float(eff_fe[0]) - ref_tx) * jx + (float(eff_fe[1]) - ref_ty) * jy
                            if math.hypot(jx, jy) > 0.5 and (ref_edge_gap < g_target - 1.2 or ref_edge_gap > g_target + 2.5):
                                shift_ref = ref_edge_gap - g_target  # 正=拉近物体，负=远离物体
                                if abs(shift_ref) <= 40.0 and (open_span_now - (live_span + g_target)) >= 6.0:
                                    shift_ref = max(-28.0, min(28.0, shift_ref))
                                    if shift_ref > 0.0:
                                        if has_scan_fe:
                                            scan_edge_gap = (
                                                (float(scan_fe_xy[0]) - ref_tx) * jx
                                                + (float(scan_fe_xy[1]) - ref_ty) * jy
                                            )
                                            shift_ref = min(shift_ref, max(0.0, scan_edge_gap - g_target))
                                        elif abs_h3_bias >= 8.0:
                                            shift_ref = min(shift_ref, 6.0)
                                    if abs(shift_ref) > 0.5:
                                        cand_tx = round(ref_tx + shift_ref * jx, 1)
                                        cand_ty = round(ref_ty + shift_ref * jy, 1)
                                        if _workspace_reach_error(cand_tx, cand_ty) is None:
                                            ref_tx, ref_ty = cand_tx, cand_ty
                                            h3d["edge_servo_shift_mm"] = round(shift_ref, 1)
                                            h3d["target_graze_mm"] = g_target
                        shift_along = live_clear - g_target
                        if shift_along > 0.0 and math.hypot(jx, jy) > 0.5:
                            if has_scan_fe:
                                scan_edge_gap_tip = (
                                    (float(scan_fe_xy[0]) - float(tip_live["x_mm"])) * jx
                                    + (float(scan_fe_xy[1]) - float(tip_live["y_mm"])) * jy
                                )
                                shift_along = min(shift_along, max(0.0, scan_edge_gap_tip - g_target))
                            elif abs_h3_bias >= 8.0:
                                shift_along = min(shift_along, 6.0)
                        new_mov_clear = open_span_now - (live_mov - shift_along)
                        need_shift = (live_clear < g_target - 1.2) or (live_clear > g_target + 2.5)
                        if (
                            6.0 <= live_span <= open_span_now - 8.0
                            and abs(shift_along) > 0.5
                            and abs(shift_along) <= 24.0
                            and new_mov_clear >= 6.0
                            and need_shift
                            and not h3d.get("xy_shift_applied")
                            and "edge_servo_shift_mm" not in h3d
                        ):
                            edge_tx = round(float(tip_live["x_mm"]) + shift_along * jx, 1)
                            edge_ty = round(float(tip_live["y_mm"]) + shift_along * jy, 1)
                            if _workspace_reach_error(edge_tx, edge_ty) is None:
                                ref_tx, ref_ty = edge_tx, edge_ty
                                h3d["edge_servo_shift_mm"] = round(shift_along, 1)
                                h3d["target_graze_mm"] = g_target
                        elif (
                            6.0 <= live_span <= open_span_now - 8.0
                            and not need_shift
                            and not h3d.get("xy_shift_applied")
                            and "edge_servo_shift_mm" not in h3d
                        ):
                            # 当前悬停爪尖相对实测固定爪外缘净隙已在理想贴边区间内，直接锚定实时爪尖坐标，
                            # 防止被重算的 ref_tx/ref_ty 拉偏或拉进物体内部
                            ref_tx = round(float(tip_live["x_mm"]), 1)
                            ref_ty = round(float(tip_live["y_mm"]), 1)
                            h3d["target_graze_mm"] = g_target
                    if _workspace_reach_error(ref_tx, ref_ty) is None:
                        ctx.last_hover_target_xy = (ref_tx, ref_ty)
                        ctx.last_pick_obj_xy_mm = (ref_cx, ref_cy)
                        ctx.hover_obj_center_xy_mm = (ref_cx, ref_cy)
                        ctx.held_object_width_mm = ref_w
                        # 远端桌面负偏置/尖刺裁切可能把 30mm+ 粗立体物压矮成 ~11mm，无扫描测高时避免拿严重截矮高度覆盖 VLM 估值
                        hover_h_truncated = (
                            depth_measured_h is None
                            and vlm_h_orig is not None
                            and float(vlm_h_orig) >= 24.0
                            and ref_w >= 26.0
                            and ref_h < float(vlm_h_orig) * 0.55
                        )
                        if not hover_h_truncated:
                            ctx.held_object_height_mm = ref_h
                            ctx.depth_measured_height_mm = ref_h
                        else:
                            h3d["height_suppressed_reason"] = "truncated_hover_height"
                            ctx.depth_measured_height_mm = None
                        ctx.size_measured_by_homography = True
                        ctx.hover_3d_refinement = {
                            **h3d,
                            "refined_target_xy_mm": [round(ref_tx, 1), round(ref_ty, 1)],
                            "refined_roll_deg": ref_roll,
                        }
                        # D405 高置信 3D 锁定：
                        # - 常规抓点偏差 <=12mm（或纠偏后高置信 <=22mm）直接无缝自动垂降；
                        # - 偏心抓点（off_center_grasp）若已高置信锁定前景且偏差 <=14mm（或已完成贴边伺服 <=20mm），同样放行连贯垂降；
                        # - 重试（consecutive_empty_grasps == 1）时若悬停 3D 已高置信对准（<=10mm，或主动纠偏+物高一致 <=22mm），不再空中硬停发呆。
                        edge_servo_applied = (
                            isinstance(h3d.get("edge_servo_shift_mm"), (int, float))
                            and abs(float(h3d["edge_servo_shift_mm"])) <= 22.0
                        )
                        off_center_auto_ok = (
                            off_center_grasp
                            and ctx.consecutive_empty_grasps == 0
                            and (delta_norm_h3 <= 14.0 or (edge_servo_applied and delta_norm_h3 <= 20.0))
                            and int(h3d.get("fg_points", 0)) >= 800
                            and float(h3d.get("valid_ratio", 0.0)) >= 0.65
                        )
                        normal_auto_ok = (
                            (not off_center_grasp)
                            and (
                                ctx.consecutive_empty_grasps == 0
                                or (
                                    ctx.consecutive_empty_grasps == 1
                                    and int(h3d.get("fg_points", 0)) >= 800
                                    and float(h3d.get("valid_ratio", 0.0)) >= 0.70
                                    and h3_height_matches_scan
                                    and (
                                        delta_norm_h3 <= 10.0
                                        or (bool(h3d.get("xy_shift_applied")) and delta_norm_h3 <= 22.0)
                                    )
                                )
                            )
                            and float(h3d.get("valid_ratio", 0.0)) >= 0.45
                            and int(h3d.get("fg_points", 0)) >= 120
                            and (
                                delta_norm_h3 <= 12.0
                                or (bool(h3d.get("xy_shift_applied")) and delta_norm_h3 <= 16.0)
                                or (
                                    bool(h3d.get("xy_shift_applied"))
                                    and h3_height_matches_scan
                                    and int(h3d.get("fg_points", 0)) >= 400
                                    and float(h3d.get("valid_ratio", 0.0)) >= 0.65
                                    and delta_norm_h3 <= 22.0
                                )
                            )
                        )
                        auto_descend_ok = (
                            args.get("auto_descend", True) is not False
                            and (normal_auto_ok or off_center_auto_ok)
                            and not res_h.get("blocked")
                            and not ctx.abort_fn()()
                            and 5.0 <= ref_h <= 115.0
                            and 8.0 <= ref_w <= 82.0
                            and not bool(h3d.get("is_hollow_container"))
                        )
                        if auto_descend_ok:
                            auto_dp_args: dict[str, Any] = {
                                "object_height_mm": ref_h,
                                "why": "D405高置信3D锁定自动垂降抓取",
                                "_fast_approach": True,
                            }
                            _attach_auto_place_args(auto_dp_args, ref_h)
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
        # 兜底极速闭环：仅当悬停确实未报明显偏心（未检出 >12mm 偏差）且扫描物高与 VLM 无大幅冲突时才自动垂降，
        # 否则留在悬停位核验正上方（防止 3c49ef0ee9ca 偏 20mm 仍盲降抓空）
        h3_fallback = res_h.get("hover_3d_servo")
        h3_fb_drifted = (
            isinstance(h3_fallback, dict)
            and int(h3_fallback.get("fg_points", 0)) >= 100
            and float(h3_fallback.get("delta_norm_mm", 0.0) or 0.0) > 12.0
        )
        scan_h_outlier = (
            vlm_h_orig is not None
            and obj_h_opt is not None
            and float(vlm_h_orig) <= 35.0
            and float(obj_h_opt) > float(vlm_h_orig) * 1.9
        )
        fb_allowed_reasons = (
            ("inside_min_stereo_range", "height_exceeds_tip_z", "low_valid_ratio")
            if from_cached_scan
            else ("no_hover_foreground", "inside_min_stereo_range", "height_exceeds_tip_z", "low_valid_ratio")
        )
        if (
            args.get("auto_descend", True) is not False
            and not off_center_grasp
            and not h3_fb_drifted
            and not scan_h_outlier
            and ctx.consecutive_empty_grasps == 0
            and not res_h.get("blocked")
            and not ctx.abort_fn()()
            and isinstance(depth_target_meta, dict)
            and depth_target_meta.get("reliable")
            and float(depth_target_meta.get("valid_ratio", 0.0)) >= 0.65
            and int(depth_target_meta.get("fg_points", 0)) >= 500
            and obj_h_opt is not None
            and 5.0 <= float(obj_h_opt) <= 115.0
            and 8.0 <= float(obj_w) <= 82.0
            and isinstance(h3_fallback, dict)
            and (
                h3_fallback.get("reason") in fb_allowed_reasons
                or (
                    h3_fallback.get("reason") == "height_conflicts_with_footprint"
                    and int(h3_fallback.get("fg_points", 0)) >= 200
                    and float(h3_fallback.get("delta_norm_mm", 999.0)) <= 12.0
                )
            )
        ):
            scan_ref_h = float(obj_h_opt)
            ctx.depth_measured_height_mm = scan_ref_h
            auto_dp_args_fb: dict[str, Any] = {
                "object_height_mm": scan_ref_h,
                "why": "扫描位D405高置信锁定自动垂降抓取",
                "_fast_approach": True,
            }
            _attach_auto_place_args(auto_dp_args_fb, scan_ref_h)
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

        # 细矮/薄小物体（如螺丝、薄片 <8mm，深度无前景但悬停 RGB 边缘检测已可靠锁定）：
        # 直接连贯贴桌垂降抓取，避免悬停在细小物体正上方傻等 3~6s LLM 复核。
        rgb_edge_fb = res_h.get("hover_rgb_edge")
        if (
            args.get("auto_descend", True) is not False
            and not off_center_grasp
            and ctx.consecutive_empty_grasps == 0
            and not res_h.get("blocked")
            and not ctx.abort_fn()()
            and isinstance(rgb_edge_fb, dict)
            and bool(rgb_edge_fb.get("reliable"))
            and 4.0 <= float(rgb_edge_fb.get("span_mm", 0.0) or 0.0) <= 75.0
            and abs(float(rgb_edge_fb.get("edge_servo_shift_mm", 0.0) or 0.0)) <= 16.0
        ):
            rgb_ref_h = round(max(5.0, min(15.0, float(obj_h_opt or 8.0))), 1)
            auto_dp_args_rgb: dict[str, Any] = {
                "object_height_mm": rgb_ref_h,
                "why": "悬停RGB边缘锁定扁矮物体自动贴桌抓取",
                "_fast_approach": True,
            }
            _attach_auto_place_args(auto_dp_args_rgb, rgb_ref_h)
            hover_ticks_rgb = ctx.read_ticks_now()
            dp_out, dp_move_s, dp_done, dp_succ, dp_hold = _dp().dispatch_tool_call(
                ctx, "descend_and_pick", auto_dp_args_rgb, hover_ticks_rgb
            )
            h_s = float(res_h.get("elapsed_s", 0.0))
            merged_rgb = {
                **res_h,
                **dp_out,
                "auto_descend": True,
                "auto_descend_source": "hover_rgb_edge",
                "hover_elapsed_s": round(h_s, 2),
                "elapsed_s": round(h_s + float(dp_move_s), 2),
            }
            return merged_rgb, round(h_s + float(dp_move_s), 2), dp_done, dp_succ, dp_hold
    return res_h, float(res_h.get("elapsed_s", 0.0)), False, False, False


