"""会话收尾与位姿切换类工具：done / scan_tabletop / go_home / park_out_of_view。"""
from __future__ import annotations

from typing import Any

from so101 import kinematics
from so101.agent.context import SessionContext
from so101.agent.handlers.helpers import _dp, _holding_live
from so101.agent.tool_registry import ToolReturn, tool_registry


@tool_registry.register("done", category="control")
def handle_done(ctx: SessionContext, args: dict[str, Any], curr_ticks: dict[int, int]) -> ToolReturn:
    curr_pose = kinematics.fk_ticks(curr_ticks)
    ok = bool(args.get("success", False))
    summary = str(args.get("summary") or ("任务已完成" if ok else "任务停止"))
    if not ok:
        return {
            "ok": True,
            "done": True,
            "success": False,
            "verify_ok": True,
            "summary": summary,
        }, 0.0, True, False, ctx.last_holding
    pose_now = kinematics.fk_ticks(ctx.read_ticks_now())
    check = _dp().verify_done(
        success=True,
        instruction=ctx.active_instruction or ctx.spec.instruction,
        blocked=ctx.last_blocked,
        aborted=ctx.abort_fn()(),
        close_commanded=ctx.close_commanded,
        last_holding=ctx.last_holding,
        ever_held=ctx.ever_held,
        z_mm=pose_now["z_mm"],
        grasp_z=ctx.grasp_z,
        placed_ok=ctx.placed_ok,
    )
    if not check.ok:
        return {
            "ok": True,
            "done": False,
            "success": False,
            "verify_ok": False,
            "reason": check.reason,
            "evidence": check.evidence,
            "summary": check.reason,
        }, 0.0, False, False, ctx.last_holding
    return {
        "ok": True,
        "done": True,
        "success": True,
        "verify_ok": True,
        "reason": check.reason,
        "evidence": check.evidence,
        "summary": summary,
    }, 0.0, True, True, ctx.last_holding


@tool_registry.register("scan_tabletop", category="control")
def handle_scan_tabletop(ctx: SessionContext, args: dict[str, Any], curr_ticks: dict[int, int]) -> ToolReturn:
    curr_pose = kinematics.fk_ticks(curr_ticks)
    curr_g_tick = curr_ticks.get(6, kinematics.gripper_open_tick())
    holding_live = _holding_live(ctx, curr_ticks)
    # 防遮挡硬护栏：若本任务已在空爪扫描位拍过无遮挡全景图（已永久保留在上下文第 1 帧）或已预记录放置坐标，
    # 严禁持物回扫描位隔着被夹物体重读被遮挡的杯口/盘子（会导致 30~50mm 偏位！）
    if holding_live and (ctx.has_initial_empty_scan or ctx.saved_place_uv is not None):
        ctx.metrics.guardrail_blocks += 1
        saved_hint = (
            f"后端已记住空爪扫描位预记录的放置目标坐标 (u={ctx.saved_place_uv[0]}, v={ctx.saved_place_uv[1]})，"
            if ctx.saved_place_uv is not None
            else "上下文第 1 帧已永久保留空爪无遮挡扫描位高清原图，"
        )
        return {
            "ok": False,
            "guardrail_blocked": True,
            "holding": True,
            "saved_place_uv": list(ctx.saved_place_uv) if ctx.saved_place_uv is not None else None,
            "error": (
                f"防遮挡拦截：当前腕部夹爪正持物（会严重遮挡腕部相机镜头导致杯口坐标偏位 30~50mm），禁止调用 `scan_tabletop`！"
                f"{saved_hint}请直接从中读取精确目的地 (u, v) 并调用 `place_pixel(u, v, place_height_mm=...)`。"
            ),
            "achieved": curr_pose,
        }, 0.0, False, False, True

    move_s = 0.0
    ctx.clear_hover_state()
    ctx.size_measured_by_homography = False
    if ctx.scan_ticks_map is not None:
        scan_target = dict(ctx.scan_ticks_map)
        scan_target[6] = curr_g_tick
        if ctx.dry_arm is not None:
            mr_sc = ctx.dry_arm.move_to_ticks(scan_target)
            move_s = mr_sc.elapsed_s
            ctx.at_scan_pose = True
            ctx.last_blocked = False
        elif ctx.bus is not None:
            _, mr_sc = _dp().safe_move_to_preset(
                ctx.bus,
                curr_ticks,
                scan_target,
                abort_fn=ctx.abort_fn(),
                enable_gravity_trim=True,
                settle_after_s=0.14,
            )
            move_s = mr_sc.elapsed_s
            ctx.at_scan_pose = (not mr_sc.aborted) and (not mr_sc.blocked)
            ctx.last_blocked = bool(mr_sc.blocked)
    new_ticks = ctx.read_ticks_now()
    return {
        "ok": ctx.handeye_calib is not None,
        "calibrated": ctx.handeye_calib is not None,
        "at_scan_pose": ctx.at_scan_pose,
        "surface_z_mm": ctx.surface_z_mm,
        "holding": holding_live,
        "placed": ctx.placed_ok,
        "note": "已回到标定扫描位，下一帧将提供带 0..1000 网格的新画面。"
        if ctx.handeye_calib is not None
        else "尚未完成手眼标定，请使用 move_relative / move_to 视觉对准。",
        "achieved": kinematics.fk_ticks(new_ticks),
        "joints_deg": kinematics.joints_deg_from_ticks(new_ticks),
    }, round(move_s, 2), False, False, holding_live


@tool_registry.register("go_home", category="control")
def handle_go_home(ctx: SessionContext, args: dict[str, Any], curr_ticks: dict[int, int]) -> ToolReturn:
    curr_pose = kinematics.fk_ticks(curr_ticks)
    curr_g_tick = curr_ticks.get(6, kinematics.gripper_open_tick())
    holding_live = _holding_live(ctx, curr_ticks)
    if ctx.get_home_ticks is not None:
        raw_home = ctx.get_home_ticks()
        if not raw_home:
            return {
                "ok": False,
                "at_home": False,
                "blocked": True,
                "aborted": False,
                "holding": holding_live,
                "error": "尚未示教初始位姿，请先前往「主页 → 示教序列」示教并记录一次初始位姿后再执行安全归位。",
                "achieved": curr_pose,
            }, 0.0, False, False, holding_live
        home_target = dict(raw_home)
    else:
        home_target = {**kinematics.SAFE_HOME_TICKS, 6: kinematics.gripper_open_tick()}
    if holding_live:
        home_target[6] = curr_g_tick
    ctx.at_scan_pose = False
    if ctx.dry_arm is not None:
        mr_h = ctx.dry_arm.move_to_ticks(home_target)
    else:
        assert ctx.bus is not None
        _, mr_h = _dp().safe_move_to_preset(
            ctx.bus, curr_ticks, home_target, abort_fn=ctx.abort_fn()
        )
    ctx.last_blocked = bool(mr_h.blocked)
    if not mr_h.aborted and not mr_h.blocked:
        ctx.at_home_after_task = True
    return {
        "ok": not mr_h.aborted,
        "at_home": not mr_h.aborted and not mr_h.blocked,
        "blocked": mr_h.blocked,
        "aborted": mr_h.aborted,
        "holding": holding_live,
        "achieved": mr_h.achieved_pose,
        "joints_deg": kinematics.joints_deg_from_ticks(mr_h.achieved_ticks),
    }, mr_h.elapsed_s, False, False, holding_live


@tool_registry.register("park_out_of_view", category="control")
def handle_park_out_of_view(ctx: SessionContext, args: dict[str, Any], curr_ticks: dict[int, int]) -> ToolReturn:
    curr_g_tick = curr_ticks.get(6, kinematics.gripper_open_tick())
    holding_live = _holding_live(ctx, curr_ticks)
    ctx.at_scan_pose = False
    # 按各轴标定角换算侧移避让位，保持 J5 当前腕翻角，兼容不同装机偏置
    park_target = {
        1: kinematics.joint_deg_to_tick(1, 60.0),
        2: kinematics.joint_deg_to_tick(2, -40.0),
        3: kinematics.joint_deg_to_tick(3, 45.0),
        4: kinematics.joint_deg_to_tick(4, 65.0),
        5: int(curr_ticks.get(5, kinematics.joint_deg_to_tick(5, 0.0))),
        6: curr_g_tick if holding_live else kinematics.gripper_open_tick(),
    }
    if ctx.dry_arm is not None:
        mr = ctx.dry_arm.move_to_ticks(park_target)
    else:
        assert ctx.bus is not None
        _, mr = _dp().safe_move_to_preset(
            ctx.bus, curr_ticks, park_target, abort_fn=ctx.abort_fn()
        )
    ctx.last_blocked = bool(mr.blocked)
    return {
        "parked": True,
        "blocked": mr.blocked,
        "aborted": mr.aborted,
        "achieved": mr.achieved_pose,
        "joints_deg": kinematics.joints_deg_from_ticks(mr.achieved_ticks),
    }, mr.elapsed_s, False, False, ctx.last_holding


