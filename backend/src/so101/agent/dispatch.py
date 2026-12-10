"""Agent 工具调度门面：参数校验、物理防摔/防空放前置护栏、ToolRegistry 派发与失败归因。

原 2346 行单文件已按职责拆分为：
- `context.py`：会话上下文 `SessionContext`
- `tool_registry.py`：统一工具注册表 `ToolRegistry`（单点声明 Schema / 校验器 / 前置护栏 / 处理器）
- `handlers/{control,gripper,hover,pick,place,cartesian,helpers}.py`：按功能分组的工具处理器
本模块保留完整向后兼容导出与集中安全护栏。
"""
from __future__ import annotations

from typing import Any

from so101 import kinematics
from so101.agent.context import SessionContext
import so101.agent.handlers  # noqa: F401 - 触发内置工具注册
from so101.agent.handlers.helpers import (
    _CONTAINER_INSTR_RE,
    _COVER_OR_STACK_RE,
    _OPEN_CONTAINER_DROP_RE,
    _extract_place_axis_uv,
    _fuse_homography_object_size,
    _is_depth_height_plausible,
    _is_off_center_grasp,
    _record_held_axis_from_grasp,
    _resolve_auto_grasp_roll,
    _resolve_auto_place_roll,
    _workspace_reach_error,
)
from so101.agent.harness import classify_failure_tag, validate_tool_call
from so101.agent.tool_registry import ToolReturn, tool_registry
from so101.agent.verifier import verify_done
from so101.domain.agent import AgentRunSpec
from so101.domain.rgbd_perception import (
    analyze_hover_target_3d,
    measure_container_rim_3d,
    measure_scan_target_3d,
)
from so101.motion import execute_gripper, execute_safe_trajectory, read_arm_ticks, safe_move_to_preset
from so101.motion.calibrated_pick import (
    compute_fixed_jaw_clearance_mm,
    execute_descend_and_pick,
    execute_hover_xy,
    execute_pick_and_place_xy,
    execute_pick_xy,
    execute_place_here,
    execute_place_xy,
)


def dispatch_tool_call(
    ctx: SessionContext,
    tool_name: str,
    raw_args: dict[str, Any],
    curr_ticks: dict[int, int],
) -> ToolReturn:
    """执行单个工具调用并统一附加失败归因标签 `failure_tag`。"""
    out, move_s, is_done, done_ok, holding_now = _dispatch_inner(ctx, tool_name, raw_args, curr_ticks)
    tag = classify_failure_tag(tool_name, out)
    if tag:
        out["failure_tag"] = tag
    return out, move_s, is_done, done_ok, holding_now


def _dispatch_inner(
    ctx: SessionContext,
    tool_name: str,
    args: dict[str, Any],
    curr_ticks: dict[int, int],
) -> ToolReturn:
    curr_pose = kinematics.fk_ticks(curr_ticks)
    val = validate_tool_call(tool_name, args, surface_z_mm=ctx.surface_z_mm)
    if not val.ok:
        ctx.metrics.guardrail_blocks += 1
        return {
            "ok": False,
            "guardrail_blocked": True,
            "ungraspable": val.ungraspable,
            "error": val.error,
            "achieved": curr_pose,
        }, 0.0, False, False, ctx.last_holding
    args = val.sanitized_args

    spec = tool_registry.get(tool_name)
    if spec is None:
        return {"error": f"未知工具: {tool_name}", "achieved": curr_pose}, 0.0, False, False, ctx.last_holding

    curr_g_tick = curr_ticks.get(6, kinematics.gripper_open_tick())
    holding_live = ctx.last_holding or (ctx.close_commanded and kinematics.is_gripper_holding(curr_g_tick))

    # 防摔硬护栏（由工具声明 requires_empty_gripper 驱动）
    if holding_live and spec.requires_empty_gripper:
        ctx.metrics.guardrail_blocks += 1
        return {
            "ok": False,
            "guardrail_blocked": True,
            "holding": True,
            "error": (
                f"安全拦截：当前夹爪正持物（tick={curr_g_tick}, holding=true），严禁调用 `{tool_name}` 张爪导致物体从高空摔落！"
                "若要将手中物体稳稳放到桌面，请调用 `place_here(place_height_mm=...)`；若要放到指定位置/杯中，请调用 `place_pixel`；"
                "若画面确认爪内实际为空（疑似误判持物），请先调用 `close_gripper` 闭合自检清除误判，再继续抓取。"
            ),
            "achieved": curr_pose,
        }, 0.0, False, False, True

    # 防空飞放置硬护栏（由工具声明 requires_holding 驱动）
    if not holding_live and spec.requires_holding:
        ctx.metrics.guardrail_blocks += 1
        return {
            "ok": False,
            "guardrail_blocked": True,
            "holding": False,
            "placed": False,
            "error": (
                f"安全拦截：当前夹爪为空（tick={curr_g_tick}, holding=false），并未夹起物体，严禁空爪调用 `{tool_name}` 飞向放置点！"
                "请先观察最新画面，微调对准后重新调用 `descend_and_pick`（或调用 `scan_tabletop` 重新定位），确认 `holding=true` 后再放置。"
            ),
            "achieved": curr_pose,
        }, 0.0, False, False, False

    return spec.handler(ctx, args, curr_ticks)


__all__ = [
    "AgentRunSpec",
    "SessionContext",
    "ToolReturn",
    "tool_registry",
    "dispatch_tool_call",
    "_dispatch_inner",
    "_CONTAINER_INSTR_RE",
    "_COVER_OR_STACK_RE",
    "_OPEN_CONTAINER_DROP_RE",
    "_extract_place_axis_uv",
    "_fuse_homography_object_size",
    "_is_depth_height_plausible",
    "_is_off_center_grasp",
    "_record_held_axis_from_grasp",
    "_resolve_auto_grasp_roll",
    "_resolve_auto_place_roll",
    "_workspace_reach_error",
    "analyze_hover_target_3d",
    "measure_container_rim_3d",
    "measure_scan_target_3d",
    "compute_fixed_jaw_clearance_mm",
    "execute_descend_and_pick",
    "execute_gripper",
    "execute_safe_trajectory",
    "execute_hover_xy",
    "execute_pick_and_place_xy",
    "execute_pick_xy",
    "execute_place_here",
    "execute_place_xy",
    "read_arm_ticks",
    "safe_move_to_preset",
    "verify_done",
]
