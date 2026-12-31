"""Agent 闭环主循环层：观测 → VLM 决策（含格式容错原地重试 1 次）→ 工具调度 → 护栏/卡死收口与落库。"""
from __future__ import annotations

import base64
from concurrent.futures import ThreadPoolExecutor
import json
import logging
import math
import re
import threading
import time
from typing import Any, Callable

from so101 import kinematics
from so101.agent.crop_refiner import (
    _REFINE_PLACE_TOOLS,
    _extract_refine_uv_fallback,
    _refine_pick_pixel_crop,
    _refine_place_pixel_crop,
)
from so101.agent.dispatch import SessionContext, dispatch_tool_call
from so101.agent.llm_caller import (
    _call_llm_abortable,
    _call_llm_with_format_retry,
    _compact_tool_result_for_llm,
)
from so101.agent.handlers.helpers import _CONTAINER_INSTR_RE
from so101.agent.harness import HarnessMetrics, LoopGuard, validate_tool_call
from so101.agent.observe import (
    ObservationFrame,
    build_observation,
    build_observation_text,
    format_depth_context_note,
    is_hover_3d_xy_aligned,
)
from so101.agent.planning import SubtaskRunner, is_complex_instruction, plan_complex_task
from so101.agent.prompts import build_system_prompt, prune_message_images
from so101.agent.sim import DryRunArm
from so101.agent.state import state
from so101.agent.tools import AGENT_TOOLS
from so101.agent.verifier import is_place_instruction
from so101.agent.verifier import _PICK_PATTERN, verify_done
from so101.domain.agent import AgentRunSpec
from so101.domain.vision import (
    check_handeye_reprojection,
    draw_local_zoom_crop,
    load_handeye_calibration,
)
from so101.hardware.camera_hub import camera_hub
from so101.domain.handeye_6dof import (
    check_jaw_watchdog_drift,
    fit_live_table_plane_ransac,
    is_6dof_calib,
    refresh_6dof_calib_for_pose,
)
from so101.domain.rgbd_perception import (
    build_elevation_map,
    verify_depth_region_delta,
    verify_depth_scale_mm,
)
from so101.hardware.depth_cam import depth_hub
from so101.hardware.runtime import runtime
from so101.hardware.servo_bus import ServoBus
from so101.integrations.llm import call_llm_step
from so101.motion import execute_gripper, safe_move_to_preset
from so101.repositories import agent_repo, settings_repo

logger = logging.getLogger(__name__)


def _is_at_scan_pose(
    curr_ticks: dict[int, int] | None,
    scan_ticks_map: dict[int, int] | None,
    *,
    tol_ticks: int = 14,
) -> bool:
    """判断当前 J1~J5 关节是否已在标定扫描位容差内（忽略夹爪 J6）。"""
    if not curr_ticks or not scan_ticks_map:
        return False
    for sid in (1, 2, 3, 4, 5):
        if sid not in curr_ticks or sid not in scan_ticks_map:
            return False
        if abs(int(curr_ticks[sid]) - int(scan_ticks_map[sid])) > tol_ticks:
            return False
    return True


def _is_hover_edge_confirmed(ctx: SessionContext) -> bool:
    """仅当悬停 3D/RGB 真实测得安全外缘且未出现 >16mm 大偏差时，才允许隐藏红线并关闭悬停思考直下。"""
    if isinstance(ctx.hover_3d_refinement, dict):
        if "delta_norm_mm" in ctx.hover_3d_refinement:
            return is_hover_3d_xy_aligned(ctx.hover_3d_refinement)
        return bool(ctx.hover_3d_refinement.get("reliable"))
    return ctx.hover_jaw_edges_xy_mm is not None


def _rotation(key: str) -> int:
    try:
        return int(settings_repo.get(key) or 0)
    except ValueError:
        return 0



def run_closed_loop(
    session_id: str,
    spec: AgentRunSpec,
    cfg: dict[str, str],
    *,
    get_bus: Callable[[], ServoBus],
    get_ticks: Callable[[], dict[int, int]],
    append_step: Callable[[str, dict[str, Any], dict[str, bytes] | None], None],
    get_home_ticks: Callable[[], dict[int, int] | None] | None = None,
    recorder_hook: Any | None = None,
) -> None:
    cruise_z = kinematics.DEFAULT_CRUISE_Z
    grasp_z = kinematics.DEFAULT_GRASP_Z

    primary_rotation = _rotation("camera_rotation")
    primary_camera = (settings_repo.get("camera_device") or "").strip()
    dry_arm: DryRunArm | None = None
    bus: ServoBus | None = None
    scan_ticks_map: dict[int, int] | None = None
    abort_event = state.abort_event
    db_writer = ThreadPoolExecutor(max_workers=1, thread_name_prefix="agent-db")
    final_status = "failed"
    final_summary = "未完成任务"
    depth_keepalive_token: str | None = None

    try:
        if not spec.dry_run and not primary_camera:
            raise RuntimeError("未配置腕部相机，请先前往「相机」页面选择设备")
        if not spec.dry_run and primary_camera:
            try:
                depth_keepalive_token = depth_hub.acquire_keepalive(primary_camera)
            except Exception:
                depth_keepalive_token = None
        if spec.dry_run:
            try:
                init_ticks = get_ticks()
            except Exception as exc:
                logger.warning("Dry-Run 初始化位置读取失败，使用安全归位: %s", exc)
                init_ticks = dict(kinematics.SAFE_HOME_TICKS)
            dry_arm = DryRunArm(init_ticks)
        else:
            bus = get_bus()
            init_ticks = get_ticks()

        init_g_tick = init_ticks.get(6, kinematics.gripper_open_tick())
        init_holding = kinematics.is_gripper_holding(init_g_tick)
        # 急停冻结半开或上一次抓起后人工取走物体，都会让夹爪停在持物刻度区间内但实际空爪；
        # 真机启动前执行一次温和闭合探爪（闭合动作绝不掉物）：若空爪会顺滑合到底部 (<hold_min) 彻底清除假持物死锁；
        # 若爪内真有物体则会轻触回退泄压并物理确认 holding=True。
        if init_holding and bus is not None and not spec.dry_run and not abort_event.is_set():
            try:
                chk = execute_gripper(bus, open_gripper=False, timeout_s=2.4, abort_fn=abort_event.is_set)
                init_g_tick = int(chk.get("gripper_tick", init_g_tick))
                init_ticks = dict(init_ticks)
                init_ticks[6] = init_g_tick
                init_holding = bool(chk.get("holding", False))
                logger.info(
                    "启动夹爪闭合自检完成: tick=%d -> holding=%s",
                    init_g_tick,
                    init_holding,
                )
            except Exception as exc:
                logger.warning("启动夹爪闭合自检失败（按空爪处理）: %s", exc)
                init_holding = False

        handeye_calib = load_handeye_calibration()
        handeye_reproj_alert = ""
        if handeye_calib is not None:
            reproj = check_handeye_reprojection(handeye_calib)
            if not reproj["ok"]:
                handeye_reproj_alert = str(reproj.get("warning") or "手眼标定回投自检未通过，已降级为 move_relative")
                logger.warning(handeye_reproj_alert)
                handeye_calib = None

        surface_z_mm: float | None = None
        table_plane: list[float] | None = None
        scan_ticks_map: dict[int, int] | None = None
        at_scan_pose = False
        if handeye_calib is not None:
            if handeye_calib.get("surface_z_mm") is not None:
                surface_z_mm = float(handeye_calib["surface_z_mm"])
                grasp_z = surface_z_mm + 18.0
                cruise_z = min(kinematics.Z_MAX_MM, max(cruise_z, surface_z_mm + 95.0))
            if isinstance(handeye_calib.get("table_plane"), list) and len(handeye_calib["table_plane"]) == 3:
                table_plane = [float(v) for v in handeye_calib["table_plane"]]
            raw_st = handeye_calib.get("scan_ticks")
            if isinstance(raw_st, dict) and len(raw_st) >= 5:
                scan_ticks_map = {int(k): int(v) for k, v in raw_st.items()}
                if not init_holding:
                    # 与回扫描位机械臂运动并行预热配对深度流，到位后零冷启动延迟
                    if not spec.dry_run and primary_camera:
                        try:
                            _, _dw, _dh, _drot = camera_hub.get_camera_params_for_device(primary_camera)
                            threading.Thread(
                                target=depth_hub.warmup_for_rgb,
                                args=(primary_camera,),
                                kwargs={"width": _dw, "height": _dh, "rotate": _drot},
                                daemon=True,
                                name="depth-warmup",
                            ).start()
                        except Exception:
                            pass
                    scan_target = dict(scan_ticks_map)
                    scan_target[6] = init_g_tick
                    if _is_at_scan_pose(init_ticks, scan_ticks_map):
                        logger.debug("启动时机械臂已在扫描位附近，跳过重复回扫")
                        at_scan_pose = True
                    elif bus is not None:
                        _, mr_scan = safe_move_to_preset(
                            bus,
                            init_ticks,
                            scan_target,
                            abort_fn=abort_event.is_set,
                            enable_gravity_trim=True,
                            settle_after_s=0.14,
                        )
                        init_ticks = dict(mr_scan.achieved_ticks)
                        at_scan_pose = not mr_scan.aborted
                    elif dry_arm is not None:
                        dry_arm.move_to_ticks(scan_target)
                        at_scan_pose = True

        is_place_task = is_place_instruction(spec.instruction)
        is_pick_only = bool(re.search(r"抓|拿|夹|拾取|pick|grab|grasp", spec.instruction, re.IGNORECASE)) and not is_place_task
        wants_home = bool(re.search(r"初始|归位|回位|复位|原位|home|reset", spec.instruction, re.IGNORECASE))

        subtask_runner = SubtaskRunner(spec.instruction)
        needs_planner = is_complex_instruction(spec.instruction)
        planner_checked = False
        first_empty_scan_b64: str | None = None
        first_empty_scan_img_bytes: bytes | None = None
        scan_epoch = 0
        subtask_prefetches: dict[tuple[int, int], dict[str, Any]] = {}
        completed_scan_picks: list[tuple[str, tuple[float, float]]] = []
        dest_anchors: dict[str, tuple[float, float]] = {}
        verified_dest_anchors: set[str] = set()
        effective_max_motion_s = float(spec.max_motion_s)

        ctx = SessionContext(
            spec=spec,
            bus=bus,
            dry_arm=dry_arm,
            init_ticks=init_ticks,
            handeye_calib=handeye_calib,
            surface_z_mm=surface_z_mm,
            table_plane=table_plane,
            scan_ticks_map=scan_ticks_map,
            cruise_z=cruise_z,
            grasp_z=grasp_z,
            get_home_ticks=get_home_ticks,
            metrics=HarnessMetrics(),
            at_scan_pose=at_scan_pose,
            close_commanded=init_holding,
            last_holding=init_holding,
            ever_held=init_holding and not is_pick_only,
            held_object_width_mm=kinematics.estimate_jaw_opening_mm(init_g_tick) if init_holding else None,
            has_initial_empty_scan=bool(at_scan_pose and not init_holding),
            primary_camera=primary_camera,
            abort_event=abort_event,
            active_instruction=spec.instruction,
            auto_return_scan_on_finish=bool(
                recorder_hook is not None
                and getattr(recorder_hook, "auto_return_scan", True)
                and not spec.dry_run
                and not wants_home
            ),
            refine_pixel_fn=(
                None
                if spec.dry_run
                else (
                    lambda raw_jpg, u0, v0, why_txt, target_h=0.0: _refine_place_pixel_crop(
                        cfg,
                        raw_jpg,
                        u0,
                        v0,
                        why_txt,
                        instruction=subtask_runner.current_instruction(),
                        abort_event=abort_event,
                        target_height_mm=target_h,
                    )
                )
            ),
            refine_pick_fn=(
                None
                if spec.dry_run
                else (
                    lambda raw_jpg, u0, v0, why_txt, object_width_mm=25.0: _refine_pick_pixel_crop(
                        cfg,
                        raw_jpg,
                        u0,
                        v0,
                        why_txt,
                        instruction=subtask_runner.current_instruction(),
                        abort_event=abort_event,
                        object_width_mm=object_width_mm,
                    )
                )
            ),
        )
        loop_guard = LoopGuard()

        def _should_fuse_post_release_scan() -> bool:
            has_cached = bool(first_empty_scan_b64 and ctx.has_initial_empty_scan)
            if subtask_runner.next_needs_rescan(has_cached_scan=has_cached):
                return True
            if not ctx.auto_return_scan_on_finish:
                return False
            return not (subtask_runner.active and subtask_runner.has_next)

        def _build_dest_anchor_note(
            cur_dest: str,
            anchors: dict[str, tuple[float, float]],
        ) -> str:
            cur_d = (cur_dest or "").strip()
            if not cur_d or not anchors:
                return ""
            parts: list[str] = []
            if cur_d in anchors:
                su, sv = anchors[cur_d]
                parts.append(
                    f"【同目的地坐标参考】本阶段目的地「{cur_d}」前序已投放于 ({su:.0f},{sv:.0f})，请继续投向该容器内部中心附近。"
                )
            other_items = [
                f"「{k}」@({uv[0]:.0f},{uv[1]:.0f})"
                for k, uv in anchors.items()
                if k and k != cur_d
            ]
            if other_items:
                parts.append(
                    "【防混框禁区】以下坐标属于其他类别容器，本阶段严禁将 place_u/place_v 或 place_pixel 落在其附近或两容器隔墙上："
                    + "、".join(other_items)
                    + "。"
                )
            return "\n".join(parts) + ("\n" if parts else "")

        def _build_cached_scan_user_content(
            *,
            step_no: int,
            instruction: str,
            is_place: bool,
            wants_home_flag: bool,
            curr_ticks: dict[int, int],
            curr_pose: dict[str, Any],
            picked_markers: list[tuple[str, tuple[float, float]]],
            scan_b64: str,
            stage_steps: list[dict[str, Any]] | None = None,
            dest_anchor_note: str = "",
        ) -> list[dict[str, Any]]:
            obs_text = build_observation_text(
                step_idx=step_no,
                instruction=instruction,
                curr_ticks=curr_ticks,
                curr_pose=curr_pose,
                holding_est=False,
                at_scan_pose=False,
                held_object_width_mm=None,
                surface_z_mm=ctx.surface_z_mm,
                table_plane=ctx.table_plane,
                is_place_task=is_place,
                placed_ok=False,
                ever_held=False,
                wants_home=wants_home_flag,
                at_home_after_task=False,
                grasp_z=ctx.grasp_z,
                max_motion_s=effective_max_motion_s,
                motion_used=motion_used,
                recent_steps=stage_steps or [],
                last_motion_alert="",
                has_initial_empty_scan=True,
                saved_place_uv=None,
                reusing_cached_scan=True,
            )
            picked_note = ""
            if picked_markers:
                picked_items = "、".join(
                    f"{t}@({uv[0]:.0f},{uv[1]:.0f})" for t, uv in picked_markers
                )
                picked_note = f"【已搬走标记：以下位置对应物体已在前序阶段搬走，严禁重复抓取：{picked_items}】\n"
            return [
                {"type": "text", "text": obs_text},
                {
                    "type": "text",
                    "text": (
                        picked_note
                        + dest_anchor_note
                        + "【初始空爪扫描位全景图（无遮挡，已标定 0..1000 网格；请直接从此图读取本阶段待抓目标的 (u, v) 与对应目的地 (place_u, place_v)，直接调用 hover_pixel 飞往下一目标，无需回扫描位）】"
                    ),
                },
                {
                    "type": "image_url",
                    "image_url": {"url": f"data:image/jpeg;base64,{scan_b64}"},
                },
            ]

        def _maybe_start_next_subtask_prefetch(
            *,
            cur_tool: str,
            cur_args: dict[str, Any],
            cur_step_idx: int,
            cur_ticks: dict[int, int],
            cur_pose: dict[str, Any],
            cur_epoch: int,
            upfront: bool = False,
        ) -> None:
            if (
                spec.dry_run
                or abort_event.is_set()
                or not (subtask_runner.active and subtask_runner.has_next)
                or not first_empty_scan_b64
                or not ctx.has_initial_empty_scan
            ):
                return
            if not upfront and cur_tool not in ("hover_pixel", "descend_and_pick", "pick_pixel", "place_pixel"):
                return
            cur_title = subtask_runner.current.title if subtask_runner.current else ""
            cur_dest_label = (
                (subtask_runner.current.destination_label or "").strip()
                if subtask_runner.current
                else ""
            )
            cur_uv: tuple[float, float] | None = None
            cur_place_uv: tuple[float, float] | None = None
            if not upfront:
                if cur_tool in ("hover_pixel", "pick_pixel") and "u" in cur_args and "v" in cur_args:
                    try:
                        cur_uv = (round(float(cur_args["u"]), 1), round(float(cur_args["v"]), 1))
                    except (TypeError, ValueError):
                        cur_uv = ctx.last_pick_scan_uv
                    if cur_args.get("place_u") is not None and cur_args.get("place_v") is not None:
                        try:
                            cur_place_uv = (
                                round(float(cur_args["place_u"]), 1),
                                round(float(cur_args["place_v"]), 1),
                            )
                        except (TypeError, ValueError):
                            cur_place_uv = None
                else:
                    cur_uv = ctx.last_pick_scan_uv
                    if cur_tool == "place_pixel" and "u" in cur_args and "v" in cur_args:
                        try:
                            cur_place_uv = (round(float(cur_args["u"]), 1), round(float(cur_args["v"]), 1))
                        except (TypeError, ValueError):
                            cur_place_uv = None
                if cur_place_uv is None and ctx.saved_place_uv is not None:
                    cur_place_uv = ctx.saved_place_uv
            projected_anchors = dict(dest_anchors)
            if cur_dest_label and cur_place_uv is not None:
                projected_anchors.setdefault(cur_dest_label, cur_place_uv)
            surface_z_snap = ctx.surface_z_mm
            for offset in range(1, 5):
                target_idx = subtask_runner._idx + offset
                if target_idx >= len(subtask_runner._subtasks):
                    break
                nxt = subtask_runner._subtasks[target_idx]
                if nxt.goal_type not in ("pick", "pick_place", "move"):
                    continue
                key = (cur_epoch, target_idx)
                if key in subtask_prefetches:
                    continue
                projected_picks = list(completed_scan_picks) + (
                    [(cur_title or f"阶段{target_idx}", cur_uv)] if cur_uv is not None else []
                )
                next_sys_prompt = build_system_prompt(
                    nxt.instruction,
                    camera_view="wrist_eye_in_hand",
                    dry_run=False,
                    camera_rotation=primary_rotation,
                    cruise_z_mm=cruise_z,
                    grasp_z_mm=grasp_z,
                    handeye_calibrated=ctx.handeye_calib is not None,
                    surface_z_mm=surface_z_snap,
                    subtask_note=subtask_runner.build_subtask_prompt_note_for_index(target_idx),
                    depth_available=bool(depth_pair_available or ctx.scan_depth_frame is not None),
                )
                next_user_content = _build_cached_scan_user_content(
                    step_no=cur_step_idx,
                    instruction=nxt.instruction,
                    is_place=(nxt.goal_type in ("place", "pick_place", "cover", "move")),
                    wants_home_flag=(wants_home and (target_idx + 1 >= len(subtask_runner._subtasks))),
                    curr_ticks=dict(cur_ticks),
                    curr_pose=dict(cur_pose),
                    picked_markers=projected_picks,
                    scan_b64=first_empty_scan_b64,
                    dest_anchor_note=_build_dest_anchor_note(nxt.destination_label, projected_anchors),
                )
                pref_messages: list[dict[str, Any]] = [
                    {"role": "system", "content": next_sys_prompt},
                    {"role": "user", "content": next_user_content},
                ]
                done_ev = threading.Event()
                entry: dict[str, Any] = {
                    "subtask_idx": target_idx,
                    "scan_epoch": cur_epoch,
                    "done": done_ev,
                    "result": None,
                }
                subtask_prefetches[key] = entry

                def _run_next_prefetch(
                    _msgs: list[dict[str, Any]] = pref_messages,
                    _entry: dict[str, Any] = entry,
                    _done: threading.Event = done_ev,
                    _sz: float | None = surface_z_snap,
                ) -> None:
                    try:
                        if abort_event.is_set():
                            return
                        res_p = _call_llm_with_format_retry(
                            cfg,
                            _msgs,
                            surface_z_mm=_sz,
                            keep_first_image=False,
                            keep_last_images=1,
                            thinking_budget=384,
                            abort_event=abort_event,
                        )
                        _entry["result"] = res_p
                    except Exception as exc:
                        logger.debug("下一子任务后台预取跳过（回退主循环直调）: %s", exc)
                    finally:
                        _done.set()

                threading.Thread(
                    target=_run_next_prefetch,
                    daemon=True,
                    name=f"next-subtask-{target_idx + 1}",
                ).start()

        if recorder_hook is not None:
            recorder_hook._read_ticks_fallback = ctx.read_ticks_now
            recorder_hook.start()

        depth_pair_available = False
        if not spec.dry_run and primary_camera:
            try:
                depth_pair_available = bool(depth_hub.status_for_rgb(primary_camera).get("available"))
            except Exception:
                depth_pair_available = False

        def _make_system_prompt() -> str:
            return build_system_prompt(
                subtask_runner.current_instruction(),
                camera_view="wrist_eye_in_hand",
                dry_run=spec.dry_run,
                camera_rotation=primary_rotation,
                cruise_z_mm=cruise_z,
                grasp_z_mm=grasp_z,
                handeye_calibrated=handeye_calib is not None,
                surface_z_mm=surface_z_mm,
                subtask_note=subtask_runner.build_subtask_prompt_note(),
                depth_available=bool(depth_pair_available or ctx.scan_depth_frame is not None),
            )

        system_prompt = _make_system_prompt()
        messages: list[dict[str, Any]] = [{"role": "system", "content": system_prompt}]

        step_idx = 0
        subtask_start_step = 0
        inject_initial_scan_once = False
        last_seq_primary = camera_hub.current_seq(primary_camera)
        no_tool_strikes = 0
        done_rejects = 0
        last_motion_alert = handeye_reproj_alert
        watchdog_checked_session = False
        if init_holding and is_pick_only:
            init_hold_note = (
                f"【开机探爪提示】启动闭合自检确认夹爪内确实仍夹有物体（tick={init_g_tick}）。"
                "若要重新抓取桌面目标，请先调用 `place_here(place_height_mm=30)` 稳妥放下当前物体后再抓。"
            )
            last_motion_alert = f"{last_motion_alert}\n{init_hold_note}".strip()

        while True:
            if abort_event.is_set():
                final_status = "aborted"
                final_summary = "用户主动触发急停中断"
                break

            if not spec.dry_run:
                bus_health = runtime.health_snapshot()
                if bus_health.get("level") == "critical":
                    alerts_txt = "；".join(bus_health.get("alerts") or ["硬件异常"])
                    logger.error("Agent 触发硬件健康软停: %s", alerts_txt)
                    runtime.freeze_in_place()
                    final_status = "aborted"
                    final_summary = f"硬件安全保护自动软停：{alerts_txt}"
                    break

            with state.lock:
                motion_used = float(state.data["motion_s"])
                recent_steps = list(state.data["steps"])
            if motion_used >= effective_max_motion_s:
                final_status = "failed"
                final_summary = f"达到总运动时间预算上限 ({effective_max_motion_s:.0f}s)"
                break

            use_cached_scan_fastpath = bool(
                ctx.awaiting_next_pick_from_cached_scan
                and first_empty_scan_b64
                and first_empty_scan_img_bytes is not None
            )
            if step_idx > 0 and not spec.dry_run and not use_cached_scan_fastpath:
                # 各运动原语末尾已包含 0.22s 静置，无需再串行 sleep(0.18)；仅推进帧序确保取到动作完成后的新帧
                last_seq_primary = max(last_seq_primary, camera_hub.current_seq(primary_camera))

            active_instruction = subtask_runner.current_instruction()
            active_is_place = subtask_runner.current_is_place_phase(is_place_task)
            active_wants_home = wants_home and not (subtask_runner.active and subtask_runner.has_next)
            stage_recent_steps = recent_steps[subtask_start_step:]
            ctx.active_instruction = active_instruction

            hover_depth_note = (
                format_depth_context_note(hover_3d_refinement=ctx.hover_3d_refinement)
                if (not ctx.at_scan_pose) and ctx.hover_3d_refinement
                else ""
            )
            parallel_depth_fut = None
            parallel_depth_pool: ThreadPoolExecutor | None = None
            if use_cached_scan_fastpath:
                # 复用首帧全景图直飞下一件：零等待直接构造观测对象，跳过相机取帧与网格重绘
                assert first_empty_scan_b64 is not None and first_empty_scan_img_bytes is not None
                fast_ticks = ctx.read_ticks_now()
                fast_pose = kinematics.fk_ticks(fast_ticks)
                live_thumb = first_empty_scan_img_bytes
                if not spec.dry_run and primary_camera:
                    try:
                        _, _, latest_jpg = camera_hub.latest_jpeg(primary_camera, ensure_running=False)
                        if latest_jpg:
                            live_thumb = latest_jpg
                    except Exception:
                        pass
                cur_dest_fast = (
                    (subtask_runner.current.destination_label or "").strip()
                    if subtask_runner.active and subtask_runner.current is not None
                    else ""
                )
                fast_content = _build_cached_scan_user_content(
                    step_no=step_idx,
                    instruction=active_instruction,
                    is_place=active_is_place,
                    wants_home_flag=active_wants_home,
                    curr_ticks=fast_ticks,
                    curr_pose=fast_pose,
                    picked_markers=completed_scan_picks,
                    scan_b64=first_empty_scan_b64,
                    stage_steps=stage_recent_steps,
                    dest_anchor_note=_build_dest_anchor_note(cur_dest_fast, dest_anchors),
                )
                obs = ObservationFrame(
                    curr_ticks=fast_ticks,
                    curr_pose=fast_pose,
                    holding_est=False,
                    img_primary=live_thumb,
                    img_secondary=None,
                    content=fast_content,
                    seq_primary=last_seq_primary,
                    seq_secondary=0,
                    raw_primary=b"",
                )
            else:
                # 在标定扫描位时，提前与 RGB 观测并行拉起配对深度帧采集，消除 RGB -> Depth 串行等待
                if (
                    ctx.at_scan_pose
                    and depth_pair_available
                    and not spec.dry_run
                    and primary_camera
                    and (not ctx.last_holding or ctx.scan_depth_frame is None)
                ):
                    try:
                        _, _cam_w, _cam_h, _cam_rot = camera_hub.get_camera_params_for_device(primary_camera)
                        _scan_min_ts = time.monotonic()
                        parallel_depth_pool = ThreadPoolExecutor(max_workers=1, thread_name_prefix="scan-depth")
                        parallel_depth_fut = parallel_depth_pool.submit(
                            depth_hub.capture_for_rgb,
                            primary_camera,
                            width=_cam_w,
                            height=_cam_h,
                            rotate=_cam_rot,
                            min_timestamp=_scan_min_ts,
                            timeout_s=1.0,
                            temporal_frames=2,
                        )
                    except Exception:
                        parallel_depth_fut = None
                        if parallel_depth_pool is not None:
                            parallel_depth_pool.shutdown(wait=False)
                            parallel_depth_pool = None
                try:
                    obs = build_observation(
                        step_idx=step_idx,
                        instruction=active_instruction,
                        primary_camera=primary_camera,
                        last_seq_primary=last_seq_primary,
                        dry_run=spec.dry_run,
                        curr_ticks=ctx.read_ticks_now(),
                        at_scan_pose=ctx.at_scan_pose,
                        close_commanded=ctx.close_commanded,
                        held_object_width_mm=ctx.held_object_width_mm,
                        surface_z_mm=ctx.surface_z_mm,
                        table_plane=ctx.table_plane,
                        is_place_task=active_is_place,
                        placed_ok=ctx.placed_ok,
                        ever_held=ctx.ever_held,
                        wants_home=active_wants_home,
                        at_home_after_task=ctx.at_home_after_task,
                        grasp_z=ctx.grasp_z,
                        max_motion_s=effective_max_motion_s,
                        motion_used=motion_used,
                        recent_steps=stage_recent_steps,
                        last_motion_alert=last_motion_alert,
                        has_initial_empty_scan=ctx.has_initial_empty_scan,
                        saved_place_uv=ctx.saved_place_uv,
                        last_holding=ctx.last_holding,
                        depth_context_note=hover_depth_note,
                        hover_edge_confirmed=_is_hover_edge_confirmed(ctx),
                        reusing_cached_scan=ctx.awaiting_next_pick_from_cached_scan,
                    )
                finally:
                    if parallel_depth_pool is not None:
                        parallel_depth_pool.shutdown(wait=False)
            last_seq_primary = obs.seq_primary
            # 缓存最新标定扫描位原图供 place_pixel 局部 3x 放大精读，并接住已并行采集完成的配对深度帧
            scan_scene_3d: list[dict[str, float]] | None = None
            scan_depth_note = ""
            if ctx.at_scan_pose and obs.raw_primary:
                need_scan_depth = False
                if not obs.holding_est:
                    ctx.scan_raw_primary = obs.raw_primary
                    need_scan_depth = True
                    if obs.img_primary:
                        first_empty_scan_img_bytes = obs.img_primary
                        first_empty_scan_b64 = base64.b64encode(obs.img_primary).decode("ascii")
                    scan_epoch += 1
                    subtask_prefetches.clear()
                    completed_scan_picks.clear()
                    dest_anchors.clear()
                    verified_dest_anchors.clear()
                    # 首次空爪扫描位执行 <5ms 腕部相机防碰撞漂移自检（仅温和提示，不打断任务）
                    if not watchdog_checked_session and is_6dof_calib(ctx.handeye_calib):
                        watchdog_checked_session = True
                        try:
                            wd_chk = check_jaw_watchdog_drift(
                                obs.raw_primary,
                                ctx.handeye_calib.get("jaw_watchdog"),
                            )
                            if wd_chk.get("drifted") and wd_chk.get("warning"):
                                logger.warning("腕部相机防碰撞自检预警: %s", wd_chk["warning"])
                                last_motion_alert = f"{last_motion_alert}\n{wd_chk['warning']}".strip()
                        except Exception:
                            pass
                elif ctx.scan_raw_primary is None:
                    ctx.scan_raw_primary = obs.raw_primary
                    need_scan_depth = ctx.scan_depth_frame is None
                if need_scan_depth and not spec.dry_run and primary_camera:
                    try:
                        if parallel_depth_fut is not None:
                            d_frame = parallel_depth_fut.result(timeout=1.1)
                        else:
                            _, cam_w, cam_h, cam_rot = camera_hub.get_camera_params_for_device(primary_camera)
                            d_frame = depth_hub.capture_for_rgb(
                                primary_camera,
                                width=cam_w,
                                height=cam_h,
                                rotate=cam_rot,
                                min_timestamp=time.monotonic(),
                                timeout_s=1.0,
                                temporal_frames=2,
                            )
                        if d_frame is not None:
                            # 6-DoF 标定运行期自适应：用当前扫描位 D405 点云实时 RANSAC 拟合桌面平面（<15ms），
                            # 叠加机身固有下垂曲线并动态合成实时单应，换桌/倾斜桌面/微调扫描位均 0 标定自适应
                            if is_6dof_calib(ctx.handeye_calib):
                                try:
                                    import numpy as _np
                                    from so101.kinematics.fk import fk_wrist_tf_ticks as _fk_w_tf

                                    _scan_t = ctx.read_ticks_now()
                                    if len(_scan_t) >= 5:
                                        _tbw = _np.asarray(_fk_w_tf(_scan_t), dtype=_np.float64).reshape(4, 4)
                                        _tbw[:3, 3] *= 1000.0
                                        _twc = _np.asarray(ctx.handeye_calib["cam_in_ee_tf"], dtype=_np.float64).reshape(4, 4)
                                        _tbc = _tbw @ _twc
                                        _prev_phys = (
                                            ctx.handeye_calib.get("physical_table_plane")
                                            if isinstance(ctx.handeye_calib.get("physical_table_plane"), list)
                                            else None
                                        )
                                        _scan_d_scale = verify_depth_scale_mm(
                                            d_frame.depth_u16,
                                            float(d_frame.depth_scale_mm or 0.1),
                                            ctx.handeye_calib,
                                        )
                                        _r_res = fit_live_table_plane_ransac(
                                            d_frame.depth_u16,
                                            _scan_d_scale,
                                            ctx.handeye_calib["camera_matrix"],
                                            ctx.handeye_calib.get("dist_coeffs"),
                                            _tbc,
                                            calib_image_size=(
                                                int(ctx.handeye_calib.get("image_width") or 640),
                                                int(ctx.handeye_calib.get("image_height") or 480),
                                            ),
                                            depth_z_bias_mm=float(ctx.handeye_calib.get("depth_z_bias_mm") or 0.0),
                                            curr_ticks=_scan_t,
                                            prev_physical_plane=_prev_phys,
                                        )
                                        if _r_res.get("ok"):
                                            _updated_cal = refresh_6dof_calib_for_pose(
                                                ctx.handeye_calib,
                                                scan_ticks=_scan_t,
                                                physical_table_plane=_r_res["physical_table_plane"],
                                            )
                                            ctx.handeye_calib = _updated_cal
                                            ctx.table_plane = _updated_cal.get("table_plane")
                                            if _updated_cal.get("surface_z_mm") is not None:
                                                ctx.surface_z_mm = float(_updated_cal["surface_z_mm"])
                                                ctx.grasp_z = ctx.surface_z_mm + 18.0
                                                ctx.cruise_z = min(
                                                    kinematics.Z_MAX_MM,
                                                    max(ctx.cruise_z, ctx.surface_z_mm + 95.0),
                                                )
                                            logger.info(
                                                "6-DoF 扫描位实时桌面自适应成功: phys_z=%.1fmm tilt=%.2f° inliers=%d (%.0f%%) mad=%.2fmm -> eff_z=%.1fmm",
                                                float(_r_res["physical_z_center_mm"]),
                                                float(_r_res["tilt_deg"]),
                                                int(_r_res["inlier_count"]),
                                                float(_r_res["inlier_ratio"]) * 100.0,
                                                float(_r_res["mad_mm"]),
                                                float(ctx.surface_z_mm or 0.0),
                                            )
                                        else:
                                            logger.debug("6-DoF 实时桌面 RANSAC 跳过（回退上次平面）: %s", _r_res.get("reason"))
                                except Exception as _exc:
                                    logger.debug("6-DoF 实时桌面自适应异常（回退上次平面）: %s", _exc)

                            prev_d = ctx.scan_depth_frame
                            ctx.scan_depth_frame = d_frame
                            ctx.elevation_map = build_elevation_map(d_frame, ctx.handeye_calib)
                            delta_chk: dict[str, Any] | None = None
                            if prev_d is not None and ctx.last_pick_obj_xy_mm is not None:
                                delta_chk = verify_depth_region_delta(
                                    prev_d, d_frame, ctx.handeye_calib, ctx.last_pick_obj_xy_mm
                                )
                                if delta_chk.get("reliable"):
                                    logger.info(
                                        "扫描位 3D 深度差分校验: before=%.1fmm after=%.1fmm removed=%s added=%s",
                                        delta_chk["before_h90_mm"],
                                        delta_chk["after_h90_mm"],
                                        delta_chk["confirmed_removed"],
                                        delta_chk["confirmed_added"],
                                    )
                            if ctx.elevation_map is not None:
                                scan_scene_3d = ctx.elevation_map.extract_scene_height_summary()
                            # 仅把 3D 差分复核透出到普通观测；多物体 3D 场景明细留给复杂任务 Planner，避免简单任务思考模型在 X/Y/跨度数字上长篇英文纠结拖慢推理
                            scan_depth_note = format_depth_context_note(
                                depth_delta_check=delta_chk,
                            )
                            if (
                                scan_depth_note
                                and isinstance(obs.content, list)
                                and obs.content
                                and isinstance(obs.content[0], dict)
                            ):
                                orig_txt = str(obs.content[0].get("text") or "")
                                anchor = "- 当前视角状态："
                                if anchor in orig_txt:
                                    obs.content[0] = {
                                        "type": "text",
                                        "text": orig_txt.replace(anchor, f"{scan_depth_note}\n{anchor}", 1),
                                    }
                                else:
                                    obs.content[0] = {"type": "text", "text": f"{orig_txt}\n{scan_depth_note}"}
                    except Exception as exc:
                        logger.debug("扫描位深度采集跳过（已自动回退 2D 单应）: %s", exc)

            # 仅对复杂指令（如盖/罩/堆叠/多阶段顺序任务）在首帧跑一次轻量高层拆解；简单任务严格零开销直通
            if needs_planner and not planner_checked:
                planner_checked = True
                scan_b64 = base64.b64encode(obs.img_primary).decode("ascii")
                scene_3d = (
                    scan_scene_3d
                    if scan_scene_3d is not None
                    else (
                        ctx.elevation_map.extract_scene_height_summary()
                        if ctx.elevation_map is not None
                        else None
                    )
                )
                plan = plan_complex_task(
                    instruction=spec.instruction,
                    scan_image_b64=scan_b64,
                    cfg=cfg,
                    abort_event=abort_event,
                    llm_caller=lambda c, m, t, **kw: _call_llm_abortable(c, m, abort_event, tools=t, **kw),
                    scene_3d_summary=scene_3d,
                )
                if abort_event.is_set():
                    final_status = "aborted"
                    final_summary = "任务规划期间收到急停指令"
                    break
                if plan.used_planner and not plan.feasible:
                    step_idx += 1
                    infeasible_rec = {
                        "step": step_idx,
                        "tool": "task_planner",
                        "args": {"feasible": False},
                        "thought": plan.infeasible_reason,
                        "result": {"ok": False, "feasible": False, "reason": plan.infeasible_reason},
                        "failure_tag": "infeasible",
                        "xyz": {"x": obs.curr_pose["x_mm"], "y": obs.curr_pose["y_mm"], "z": obs.curr_pose["z_mm"]},
                        "holding": obs.holding_est,
                        "blocked": False,
                        "latency_ms": plan.latency_ms,
                        "move_s": 0.0,
                        "image_url": f"/api/agent/step_image/{session_id}/{step_idx}?camera=primary",
                    }
                    append_step(session_id, infeasible_rec, {"primary": obs.img_primary})
                    final_status = "failed"
                    final_summary = f"无法执行：{plan.infeasible_reason}"
                    break
                if plan.used_planner and plan.already_complete:
                    step_idx += 1
                    complete_rec = {
                        "step": step_idx,
                        "tool": "task_planner",
                        "args": {"feasible": True, "already_complete": True},
                        "thought": "清点桌面全景发现所有目标实物均已位于指定容器内，无需额外搬运。",
                        "result": {"ok": True, "already_complete": True},
                        "xyz": {"x": obs.curr_pose["x_mm"], "y": obs.curr_pose["y_mm"], "z": obs.curr_pose["z_mm"]},
                        "holding": obs.holding_est,
                        "blocked": False,
                        "latency_ms": plan.latency_ms,
                        "move_s": 0.0,
                        "image_url": f"/api/agent/step_image/{session_id}/{step_idx}?camera=primary",
                    }
                    append_step(session_id, complete_rec, {"primary": obs.img_primary})
                    final_status = "success"
                    final_summary = "当前桌面所有待分类实物均已位于指定容器内，任务已完成。"
                    break
                if subtask_runner.activate(plan):
                    effective_max_motion_s = max(
                        effective_max_motion_s,
                        min(150.0, 35.0 * len(plan.subtasks)),
                    )
                    with state.lock:
                        state.data["max_motion_s"] = effective_max_motion_s
                    state.set_plan(subtask_runner.ui_plan())
                    active_instruction = subtask_runner.current_instruction()
                    active_is_place = subtask_runner.current_is_place_phase(is_place_task)
                    active_wants_home = wants_home and not (subtask_runner.active and subtask_runner.has_next)
                    ctx.active_instruction = active_instruction
                    ctx.next_subtask_needs_rescan = _should_fuse_post_release_scan()
                    if (
                        not spec.dry_run
                        and first_empty_scan_b64
                        and ctx.has_initial_empty_scan
                        and subtask_runner.current is not None
                        and subtask_runner.current.goal_type == "pick_place"
                    ):
                        _maybe_start_next_subtask_prefetch(
                            cur_tool="",
                            cur_args={},
                            cur_step_idx=step_idx,
                            cur_ticks=obs.curr_ticks,
                            cur_pose=obs.curr_pose,
                            cur_epoch=scan_epoch,
                            upfront=True,
                        )
                    messages[0] = {"role": "system", "content": _make_system_prompt()}
                    if isinstance(obs.content, list) and obs.content and isinstance(obs.content[0], dict):
                        combined_depth_note = "\n".join(
                            part for part in (hover_depth_note, scan_depth_note) if part and part.strip()
                        )
                        obs.content[0] = {
                            "type": "text",
                            "text": build_observation_text(
                                step_idx=step_idx,
                                instruction=active_instruction,
                                curr_ticks=obs.curr_ticks,
                                curr_pose=obs.curr_pose,
                                holding_est=obs.holding_est,
                                at_scan_pose=ctx.at_scan_pose,
                                held_object_width_mm=ctx.held_object_width_mm,
                                surface_z_mm=ctx.surface_z_mm,
                                table_plane=ctx.table_plane,
                                is_place_task=active_is_place,
                                placed_ok=ctx.placed_ok,
                                ever_held=ctx.ever_held,
                                wants_home=active_wants_home,
                                at_home_after_task=ctx.at_home_after_task,
                                grasp_z=ctx.grasp_z,
                                max_motion_s=effective_max_motion_s,
                                motion_used=motion_used,
                                recent_steps=stage_recent_steps,
                                last_motion_alert=last_motion_alert,
                                has_initial_empty_scan=ctx.has_initial_empty_scan,
                                saved_place_uv=ctx.saved_place_uv,
                                depth_context_note=combined_depth_note,
                                hover_edge_confirmed=_is_hover_edge_confirmed(ctx),
                    reusing_cached_scan=ctx.awaiting_next_pick_from_cached_scan,
                            ),
                        }

            if ctx.awaiting_next_pick_from_cached_scan and first_empty_scan_b64 and isinstance(obs.content, list):
                inject_initial_scan_once = False
                picked_note = ""
                if completed_scan_picks:
                    picked_items = "、".join(
                        f"{t}@({uv[0]:.0f},{uv[1]:.0f})" for t, uv in completed_scan_picks
                    )
                    picked_note = f"【已搬走标记：以下位置对应物体已在前序阶段搬走，严禁重复抓取：{picked_items}】\n"
                cur_dest_live = (
                    (subtask_runner.current.destination_label or "").strip()
                    if subtask_runner.active and subtask_runner.current is not None
                    else ""
                )
                dest_note_live = _build_dest_anchor_note(cur_dest_live, dest_anchors)
                obs.content[1:] = [
                    {
                        "type": "text",
                        "text": (
                            picked_note
                            + dest_note_live
                            + "【初始空爪扫描位全景图（无遮挡，已标定 0..1000 网格；请直接从此图读取本阶段待抓目标的 (u, v) 与对应目的地 (place_u, place_v)，直接调用 hover_pixel 飞往下一目标，无需回扫描位）】"
                        ),
                    },
                    {
                        "type": "image_url",
                        "image_url": {"url": f"data:image/jpeg;base64,{first_empty_scan_b64}"},
                    },
                ]
            elif inject_initial_scan_once and first_empty_scan_b64 and isinstance(obs.content, list):
                inject_initial_scan_once = False
                obs.content.insert(
                    1,
                    {
                        "type": "text",
                        "text": "【初始空爪扫描位全景图（无遮挡，供当前放置/罩扣阶段直接读取目标中心坐标）】",
                    },
                )
                obs.content.insert(
                    2,
                    {
                        "type": "image_url",
                        "image_url": {"url": f"data:image/jpeg;base64,{first_empty_scan_b64}"},
                    },
                )

            last_motion_alert = ""
            messages.append({"role": "user", "content": obs.content})

            # 仅在持物待放置且尚未预记放置坐标时附带第 1 步空爪扫描原图；
            # 有 3D/RGB 外缘确认的悬停复核、已预记坐标的直接放置以及放置后收尾确认均关闭长思考直出工具调用；
            # 若悬停既无 3D 也无 RGB 外缘确认（如透明/细矮物），保留轻量思考预算（384）认真核对固定爪红线禁区防秒回误判
            need_first_scan = bool(
                active_is_place
                and ctx.has_initial_empty_scan
                and obs.holding_est
                and not ctx.placed_ok
                and ctx.saved_place_uv is None
            )
            is_hover_check = bool(
                (not ctx.at_scan_pose)
                and (not ctx.awaiting_next_pick_from_cached_scan)
                and (not obs.holding_est)
                and (not ctx.placed_ok)
            )
            has_hover_edge_sensor = _is_hover_edge_confirmed(ctx)
            is_quick_hover_check = bool(is_hover_check and has_hover_edge_sensor)
            is_quick_saved_place = bool(
                active_is_place
                and obs.holding_est
                and not ctx.placed_ok
                and ctx.saved_place_uv is not None
                and not ctx.last_blocked
            )
            is_quick_step = bool(is_quick_hover_check or is_quick_saved_place or ctx.placed_ok)
            is_simple_or_clear_scan = bool(
                ctx.at_scan_pose
                and ctx.consecutive_empty_grasps == 0
                and (not needs_planner or subtask_runner.active)
            )
            step_thinking_budget = 0 if is_quick_step else (384 if (is_hover_check or is_simple_or_clear_scan) else 768)
            ctx.next_subtask_needs_rescan = _should_fuse_post_release_scan()
            llm_res: dict[str, Any] | None = None
            pref_entry = (
                subtask_prefetches.pop((scan_epoch, subtask_runner._idx), None)
                if ctx.awaiting_next_pick_from_cached_scan
                else None
            )
            if isinstance(pref_entry, dict):
                t_pref_wait = time.monotonic()
                pref_done = pref_entry.get("done")
                if isinstance(pref_done, threading.Event):
                    wait_end = t_pref_wait + 12.0
                    while not pref_done.is_set() and not abort_event.is_set() and time.monotonic() < wait_end:
                        pref_done.wait(timeout=0.05)
                pref_res = pref_entry.get("result")
                pref_wait_ms = int((time.monotonic() - t_pref_wait) * 1000)
                if (
                    isinstance(pref_res, dict)
                    and not pref_res.get("aborted")
                    and pref_res.get("tool_name") in ("hover_pixel", "pick_pixel")
                ):
                    llm_res = pref_res
                    logger.info(
                        "多物品流水线预取命中: 阶段 %d 直接出发 (%s, wait=%dms, orig_lat=%dms)",
                        subtask_runner._idx + 1,
                        pref_res.get("tool_name"),
                        pref_wait_ms,
                        int(pref_res.get("latency_ms", 0)),
                    )
            if llm_res is None:
                llm_res = _call_llm_with_format_retry(
                    cfg,
                    messages,
                    surface_z_mm=ctx.surface_z_mm,
                    keep_first_image=need_first_scan,
                    keep_last_images=1,
                    thinking_budget=step_thinking_budget,
                    enable_thinking=False if is_quick_step else None,
                    abort_event=abort_event,
                )

            step_idx += 1
            tool_name = llm_res["tool_name"]
            tool_args = llm_res["tool_args"]
            thought = llm_res["thought"]
            latency_ms = llm_res["latency_ms"]

            if abort_event.is_set():
                final_status = "aborted"
                final_summary = "模型推理期间收到急停指令"
                break

            # 多容器分类防混框与同目的地一致性护栏：
            # 1) 若不同 destination_label 的放置点落入已占用的其他容器附近（<110 像素），原地纠偏重试 1 次；
            # 2) 若同一 destination_label 的放置点无冲突却大幅漂移（>135 像素），自动回锁至该容器已验证中心。
            if (
                subtask_runner.active
                and subtask_runner.current is not None
                and dest_anchors
                and tool_name in ("hover_pixel", "pick_pixel", "place_pixel")
                and isinstance(tool_args, dict)
            ):
                cur_dest_guard = (subtask_runner.current.destination_label or "").strip()
                pu_k, pv_k = ("u", "v") if tool_name == "place_pixel" else ("place_u", "place_v")
                if cur_dest_guard and tool_args.get(pu_k) is not None and tool_args.get(pv_k) is not None:
                    try:
                        pu_val = float(tool_args[pu_k])
                        pv_val = float(tool_args[pv_k])
                    except (TypeError, ValueError):
                        pu_val = pv_val = -1.0
                    if 0.0 <= pu_val <= 1000.0 and 0.0 <= pv_val <= 1000.0:
                        conflict_other: tuple[str, tuple[float, float], float] | None = None
                        for o_lbl, o_uv in dest_anchors.items():
                            if o_lbl and o_lbl != cur_dest_guard:
                                d_other = math.hypot(pu_val - o_uv[0], pv_val - o_uv[1])
                                if d_other < 110.0 and (conflict_other is None or d_other < conflict_other[2]):
                                    conflict_other = (o_lbl, o_uv, d_other)
                        if conflict_other is not None:
                            o_lbl, o_uv, d_other = conflict_other
                            logger.warning(
                                "防混框护栏拦截: 阶段 %d 目的地「%s」误将放置点 (%.0f, %.0f) 指向其他容器「%s」@(%.0f, %.0f) (dist=%.1f)，触发原地纠偏重试",
                                subtask_runner._idx + 1,
                                cur_dest_guard,
                                pu_val,
                                pv_val,
                                o_lbl,
                                o_uv[0],
                                o_uv[1],
                                d_other,
                            )
                            retry_msgs = list(messages)
                            retry_msgs.append(
                                {
                                    "role": "assistant",
                                    "content": f"拟调用 {tool_name}，放置坐标 ({pu_val:.0f}, {pv_val:.0f})。",
                                }
                            )
                            same_hint = ""
                            if cur_dest_guard in dest_anchors:
                                su, sv = dest_anchors[cur_dest_guard]
                                same_hint = f"（前序同类别容器「{cur_dest_guard}」中心在 ({su:.0f}, {sv:.0f}) 附近）"
                            retry_msgs.append(
                                {
                                    "role": "user",
                                    "content": (
                                        f"【防混框纠偏】你刚才给出的放置坐标 ({pu_val:.0f}, {pv_val:.0f}) 落在了其他类别已使用的容器"
                                        f"「{o_lbl}」@({o_uv[0]:.0f}, {o_uv[1]:.0f}) 内部（仅距 {d_other:.0f} 格）！"
                                        f"本阶段要求放入「{cur_dest_guard}」{same_hint}。"
                                        f"请重新核对扫描网格图，避开「{o_lbl}」及两容器隔墙，重新调用 `{tool_name}` 并将 {pu_k}/{pv_k} 设为「{cur_dest_guard}」内部中心坐标。"
                                    ),
                                }
                            )
                            retry_res = _call_llm_with_format_retry(
                                cfg,
                                retry_msgs,
                                surface_z_mm=ctx.surface_z_mm,
                                keep_first_image=True,
                                keep_last_images=1,
                                thinking_budget=384,
                                abort_event=abort_event,
                            )
                            if abort_event.is_set():
                                final_status = "aborted"
                                final_summary = "模型推理期间收到急停指令"
                                break
                            if retry_res.get("tool_name"):
                                llm_res = retry_res
                                tool_name = retry_res["tool_name"]
                                tool_args = retry_res["tool_args"]
                                thought = retry_res["thought"]
                                latency_ms = int(latency_ms) + int(retry_res.get("latency_ms", 0))
                                pu_k, pv_k = ("u", "v") if tool_name == "place_pixel" else ("place_u", "place_v")
                                if (
                                    isinstance(tool_args, dict)
                                    and tool_args.get(pu_k) is not None
                                    and tool_args.get(pv_k) is not None
                                ):
                                    try:
                                        pu_val = float(tool_args[pu_k])
                                        pv_val = float(tool_args[pv_k])
                                    except (TypeError, ValueError):
                                        pu_val = pv_val = -1.0
                            # 若纠偏后仍冲突且当前目的地已有同类别锚点，强制回锁至同类别锚点兜底
                            if (
                                cur_dest_guard in dest_anchors
                                and isinstance(tool_args, dict)
                                and tool_name in ("hover_pixel", "pick_pixel", "place_pixel")
                                and 0.0 <= pu_val <= 1000.0
                                and 0.0 <= pv_val <= 1000.0
                                and math.hypot(pu_val - o_uv[0], pv_val - o_uv[1]) < 110.0
                            ):
                                su, sv = dest_anchors[cur_dest_guard]
                                logger.warning(
                                    "防混框兜底回锁: 将阶段 %d「%s」放置点 (%.0f, %.0f) 回锁至同类别锚点 (%.0f, %.0f)",
                                    subtask_runner._idx + 1,
                                    cur_dest_guard,
                                    pu_val,
                                    pv_val,
                                    su,
                                    sv,
                                )
                                tool_args[pu_k] = round(su, 1)
                                tool_args[pv_k] = round(sv, 1)
                                pu_val, pv_val = su, sv
                        # 同类别漂移收敛：
                        # - 对已精准验证过的同容器目的地（无阻挡且误差 <=14mm），偏离 >55 格（~25mm）即回锁至框心防擦壁；
                        # - 其他场景超过 >135 格（跨到另一容器）时对齐已有同类别锚点。
                        if (
                            cur_dest_guard in dest_anchors
                            and isinstance(tool_args, dict)
                            and tool_name in ("hover_pixel", "pick_pixel", "place_pixel")
                            and 0.0 <= pu_val <= 1000.0
                            and 0.0 <= pv_val <= 1000.0
                        ):
                            su, sv = dest_anchors[cur_dest_guard]
                            drift_same = math.hypot(pu_val - su, pv_val - sv)
                            is_container_dest = bool(
                                _CONTAINER_INSTR_RE.search(cur_dest_guard)
                                or _CONTAINER_INSTR_RE.search(active_instruction)
                            )
                            same_drift_thresh = (
                                55.0
                                if (is_container_dest and cur_dest_guard in verified_dest_anchors)
                                else 135.0
                            )
                            if drift_same > same_drift_thresh:
                                logger.info(
                                    "同目的地一致化回锁: 阶段 %d「%s」放置点 (%.0f, %.0f) 偏离已验证锚点 (%.0f, %.0f) 达 %.1f 格（阈值 %.0f），自动对齐",
                                    subtask_runner._idx + 1,
                                    cur_dest_guard,
                                    pu_val,
                                    pv_val,
                                    su,
                                    sv,
                                    drift_same,
                                    same_drift_thresh,
                                )
                                tool_args[pu_k] = round(su, 1)
                                tool_args[pv_k] = round(sv, 1)

            if not tool_name:
                no_tool_strikes += 1
                # 只追加 assistant 占位并把纠偏提示注入下一轮观测的 last_motion_alert，杜绝连续两条 user 破坏对话模板
                messages.append({"role": "assistant", "content": "收到，下一轮直接输出工具调用。"})
                last_motion_alert = (
                    "【未调用工具告警】上一轮仅输出了文本推理而未触发工具！请勿输出大段文字分析，"
                    "立即直接调用 1 个工具（如 descend_and_pick / hover_pixel / place_pixel / move_relative / done）。"
                )
                no_tool_record = {
                    "step": step_idx,
                    "tool": "no_tool",
                    "args": {},
                    "thought": thought,
                    "result": {"error": "未输出工具调用", "failure_tag": "error"},
                    "failure_tag": "error",
                    "xyz": {"x": obs.curr_pose["x_mm"], "y": obs.curr_pose["y_mm"], "z": obs.curr_pose["z_mm"]},
                    "holding": obs.holding_est,
                    "blocked": False,
                    "latency_ms": latency_ms,
                    "image_url": f"/api/agent/step_image/{session_id}/{step_idx}?camera=primary",
                }
                step_images = {"primary": obs.img_primary}
                append_step(session_id, no_tool_record, step_images)
                if no_tool_strikes >= 3:
                    final_status = "failed"
                    final_summary = "大模型连续 3 次未返回有效工具调用"
                    break
                continue

            no_tool_strikes = 0
            ctx.metrics.record_llm(latency_ms, llm_res.get("usage"))
            # 流水线并行：在本件抓放物理运动期间后台预推理后续各件目标坐标，实现放下即直飞
            _maybe_start_next_subtask_prefetch(
                cur_tool=tool_name,
                cur_args=tool_args,
                cur_step_idx=step_idx,
                cur_ticks=obs.curr_ticks,
                cur_pose=obs.curr_pose,
                cur_epoch=scan_epoch,
            )
            if recorder_hook is not None:
                recorder_hook.on_tool_start(tool_name)
            try:
                tool_out, move_s, is_done, done_ok, holding_now = dispatch_tool_call(
                    ctx, tool_name, tool_args, obs.curr_ticks
                )
            finally:
                if recorder_hook is not None:
                    recorder_hook.on_tool_end(tool_name, 0.0)
            if recorder_hook is not None and spec.dry_run and move_s > 0.0:
                recorder_hook.on_tool_end(tool_name, move_s)
            ctx.awaiting_next_pick_from_cached_scan = False
            ctx.metrics.record_tool(tool_name, move_s)

            after_pose = tool_out.get("achieved") or kinematics.fk_ticks(ctx.read_ticks_now())
            tcp_tuple = (
                float(after_pose.get("x_mm", 0.0)),
                float(after_pose.get("y_mm", 0.0)),
                float(after_pose.get("z_mm", 0.0)),
            )
            guard_alert = loop_guard.record(
                tool_name,
                tool_args,
                blocked=bool(tool_out.get("blocked", False)),
                unreachable=bool(tool_out.get("unreachable", False)),
                tcp_xyz=tcp_tuple,
                holding=holding_now,
                placed=bool(tool_out.get("placed", False)),
            )

            if (
                (
                    tool_name in ("close_gripper", "descend_and_pick", "pick_pixel", "pick_xy")
                    or (tool_name == "hover_pixel" and bool(tool_out.get("auto_descend")))
                )
                and not holding_now
                and not tool_out.get("placed")
            ):
                grasp_rel = tool_out.get("grasp_height_above_table_mm")
                small_hint = ""
                if (
                    isinstance(grasp_rel, (int, float))
                    and float(grasp_rel) >= 10.0
                    and not tool_out.get("descent_contact")
                ):
                    small_hint = (
                        f"（本步下探高度距桌面约 {float(grasp_rel):.0f}mm 且未触桌，极可能估高擦过小物品顶部！"
                        "若目标为小番茄/圣女果/积木/瓶盖等小物品，请务必将 `object_height_mm` 调低至 18~28mm 并结合画面微调对准）"
                    )
                if tool_out.get("returned_to_scan"):
                    last_motion_alert = (
                        f"【抓空已归位重扫】上一步未夹住物体（holding=false），机械臂已迅速回到初始标定扫描位！{small_hint}"
                        "绝对不要调用 place_pixel / place_here，也无需再调用 scan_tabletop！请直接从当前最新扫描网格图重新读取目标坐标 (u, v) 并调用 hover_pixel 继续抓取。"
                    )
                else:
                    last_motion_alert = (
                        f"【抓空重追告警】上一步未夹住物体（holding=false），物体仍在桌面或略有移位！{small_hint}"
                        "绝对不要调用 place_pixel / place_here 飞向放置点！请观察最新画面微调对准后重抓，或先调用 `scan_tabletop` 重新定位。"
                    )
            elif tool_out.get("blocked"):
                last_motion_alert = (
                    "【阻挡告警】上步运动受阻（blocked=true），物体可能被碰滚移位或触底，请先抬高并以最新画面重新定位。"
                )
            elif tool_out.get("guardrail_blocked"):
                last_motion_alert = f"【安全护栏拦截】{tool_out.get('error', '')}。请修正工具参数后重试。"
            elif tool_name == "done" and tool_out.get("verify_ok") is False:
                ctx.metrics.verify_rejects += 1
                last_motion_alert = f"【完成校验未通过】{tool_out.get('reason', '')}。请继续修正后再调用 done(success=true)。"
            if guard_alert:
                last_motion_alert = f"{last_motion_alert}\n{guard_alert}".strip()

            with state.lock:
                state.data["motion_s"] = round(float(state.data["motion_s"]) + move_s, 2)
                state.data["harness_metrics"] = ctx.metrics.to_dict()

            blocked_flag = bool(tool_out.get("blocked", False))
            failure_tag = str(tool_out.get("failure_tag") or "")
            step_usage = llm_res.get("usage") if isinstance(llm_res.get("usage"), dict) else None
            step_record = {
                "step": step_idx,
                "tool": tool_name,
                "args": tool_args,
                "thought": thought,
                "result": tool_out,
                "failure_tag": failure_tag,
                "xyz": {"x": tcp_tuple[0], "y": tcp_tuple[1], "z": tcp_tuple[2]},
                "holding": holding_now,
                "blocked": blocked_flag,
                "latency_ms": latency_ms,
                "move_s": move_s,
                "image_url": f"/api/agent/step_image/{session_id}/{step_idx}?camera=primary",
            }
            if step_usage:
                step_record["usage"] = step_usage
            step_images = {"primary": obs.img_primary}
            append_step(session_id, step_record, step_images)

            # 异步落库（单工作线程保序），不阻塞下一步观测与推理
            _step_payload = (
                session_id,
                step_idx,
                tool_name,
                json.dumps(tool_args, ensure_ascii=False),
                thought,
                json.dumps(tool_out, ensure_ascii=False),
                tcp_tuple,
                holding_now,
                blocked_flag,
                latency_ms,
            )

            def _persist_step(args_tuple: tuple[Any, ...] = _step_payload) -> None:
                try:
                    agent_repo.add_step(
                        session_id=args_tuple[0],
                        step_index=args_tuple[1],
                        tool_name=args_tuple[2],
                        tool_args_json=args_tuple[3],
                        thought=args_tuple[4],
                        result_json=args_tuple[5],
                        tcp_xyz=args_tuple[6],
                        holding=args_tuple[7],
                        blocked=args_tuple[8],
                        latency_ms=args_tuple[9],
                    )
                except Exception as exc:
                    logger.warning("记录 agent_step 失败: %s", exc)

            db_writer.submit(_persist_step)

            # 复杂任务子阶段物理自动交接：当前子任务达成后清空冗余对话历史、切换到下一原子子指令
            if subtask_runner.active and subtask_runner.has_next:
                finished_subtask_title = subtask_runner.current.title if subtask_runner.current else ""
                finished_dest_label = (
                    (subtask_runner.current.destination_label or "").strip()
                    if subtask_runner.current
                    else ""
                )
                finished_place_uv: tuple[float, float] | None = None
                if (
                    bool(tool_out.get("placed"))
                    and isinstance(tool_out.get("pixel_uv"), (list, tuple))
                    and len(tool_out["pixel_uv"]) == 2
                ):
                    try:
                        finished_place_uv = (
                            round(float(tool_out["pixel_uv"][0]), 1),
                            round(float(tool_out["pixel_uv"][1]), 1),
                        )
                    except (TypeError, ValueError):
                        finished_place_uv = None
                if finished_place_uv is None and ctx.saved_place_uv is not None:
                    finished_place_uv = (
                        round(float(ctx.saved_place_uv[0]), 1),
                        round(float(ctx.saved_place_uv[1]), 1),
                    )
                elif finished_place_uv is None and isinstance(tool_args, dict) and tool_args.get("place_u") is not None and tool_args.get("place_v") is not None:
                    try:
                        finished_place_uv = (
                            round(float(tool_args["place_u"]), 1),
                            round(float(tool_args["place_v"]), 1),
                        )
                    except (TypeError, ValueError):
                        finished_place_uv = None
                rel_err_fin = tool_out.get("release_xy_err_mm")
                finished_place_clean = bool(
                    tool_out.get("placed")
                    and (not blocked_flag)
                    and (rel_err_fin is None or float(rel_err_fin) <= 14.0)
                )
                has_cached_now = bool(first_empty_scan_b64 and ctx.has_initial_empty_scan)
                handover = subtask_runner.evaluate_handover(
                    tool_name=tool_name,
                    tool_out=tool_out,
                    holding_now=holding_now,
                    z_mm=tcp_tuple[2],
                    grasp_z=ctx.grasp_z,
                    blocked=blocked_flag,
                    placed_ok=ctx.placed_ok,
                    is_done_called=is_done,
                    done_ok=done_ok,
                    has_cached_scan=has_cached_now,
                )
                if handover.advanced:
                    state.set_plan(subtask_runner.ui_plan())
                    subtask_start_step = step_idx
                    done_rejects = 0
                    last_motion_alert = ""
                    if handover.reuse_initial_scan and ctx.last_pick_scan_uv is not None:
                        completed_scan_picks.append(
                            (finished_subtask_title or f"阶段{subtask_runner._idx}", ctx.last_pick_scan_uv)
                        )
                    if handover.reuse_initial_scan and finished_dest_label and finished_place_uv is not None:
                        if finished_dest_label not in dest_anchors or (
                            finished_place_clean and finished_dest_label not in verified_dest_anchors
                        ):
                            dest_anchors[finished_dest_label] = finished_place_uv
                        if finished_place_clean:
                            verified_dest_anchors.add(finished_dest_label)
                    if handover.reset_place_flags:
                        ctx.placed_ok = False
                        ctx.ever_held = False
                        ctx.saved_place_uv = None
                        ctx.saved_place_target_height_mm = None
                        ctx.saved_place_axis_uv = None
                        ctx.last_pick_scan_uv = None
                        ctx._place_prefetch = None
                        ctx.clear_hover_state()
                        ctx.clear_held_object_state()
                        ctx.size_measured_by_homography = False
                        ctx.consecutive_empty_grasps = 0
                        ctx.last_grasp_height_mm = None
                        ctx.last_descent_contact = False
                        if handover.reuse_initial_scan:
                            # 同场景多物品复用首帧扫描图时保留容器精读缓存，避免下一件重复精读同一盒子
                            ctx._place_prefetch = None
                        else:
                            ctx.clear_place_cache(clear_prefetch=True)
                        loop_guard = LoopGuard()
                        if not handover.reuse_initial_scan:
                            first_empty_scan_b64 = None
                            first_empty_scan_img_bytes = None
                            scan_epoch += 1
                            subtask_prefetches.clear()
                            dest_anchors.clear()
                            verified_dest_anchors.clear()
                        inject_initial_scan_once = False
                    ctx.awaiting_next_pick_from_cached_scan = bool(handover.reuse_initial_scan)
                    if handover.reuse_initial_scan:
                        ctx.has_initial_empty_scan = True
                    elif handover.need_rescan and ctx.scan_ticks_map is not None and not abort_event.is_set():
                        ctx.scan_raw_primary = None
                        ctx.scan_depth_frame = None
                        ctx.elevation_map = None
                        ctx.clear_hover_state()
                        # 若上一步 execute_place_xy 已在松爪后融合直返标定扫描位，则跳过重复回扫，直接拍新帧！
                        if not ctx.at_scan_pose:
                            cur_t = ctx.read_ticks_now()
                            rescan_tgt = dict(ctx.scan_ticks_map)
                            rescan_tgt[6] = cur_t.get(6, kinematics.gripper_open_tick())
                            rescan_move_s = 0.0
                            # 自动回扫是子任务之间的真实中间运动，必须纳入数采门控，避免视频中间阶段缺失
                            if recorder_hook is not None:
                                recorder_hook.on_tool_start("scan_tabletop")
                            try:
                                if bus is not None:
                                    _, mr_rs = safe_move_to_preset(
                                        bus,
                                        cur_t,
                                        rescan_tgt,
                                        abort_fn=abort_event.is_set,
                                        enable_gravity_trim=True,
                                        settle_after_s=0.14,
                                    )
                                    ctx.at_scan_pose = not mr_rs.aborted
                                    rescan_move_s = float(mr_rs.elapsed_s)
                                    with state.lock:
                                        state.data["motion_s"] = round(float(state.data["motion_s"]) + mr_rs.elapsed_s, 2)
                                elif dry_arm is not None:
                                    dry_arm.move_to_ticks(rescan_tgt)
                                    ctx.at_scan_pose = True
                            finally:
                                if recorder_hook is not None:
                                    recorder_hook.on_tool_end("scan_tabletop", rescan_move_s)
                        ctx.has_initial_empty_scan = bool(ctx.at_scan_pose and not holding_now)
                    ctx.active_instruction = subtask_runner.current_instruction()
                    ctx.next_subtask_needs_rescan = _should_fuse_post_release_scan()
                    messages = [{"role": "system", "content": _make_system_prompt()}]
                    inject_initial_scan_once = bool(
                        first_empty_scan_b64
                        and subtask_runner.current_is_place_phase(is_place_task)
                        and not handover.reset_place_flags
                    )
                    continue

            if is_done:
                if done_ok and subtask_runner.active and subtask_runner.has_next:
                    # 仍有未执行的后续子任务，拦截提前结束并提醒继续完成当前阶段
                    done_rejects += 1
                    cur_sub = subtask_runner.current
                    last_motion_alert = (
                        f"【子任务未完拦截】当前仅处于阶段 {cur_sub.index if cur_sub else '?'}「{cur_sub.title if cur_sub else ''}」，"
                        "后续子任务尚未执行，不能提前结束总任务！请继续完成本阶段动作。"
                    )
                    if done_rejects >= 2:
                        final_status = "failed"
                        final_summary = "子任务尚未完成但模型连续提前声明结束"
                        break
                else:
                    final_status = "success" if done_ok else "failed"
                    final_summary = str(tool_out.get("summary", ""))
                    break

            # 硬件+3D 闭环铁证自动极速结案：单阶段抓取/抓放已通过编码器、载荷与抬升复核，省去末轮纯机械 done(success=true) 云端往返（2.3~4.3s）
            if (
                not spec.dry_run
                and not is_done
                and not abort_event.is_set()
                and not (subtask_runner.active and subtask_runner.has_next)
                and (not wants_home or ctx.at_home_after_task)
                and not blocked_flag
                and not tool_out.get("slipped_after_lift")
            ):
                auto_fin_summary = ""
                if active_is_place and ctx.placed_ok and ctx.ever_held and not holding_now:
                    chk_auto = verify_done(
                        success=True,
                        instruction=active_instruction,
                        blocked=blocked_flag,
                        aborted=False,
                        close_commanded=ctx.close_commanded,
                        last_holding=holding_now,
                        ever_held=ctx.ever_held,
                        z_mm=float(tcp_tuple[2]),
                        grasp_z=ctx.grasp_z,
                        placed_ok=ctx.placed_ok,
                    )
                    if chk_auto.ok:
                        auto_fin_summary = "已完成抓取并稳妥投放至目标位置。"
                elif (
                    not active_is_place
                    and bool(_PICK_PATTERN.search(active_instruction))
                    and holding_now
                    and float(tcp_tuple[2]) >= ctx.grasp_z + 25.0
                ):
                    chk_auto = verify_done(
                        success=True,
                        instruction=active_instruction,
                        blocked=blocked_flag,
                        aborted=False,
                        close_commanded=ctx.close_commanded,
                        last_holding=holding_now,
                        ever_held=ctx.ever_held,
                        z_mm=float(tcp_tuple[2]),
                        grasp_z=ctx.grasp_z,
                        placed_ok=ctx.placed_ok,
                    )
                    if chk_auto.ok:
                        auto_fin_summary = "已稳定夹起目标并抬离桌面。"
                if auto_fin_summary:
                    logger.info("Agent 硬件证据自动极速结案: %s", auto_fin_summary)
                    final_status = "success"
                    final_summary = auto_fin_summary
                    break

            # 连续抓取重试超限（3次）或原地卡死（连续3步位移<3mm）直接上报卡点中止
            if loop_guard.abort_reason:
                final_status = "failed"
                final_summary = loop_guard.abort_reason
                break

            if tool_name == "done" and tool_out.get("verify_ok") is False:
                done_rejects += 1
                if done_rejects >= 2:
                    final_status = "failed"
                    final_summary = f"完成校验连续未通过: {tool_out.get('reason', '')}"
                    break

            if llm_res["has_native_tool_call"]:
                messages.append(llm_res["assistant_message"])
                messages.append(
                    {
                        "role": "tool",
                        "tool_call_id": llm_res["tool_call_id"],
                        "content": json.dumps(_compact_tool_result_for_llm(tool_out), ensure_ascii=False),
                    }
                )
            else:
                messages.append(llm_res["assistant_message"])
                messages.append(
                    {
                        "role": "user",
                        "content": f"工具 `{tool_name}` 执行结果: {json.dumps(_compact_tool_result_for_llm(tool_out), ensure_ascii=False)}",
                    }
                )

    except Exception as exc:
        logger.exception("Agent 闭环执行异常")
        final_status = "error"
        final_summary = f"执行异常: {exc}"
        with state.lock:
            state.data["error"] = str(exc)
    finally:
        if depth_keepalive_token is not None:
            try:
                depth_hub.release_keepalive(depth_keepalive_token)
            except Exception:
                pass
        if "subtask_runner" in locals() and subtask_runner.active:
            subtask_runner.mark_finished(final_status)
            state.set_plan(subtask_runner.ui_plan())
        if recorder_hook is not None:
            try:
                from so101.dataset.recorder import dataset_collector

                can_return_scan = (
                    getattr(recorder_hook, "auto_return_scan", True)
                    and not spec.dry_run
                    and not abort_event.is_set()
                    and bus is not None
                    and scan_ticks_map is not None
                )
                # 任务成功时将「回到扫描位」纳入本条数采视频与关节轨迹，形成 扫描位 -> 抓取/投放 -> 回到扫描位 的完整闭环
                if final_status == "success" and can_return_scan:
                    try:
                        cur_t = get_ticks()
                        already_at_scan = ("ctx" in locals() and bool(ctx.at_scan_pose)) or _is_at_scan_pose(
                            cur_t, scan_ticks_map
                        )
                        if already_at_scan:
                            logger.debug("任务成功结束时已在扫描位附近，跳过重复回扫")
                        else:
                            dataset_collector.set_returning_scan()
                            recorder_hook.on_tool_start("scan_tabletop")
                            try:
                                ret_target = dict(scan_ticks_map)
                                ret_target[6] = cur_t.get(6, kinematics.gripper_open_tick())
                                safe_move_to_preset(bus, cur_t, ret_target, abort_fn=abort_event.is_set)
                            finally:
                                recorder_hook.on_tool_end("scan_tabletop", 0.0)
                    except Exception as ret_exc:
                        logger.warning("数采闭环自动回扫描位失败（已忽略）: %s", ret_exc)

                with state.lock:
                    recorded_steps = list(state.data.get("steps") or [])
                rec_res = recorder_hook.finish(
                    final_status=final_status,
                    final_summary=final_summary,
                    steps=recorded_steps,
                    async_commit=not spec.dry_run,
                )

                # 任务失败/未完成但未急停时，仍于丢弃后自动安全回扫描位方便直接重采
                if final_status != "success" and can_return_scan:
                    try:
                        cur_t = get_ticks()
                        if _is_at_scan_pose(cur_t, scan_ticks_map):
                            logger.debug("任务未成功结束时已在扫描位附近，跳过重复回扫")
                        else:
                            dataset_collector.set_returning_scan()
                            ret_target = dict(scan_ticks_map)
                            ret_target[6] = cur_t.get(6, kinematics.gripper_open_tick())
                            safe_move_to_preset(bus, cur_t, ret_target, abort_fn=abort_event.is_set)
                    except Exception as ret_exc:
                        logger.warning("数采后自动回扫描位失败（已忽略）: %s", ret_exc)

                dataset_collector.finish_session(rec_res)
            except Exception as rec_exc:
                logger.exception("数采录制收尾异常")
                try:
                    from so101.dataset.recorder import dataset_collector

                    dataset_collector.finish_session(
                        {"outcome": "error", "reason": f"数采收尾异常: {rec_exc}", "episode": None}
                    )
                except Exception:
                    pass
        elif (
            final_status == "success"
            and not spec.dry_run
            and not abort_event.is_set()
            and bus is not None
        ):
            # 智能体普通任务成功完成且夹爪为空时，自动平滑回到初始位置（保留示教初始位姿夹爪刻度）；
            # 若夹爪仍持物（如纯抓取“拿起来”任务）则绝不归位，保持当前举起姿态交给用户。
            try:
                already_home = "ctx" in locals() and bool(ctx.at_home_after_task)
                ctx_holding = "ctx" in locals() and bool(ctx.last_holding)
                if not already_home and not ctx_holding:
                    cur_t = get_ticks()
                    live_g = cur_t.get(6)
                    live_holding = (
                        bool(kinematics.is_gripper_holding(live_g))
                        if live_g is not None
                        else False
                    )
                    if not live_holding:
                        raw_home = get_home_ticks() if get_home_ticks is not None else None
                        if raw_home:
                            home_target = {int(k): int(v) for k, v in raw_home.items()}
                        else:
                            home_target = {
                                **kinematics.SAFE_HOME_TICKS,
                                6: cur_t.get(6, kinematics.gripper_open_tick()),
                            }
                        if not _is_at_scan_pose(cur_t, home_target) or (
                            6 in home_target and live_g is not None and abs(int(live_g) - int(home_target[6])) > 25
                        ):
                            _, mr_home = safe_move_to_preset(
                                bus,
                                cur_t,
                                home_target,
                                abort_fn=abort_event.is_set,
                                enable_gravity_trim=False,
                                settle_after_s=0.06,
                                max_speed_rad_s=2.85,
                            )
                            if not mr_home.aborted and not mr_home.blocked:
                                logger.info("任务完成且空爪，已自动回到初始位置 (%.2fs)", float(mr_home.elapsed_s))
            except Exception as home_exc:
                logger.warning("任务完成后自动回初始位置失败（已忽略）: %s", home_exc)
        try:
            db_writer.shutdown(wait=True)
        except Exception:
            pass
        try:
            agent_repo.finish_session(
                session_id, final_status, final_summary, int(state.data["step_count"])
            )
        except Exception:
            pass
        state.finish(final_status, final_summary, session_id=session_id)
