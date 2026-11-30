"""Agent 闭环主循环层：观测 → VLM 决策（含格式容错原地重试 1 次）→ 工具调度 → 护栏/卡死收口与落库。"""
from __future__ import annotations

import json
import logging
import re
import time
from typing import Any, Callable

from so101 import kinematics
from so101.agent.dispatch import SessionContext, dispatch_tool_call
from so101.agent.harness import HarnessMetrics, LoopGuard, validate_tool_call
from so101.agent.observe import build_observation
from so101.agent.prompts import build_system_prompt, prune_message_images
from so101.agent.sim import DryRunArm
from so101.agent.state import state
from so101.agent.tools import AGENT_TOOLS
from so101.domain.agent import AgentRunSpec
from so101.domain.vision import check_handeye_reprojection, load_handeye_calibration
from so101.hardware.camera_hub import camera_hub
from so101.hardware.runtime import runtime
from so101.hardware.servo_bus import ServoBus
from so101.integrations.llm import call_llm_step
from so101.motion import safe_move_to_preset
from so101.repositories import agent_repo, settings_repo

logger = logging.getLogger(__name__)


def _rotation(key: str) -> int:
    try:
        return int(settings_repo.get(key) or 0)
    except ValueError:
        return 0


def _call_llm_with_format_retry(
    cfg: dict[str, str],
    messages: list[dict[str, Any]],
    *,
    surface_z_mm: float | None,
    keep_first_image: bool = False,
) -> dict[str, Any]:
    """调用 VLM 决策；若出现无工具调用、JSON 解析失败或参数格式错误，不扣步数原地静默重试 1 次。"""
    llm_res = call_llm_step(
        cfg, prune_message_images(messages, keep_last=2, keep_first=keep_first_image), AGENT_TOOLS
    )
    if state.abort_event.is_set():
        return llm_res

    retry_hint = ""
    if not llm_res.get("tool_name"):
        retry_hint = (
            "不要输出大段文字分析或公式推导，请立即调用 1 个最合适的工具"
            "（hover_pixel / descend_and_pick / move_relative / place_pixel / place_here / done）。"
        )
    elif llm_res.get("parse_error"):
        retry_hint = (
            f"上一轮工具参数 JSON 解析失败（{llm_res['parse_error']}）。"
            "请严格输出合法 JSON 对象参数（不要附带 Markdown 代码块或尾随逗号），重新调用该工具。"
        )
    else:
        val = validate_tool_call(llm_res["tool_name"], llm_res["tool_args"], surface_z_mm=surface_z_mm)
        if not val.ok and not val.ungraspable:
            retry_hint = (
                f"上一轮工具 `{llm_res['tool_name']}` 参数校验未通过：{val.error}。"
                "请修正参数后立即重新调用（本次重试不计入步数预算）。"
            )

    if retry_hint:
        nudge_msgs = messages + [{"role": "user", "content": retry_hint}]
        retry_res = call_llm_step(
            cfg, prune_message_images(nudge_msgs, keep_last=2, keep_first=keep_first_image), AGENT_TOOLS
        )
        if retry_res.get("tool_name") and not retry_res.get("parse_error"):
            return retry_res
        if retry_res.get("tool_name"):
            return retry_res
    return llm_res


def run_closed_loop(
    session_id: str,
    spec: AgentRunSpec,
    cfg: dict[str, str],
    *,
    get_bus: Callable[[], ServoBus],
    get_ticks: Callable[[], dict[int, int]],
    append_step: Callable[[str, dict[str, Any], dict[str, bytes] | None], None],
    get_home_ticks: Callable[[], dict[int, int]] | None = None,
) -> None:
    cruise_z = kinematics.DEFAULT_CRUISE_Z
    grasp_z = kinematics.DEFAULT_GRASP_Z

    primary_rotation = _rotation("camera_rotation")
    primary_camera = settings_repo.get("camera_device") or "/dev/video0"
    dry_arm: DryRunArm | None = None
    bus: ServoBus | None = None
    final_status = "failed"
    final_summary = "未完成任务"

    try:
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
                    scan_target = dict(scan_ticks_map)
                    scan_target[6] = init_g_tick
                    if bus is not None:
                        _, mr_scan = safe_move_to_preset(bus, init_ticks, scan_target, abort_fn=state.abort_event.is_set)
                        init_ticks = dict(mr_scan.achieved_ticks)
                        at_scan_pose = not mr_scan.aborted
                    elif dry_arm is not None:
                        dry_arm.move_to_ticks(scan_target)
                        at_scan_pose = True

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
            ever_held=init_holding,
            held_object_width_mm=kinematics.estimate_jaw_opening_mm(init_g_tick) if init_holding else None,
            has_initial_empty_scan=bool(at_scan_pose and not init_holding),
        )
        loop_guard = LoopGuard()
        is_place_task = bool(re.search(r"放|入杯|进杯|丢|置|盘|盒|碗|place|drop|put|into", spec.instruction, re.IGNORECASE))
        wants_home = bool(re.search(r"初始|归位|回位|复位|原位|home|reset", spec.instruction, re.IGNORECASE))

        system_prompt = build_system_prompt(
            spec.instruction,
            camera_view="wrist_eye_in_hand",
            dry_run=spec.dry_run,
            camera_rotation=primary_rotation,
            cruise_z_mm=cruise_z,
            grasp_z_mm=grasp_z,
            handeye_calibrated=handeye_calib is not None,
            surface_z_mm=surface_z_mm,
        )
        messages: list[dict[str, Any]] = [{"role": "system", "content": system_prompt}]

        step_idx = 0
        last_seq_primary = camera_hub.current_seq(primary_camera)
        no_tool_strikes = 0
        done_rejects = 0
        last_motion_alert = handeye_reproj_alert

        while True:
            if state.abort_event.is_set():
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
            if motion_used >= spec.max_motion_s:
                final_status = "failed"
                final_summary = f"达到总运动时间预算上限 ({spec.max_motion_s:.0f}s)"
                break

            if step_idx > 0 and not spec.dry_run:
                time.sleep(0.18)
                last_seq_primary = max(last_seq_primary, camera_hub.current_seq(primary_camera))

            obs = build_observation(
                step_idx=step_idx,
                instruction=spec.instruction,
                primary_camera=primary_camera,
                last_seq_primary=last_seq_primary,
                dry_run=spec.dry_run,
                curr_ticks=ctx.read_ticks_now(),
                at_scan_pose=ctx.at_scan_pose,
                close_commanded=ctx.close_commanded,
                held_object_width_mm=ctx.held_object_width_mm,
                surface_z_mm=ctx.surface_z_mm,
                table_plane=ctx.table_plane,
                is_place_task=is_place_task,
                placed_ok=ctx.placed_ok,
                ever_held=ctx.ever_held,
                wants_home=wants_home,
                at_home_after_task=ctx.at_home_after_task,
                grasp_z=ctx.grasp_z,
                max_motion_s=spec.max_motion_s,
                motion_used=motion_used,
                recent_steps=recent_steps,
                last_motion_alert=last_motion_alert,
                has_initial_empty_scan=ctx.has_initial_empty_scan,
                saved_place_uv=ctx.saved_place_uv,
            )
            last_seq_primary = obs.seq_primary
            last_motion_alert = ""
            messages.append({"role": "user", "content": obs.content})

            llm_res = _call_llm_with_format_retry(
                cfg,
                messages,
                surface_z_mm=ctx.surface_z_mm,
                keep_first_image=bool(is_place_task and ctx.has_initial_empty_scan),
            )

            step_idx += 1
            tool_name = llm_res["tool_name"]
            tool_args = llm_res["tool_args"]
            thought = llm_res["thought"]
            latency_ms = llm_res["latency_ms"]

            if state.abort_event.is_set():
                final_status = "aborted"
                final_summary = "模型推理期间收到急停指令"
                break

            if not tool_name:
                no_tool_strikes += 1
                messages.append({"role": "assistant", "content": "（上一轮仅输出文本未触发工具）"})
                messages.append(
                    {
                        "role": "user",
                        "content": "请务必直接调用 1 个工具（如 move_relative / move_to / open_gripper / close_gripper / done），不要再输出纯文本。",
                    }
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
            ctx.metrics.record_llm(latency_ms)
            tool_out, move_s, is_done, done_ok, holding_now = dispatch_tool_call(ctx, tool_name, tool_args, obs.curr_ticks)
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

            if tool_name in ("close_gripper", "descend_and_pick", "pick_pixel", "pick_xy") and not holding_now:
                last_motion_alert = (
                    "【抓空重追告警】上一步未夹住物体（holding=false），物体仍在桌面或略有移位！"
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
            step_images = {"primary": obs.img_primary}
            append_step(session_id, step_record, step_images)

            try:
                agent_repo.add_step(
                    session_id=session_id,
                    step_index=step_idx,
                    tool_name=tool_name,
                    tool_args_json=json.dumps(tool_args, ensure_ascii=False),
                    thought=thought,
                    result_json=json.dumps(tool_out, ensure_ascii=False),
                    tcp_xyz=tcp_tuple,
                    holding=holding_now,
                    blocked=blocked_flag,
                    latency_ms=latency_ms,
                )
            except Exception as exc:
                logger.warning("记录 agent_step 失败: %s", exc)

            if is_done:
                final_status = "success" if done_ok else "failed"
                final_summary = str(tool_out.get("summary", ""))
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
                        "content": json.dumps(tool_out, ensure_ascii=False),
                    }
                )
            else:
                messages.append(llm_res["assistant_message"])
                messages.append(
                    {
                        "role": "user",
                        "content": f"工具 `{tool_name}` 执行结果: {json.dumps(tool_out, ensure_ascii=False)}",
                    }
                )

    except Exception as exc:
        logger.exception("Agent 闭环执行异常")
        final_status = "error"
        final_summary = f"执行异常: {exc}"
        with state.lock:
            state.data["error"] = str(exc)
    finally:
        try:
            agent_repo.finish_session(
                session_id, final_status, final_summary, int(state.data["step_count"])
            )
        except Exception:
            pass
        state.finish(final_status, final_summary)
