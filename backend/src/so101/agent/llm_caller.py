"""VLM 可中断调用、格式容错原地重试与对话工具结果精简模块。"""
from __future__ import annotations

import threading
from typing import Any

from so101.agent.harness import validate_tool_call
from so101.agent.prompts import prune_message_images
from so101.agent.state import state
from so101.agent.tools import get_agent_tools


def _lp():
    """延迟解析 loop 门面模块，确保单测对 so101.agent.loop.* 的 patch/monkeypatch 透明生效。"""
    import so101.agent.loop as _loop_mod

    return _loop_mod


def _call_llm_abortable(
    cfg: dict[str, str],
    messages: list[dict[str, Any]],
    abort_event: threading.Event,
    *,
    tools: list[dict[str, Any]] | None = None,
    max_tokens: int = 4096,
    timeout_s: float = 45.0,
    max_retries: int = 3,
    thinking_budget: int | None = None,
    enable_thinking: bool | None = None,
    tool_choice: Any = "auto",
) -> dict[str, Any]:
    """在独立守护线程中调用 VLM，并在急停触发后 50ms 内立即解除阻塞。"""
    if abort_event.is_set():
        return {
            "tool_name": "",
            "tool_args": {},
            "thought": "",
            "latency_ms": 0,
            "has_native_tool_call": False,
            "assistant_message": {},
            "tool_call_id": "",
            "aborted": True,
        }
    done = threading.Event()
    box: dict[str, Any] = {}
    use_tools = tools if tools is not None else get_agent_tools()

    def _worker() -> None:
        try:
            call_kwargs: dict[str, Any] = {
                "max_tokens": max_tokens,
                "timeout_s": timeout_s,
                "max_retries": max_retries,
            }
            if thinking_budget is not None:
                call_kwargs["thinking_budget"] = thinking_budget
            if enable_thinking is not None:
                call_kwargs["enable_thinking"] = enable_thinking
            if tool_choice != "auto":
                call_kwargs["tool_choice"] = tool_choice
            box["res"] = _lp().call_llm_step(
                cfg,
                messages,
                use_tools,
                **call_kwargs,
            )
        except BaseException as exc:  # noqa: BLE001
            box["exc"] = exc
        finally:
            done.set()

    threading.Thread(target=_worker, daemon=True).start()
    while not done.wait(0.05):
        if abort_event.is_set():
            return {
                "tool_name": "",
                "tool_args": {},
                "thought": "",
                "latency_ms": 0,
                "has_native_tool_call": False,
                "assistant_message": {},
                "tool_call_id": "",
                "aborted": True,
            }
    if "exc" in box:
        raise box["exc"]
    return box["res"]


def _compact_tool_result_for_llm(tool_out: dict[str, Any]) -> dict[str, Any]:
    """压缩写回多轮对话的 tool 结果 JSON，去除冗余遥测以防占用推理预算或干扰网关。"""
    if not isinstance(tool_out, dict):
        return {"ok": False}
    keep_keys = (
        "ok",
        "holding",
        "placed",
        "chained_place",
        "auto_descend",
        "blocked",
        "unreachable",
        "guardrail_blocked",
        "slipped_after_lift",
        "at_scan_pose",
        "error",
        "reason",
        "note",
        "safety_note",
        "hover_z_mm",
        "object_width_mm",
        "roll_deg",
        "corridor_obstacle_z_mm",
        "depth_measured",
        "depth_guarded_object_height_mm",
        "auto_lowered_object_height_mm",
        "verify_ok",
        "elapsed_s",
    )
    compact: dict[str, Any] = {k: tool_out[k] for k in keep_keys if k in tool_out and tool_out[k] is not None}
    ach = tool_out.get("achieved")
    if isinstance(ach, dict):
        compact["achieved"] = {
            k: ach[k] for k in ("x_mm", "y_mm", "z_mm", "pitch_deg", "roll_deg", "gripper_pct") if k in ach
        }
    d3 = tool_out.get("depth_3d_measure")
    if isinstance(d3, dict):
        compact["depth_3d"] = {
            k: d3[k] for k in ("reliable", "height_mm", "width_mm", "reason") if k in d3 and d3[k] is not None
        }
    h3 = tool_out.get("hover_3d_servo")
    if isinstance(h3, dict):
        compact["hover_3d"] = {
            k: h3[k]
            for k in ("reliable", "height_mm", "width_mm", "delta_norm_mm", "recommended_roll_deg", "is_hollow_container", "reason")
            if k in h3 and h3[k] is not None
        }
    return compact


def _call_llm_with_format_retry(
    cfg: dict[str, str],
    messages: list[dict[str, Any]],
    *,
    surface_z_mm: float | None,
    keep_first_image: bool = False,
    keep_last_images: int = 1,
    thinking_budget: int = 1536,
    enable_thinking: bool | None = None,
    abort_event: threading.Event | None = None,
) -> dict[str, Any]:
    """调用 VLM 决策；若出现无工具调用、JSON 解析失败或参数格式错误，不扣步数原地静默重试 1 次。"""
    ev = abort_event or state.abort_event
    # 按场景动态收敛思考预算（扫描位全图定位 1024，悬停快速复核关闭长思考直出工具调用），消除连贯动作中途长停顿
    llm_res = _lp()._call_llm_abortable(
        cfg,
        prune_message_images(messages, keep_last=keep_last_images, keep_first=keep_first_image),
        ev,
        max_tokens=3072,
        timeout_s=45.0 if enable_thinking is False else 75.0,
        max_retries=3,
        thinking_budget=None if enable_thinking is False else thinking_budget,
        enable_thinking=enable_thinking,
        tool_choice="auto",
    )
    if ev.is_set():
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
        # 保持 tool_choice="auto"（部分 Qwen3/思考模型网关对 tool_choice="required" 会返回空参数 {}），
        # 并提高 max_tokens 至 3072 防止思考段截断；sanitize_messages_for_llm 会自动合并相邻 user 消息维持角色交替
        nudge_msgs = messages + [{"role": "user", "content": retry_hint}]
        retry_res = _lp()._call_llm_abortable(
            cfg,
            prune_message_images(nudge_msgs, keep_last=keep_last_images, keep_first=keep_first_image),
            ev,
            max_tokens=3072,
            timeout_s=30.0 if enable_thinking is False else 45.0,
            max_retries=1,
            thinking_budget=None if enable_thinking is False else min(512, max(256, int(thinking_budget))),
            enable_thinking=enable_thinking,
            tool_choice="auto",
        )
        if ev.is_set():
            return retry_res
        retry_res["latency_ms"] = int(llm_res.get("latency_ms", 0)) + int(retry_res.get("latency_ms", 0))
        u1 = llm_res.get("usage") if isinstance(llm_res.get("usage"), dict) else {}
        u2 = retry_res.get("usage") if isinstance(retry_res.get("usage"), dict) else {}
        if u1 or u2:
            retry_res["usage"] = {
                k: int(u1.get(k, 0) or 0) + int(u2.get(k, 0) or 0)
                for k in ("prompt_tokens", "cached_tokens", "completion_tokens", "reasoning_tokens", "total_tokens")
            }
        if retry_res.get("tool_name") and not retry_res.get("parse_error"):
            return retry_res
        if retry_res.get("tool_name"):
            return retry_res
    return llm_res
