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
from so101.agent.dispatch import SessionContext, dispatch_tool_call
from so101.agent.harness import HarnessMetrics, LoopGuard, validate_tool_call
from so101.agent.observe import build_observation, build_observation_text, format_depth_context_note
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
from so101.domain.rgbd_perception import build_elevation_map, verify_depth_region_delta
from so101.hardware.depth_cam import depth_hub
from so101.hardware.runtime import runtime
from so101.hardware.servo_bus import ServoBus
from so101.integrations.llm import call_llm_step
from so101.motion import execute_gripper, safe_move_to_preset
from so101.repositories import agent_repo, settings_repo

logger = logging.getLogger(__name__)


def _rotation(key: str) -> int:
    try:
        return int(settings_repo.get(key) or 0)
    except ValueError:
        return 0


_REFINE_PLACE_TOOLS: list[dict[str, Any]] = [
    {
        "type": "function",
        "function": {
            "name": "confirm_place_pixel",
            "description": (
                "Return the refined global normalized [0..1000] destination center (u, v) "
                "read from the zoomed-in local crop."
            ),
            "parameters": {
                "type": "object",
                "properties": {
                    "u": {"type": "number", "description": "Refined horizontal coordinate in [0..1000]."},
                    "v": {"type": "number", "description": "Refined vertical coordinate in [0..1000]."},
                    "why": {"type": "string", "description": "Brief 1-sentence justification."},
                },
                "required": ["u", "v", "why"],
            },
        },
    }
]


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
    use_tools = tools if tools is not None else AGENT_TOOLS

    def _worker() -> None:
        try:
            call_kwargs: dict[str, Any] = {
                "max_tokens": max_tokens,
                "timeout_s": timeout_s,
                "max_retries": max_retries,
            }
            if thinking_budget is not None:
                call_kwargs["thinking_budget"] = thinking_budget
            if tool_choice != "auto":
                call_kwargs["tool_choice"] = tool_choice
            box["res"] = call_llm_step(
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


def _extract_refine_uv_fallback(res: dict[str, Any]) -> dict[str, Any] | None:
    """当个别 VLM 在强制 tool_choice 下仍以纯文本 JSON 或键值输出 (u, v) 时，安全兜底解析避免浪费精读结果。"""
    text_candidates = [
        str(res.get("thought") or ""),
        str(res.get("content") or ""),
        str(res.get("text") or ""),
    ]
    raw_txt = "\n".join(t for t in text_candidates if t).strip()
    if not raw_txt:
        return None
    m_kv = re.search(
        r'["\']?u["\']?\s*[:=]\s*(\d+(?:\.\d+)?)[^\d]{1,24}["\']?v["\']?\s*[:=]\s*(\d+(?:\.\d+)?)',
        raw_txt,
        re.IGNORECASE,
    )
    if m_kv:
        return {"u": float(m_kv.group(1)), "v": float(m_kv.group(2)), "why": "text_kv_fallback"}
    return None


def _refine_place_pixel_crop(
    cfg: dict[str, str],
    raw_jpeg: bytes,
    u0: float,
    v0: float,
    why_text: str,
    *,
    instruction: str,
    abort_event: threading.Event,
    target_height_mm: float = 0.0,
) -> dict[str, Any] | None:
    """用扫描位原图围绕初估 (u0, v0) 局部 3x 放大 + 25/50 精细网格复读（后台异步预取，不增加主流程等待）。"""
    if abort_event.is_set() or not raw_jpeg:
        return None
    try:
        crop_jpg, bounds = draw_local_zoom_crop(
            raw_jpeg, u0, v0, half_span_norm=135.0, output_size=384, jpeg_quality=80
        )
        b64 = base64.b64encode(crop_jpg).decode("ascii")
        is_elevated_opening = float(target_height_mm) > 15.0 or bool(
            re.search(
                r"杯|盒|桶|碗|框|篮|盘|碟|槽|袋|罐|cup|box|bin|mug|bowl|basket|plate|tray|jar|container",
                instruction,
                re.IGNORECASE,
            )
        )
        if is_elevated_opening:
            target_rule = (
                "- 当前放置目标为**敞口高容器（杯子/盒/碗等）**，后端会自动按 3D 相机射线扣除口沿高度视差！\n"
                "- **切勿猜测被杯壁遮挡的底部！** 请直接量取画面中最清晰、无遮挡的**顶部开口（杯口/盒口最外侧完整亮白椭圆口沿）**的左/右/上/下 4 条切线中点 `( (u_left+u_right)/2, (v_top+v_bottom)/2 )` 作为精准中心。"
            )
        else:
            target_rule = "- 请对准目标放置区域贴桌面的正中心，量取其左/右/上/下边缘中点。"
        messages = [
            {
                "role": "system",
                "content": (
                    "你是高精度视觉定位校验器。请根据局部放大图上的全局 0..1000 网格"
                    "（细蓝线每 25 单位、黄线与数字每 50 单位，红色十字为初估点），"
                    "精确量出目标中心坐标，并立即调用 `confirm_place_pixel`（`why` 用 1 句列出左右上下边缘与中点）。"
                ),
            },
            {
                "role": "user",
                "content": [
                    {
                        "type": "text",
                        "text": (
                            f"任务：{instruction}\n"
                            f"初估放置点：({u0:.0f}, {v0:.0f})（图中红色圆圈十字位置），初估理由：{why_text or '无'}\n"
                            f"放大视窗范围：u∈[{bounds['u_min']:.0f},{bounds['u_max']:.0f}], v∈[{bounds['v_min']:.0f},{bounds['v_max']:.0f}]。\n"
                            f"请严格检查红色十字是否落在目标正中心：\n{target_rule}\n"
                            "请直接调用 `confirm_place_pixel(u, v, why)` 输出精读结果。"
                        ),
                    },
                    {"type": "image_url", "image_url": {"url": f"data:image/jpeg;base64,{b64}"}},
                ],
            },
        ]
        # 384px + thinking_budget=384 + max_tokens=1024 + 强制 confirm_place_pixel + timeout=16s：
        # 既保持 25/50 细网格清晰与足够输出余量避免截断工具调用，又将精读耗时压至 ~4.5~5.5s，与抓取飞行并行重叠
        res = _call_llm_abortable(
            cfg,
            messages,
            abort_event,
            tools=_REFINE_PLACE_TOOLS,
            max_tokens=1024,
            timeout_s=16.0,
            max_retries=0,
            thinking_budget=384,
            tool_choice={"type": "function", "function": {"name": "confirm_place_pixel"}},
        )
        if abort_event.is_set() or res.get("aborted"):
            return {"ok": False, "status": "aborted", "latency_ms": int(res.get("latency_ms", 0))}
        if res.get("tool_name") != "confirm_place_pixel":
            targs = _extract_refine_uv_fallback(res) or {}
            if "u" not in targs or "v" not in targs:
                logger.warning(
                    "place_pixel 局部放大精读未返回 confirm_place_pixel（tool=%r, latency=%sms），回退初估坐标",
                    res.get("tool_name"),
                    res.get("latency_ms"),
                )
                return {"ok": False, "status": "no_tool_call", "latency_ms": int(res.get("latency_ms", 0))}
        else:
            targs = res.get("tool_args") or {}
        u_ref = float(targs["u"])
        v_ref = float(targs["v"])
        if not (math.isfinite(u_ref) and math.isfinite(v_ref)):
            return {"ok": False, "status": "invalid_uv", "latency_ms": int(res.get("latency_ms", 0))}
        if not (0.0 <= u_ref <= 1000.0 and 0.0 <= v_ref <= 1000.0):
            return {"ok": False, "status": "out_of_range", "latency_ms": int(res.get("latency_ms", 0))}
        # 防幻觉护栏：精读修正不允许偏离初估点超过 110 归一化单位
        if abs(u_ref - u0) > 110.0 or abs(v_ref - v0) > 110.0:
            logger.warning(
                "局部放大精读偏差过大 (%.1f, %.1f) vs 初估 (%.1f, %.1f)，已忽略并沿用初估",
                u_ref, v_ref, u0, v0,
            )
            return {"ok": False, "status": "rejected_far", "latency_ms": int(res.get("latency_ms", 0))}
        return {
            "ok": True,
            "status": "ok",
            "u": round(u_ref, 1),
            "v": round(v_ref, 1),
            "latency_ms": int(res.get("latency_ms", 0)),
            "why": str(targs.get("why") or ""),
        }
    except Exception as exc:
        logger.warning("place_pixel 局部放大精读失败，自动回退初估坐标: %s", exc)
        return {"ok": False, "status": f"error:{type(exc).__name__}"}


def _refine_pick_pixel_crop(
    cfg: dict[str, str],
    raw_jpeg: bytes,
    u0: float,
    v0: float,
    why_text: str,
    *,
    instruction: str,
    abort_event: threading.Event,
    object_width_mm: float = 25.0,
) -> dict[str, Any] | None:
    """小物品抓空重定位时，围绕初估 (u0, v0) 局部 4x 放大 + 25/50 精细网格复读真实物体中心。"""
    if abort_event.is_set() or not raw_jpeg:
        return None
    try:
        crop_jpg, bounds = draw_local_zoom_crop(
            raw_jpeg, u0, v0, half_span_norm=95.0, output_size=448, jpeg_quality=82
        )
        b64 = base64.b64encode(crop_jpg).decode("ascii")
        messages = [
            {
                "role": "system",
                "content": (
                    "你是高精度小物品抓取定位校验器。请根据局部 4x 放大图上的全局 0..1000 网格"
                    "（细蓝线每 25 单位、黄线与数字每 50 单位，红色十字为初估点），"
                    "精确量出目标小物品的真实几何中心（左/右边缘中点 u 与上/下边缘中点 v），"
                    "并立即调用 `confirm_place_pixel` 输出修正坐标。"
                ),
            },
            {
                "role": "user",
                "content": [
                    {
                        "type": "text",
                        "text": (
                            f"当前子任务：{instruction}\n"
                            f"初估目标中心：({u0:.0f}, {v0:.0f})（图中红色圆圈十字位置），估宽约 {object_width_mm:.0f}mm，初估理由：{why_text or '无'}\n"
                            f"放大视窗范围：u∈[{bounds['u_min']:.0f},{bounds['u_max']:.0f}], v∈[{bounds['v_min']:.0f},{bounds['v_max']:.0f}]。\n"
                            "请核对红色十字是否正落目标物体几何中心（不要偏移到阴影或邻近物体上），并立即调用 `confirm_place_pixel(u, v, why)`。"
                        ),
                    },
                    {"type": "image_url", "image_url": {"url": f"data:image/jpeg;base64,{b64}"}},
                ],
            },
        ]
        res = _call_llm_abortable(
            cfg,
            messages,
            abort_event,
            tools=_REFINE_PLACE_TOOLS,
            max_tokens=1024,
            timeout_s=18.0,
            max_retries=0,
            thinking_budget=512,
            tool_choice={"type": "function", "function": {"name": "confirm_place_pixel"}},
        )
        if abort_event.is_set() or res.get("aborted"):
            return {"ok": False, "status": "aborted", "latency_ms": int(res.get("latency_ms", 0))}
        if res.get("tool_name") != "confirm_place_pixel":
            targs = _extract_refine_uv_fallback(res) or {}
            if "u" not in targs or "v" not in targs:
                return {"ok": False, "status": "no_tool_call", "latency_ms": int(res.get("latency_ms", 0))}
        else:
            targs = res.get("tool_args") or {}
        u_ref = float(targs["u"])
        v_ref = float(targs["v"])
        if not (math.isfinite(u_ref) and math.isfinite(v_ref)):
            return {"ok": False, "status": "invalid_uv", "latency_ms": int(res.get("latency_ms", 0))}
        if not (0.0 <= u_ref <= 1000.0 and 0.0 <= v_ref <= 1000.0):
            return {"ok": False, "status": "out_of_range", "latency_ms": int(res.get("latency_ms", 0))}
        if abs(u_ref - u0) > 85.0 or abs(v_ref - v0) > 85.0:
            return {"ok": False, "status": "rejected_far", "latency_ms": int(res.get("latency_ms", 0))}
        return {
            "ok": True,
            "status": "ok",
            "u": round(u_ref, 1),
            "v": round(v_ref, 1),
            "latency_ms": int(res.get("latency_ms", 0)),
            "why": str(targs.get("why") or ""),
        }
    except Exception as exc:
        logger.warning("小物品局部放大精读失败，回退初估坐标: %s", exc)
        return {"ok": False, "status": f"error:{type(exc).__name__}"}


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
    abort_event: threading.Event | None = None,
) -> dict[str, Any]:
    """调用 VLM 决策；若出现无工具调用、JSON 解析失败或参数格式错误，不扣步数原地静默重试 1 次。"""
    ev = abort_event or state.abort_event
    # 按场景动态收敛思考预算（扫描位全图定位 1536，悬停快速复核 512），加速闭环决策响应
    llm_res = _call_llm_abortable(
        cfg,
        prune_message_images(messages, keep_last=keep_last_images, keep_first=keep_first_image),
        ev,
        max_tokens=3072,
        timeout_s=40.0,
        max_retries=1,
        thinking_budget=thinking_budget,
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
        retry_res = _call_llm_abortable(
            cfg,
            prune_message_images(nudge_msgs, keep_last=keep_last_images, keep_first=keep_first_image),
            ev,
            max_tokens=3072,
            timeout_s=40.0,
            max_retries=1,
            thinking_budget=1024,
            tool_choice="auto",
        )
        if ev.is_set():
            return retry_res
        retry_res["latency_ms"] = int(llm_res.get("latency_ms", 0)) + int(retry_res.get("latency_ms", 0))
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
                    if bus is not None:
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

            if step_idx > 0 and not spec.dry_run:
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
            # 在标定扫描位时，提前与 RGB 观测并行拉起配对深度帧采集，消除 RGB -> Depth 串行等待
            parallel_depth_fut = None
            parallel_depth_pool: ThreadPoolExecutor | None = None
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
                    if first_empty_scan_b64 is None and obs.img_primary:
                        first_empty_scan_b64 = base64.b64encode(obs.img_primary).decode("ascii")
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
                    ctx.next_subtask_needs_rescan = subtask_runner.next_needs_rescan()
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
                            ),
                        }

            if inject_initial_scan_once and first_empty_scan_b64 and isinstance(obs.content, list):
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

            # 仅在持物且待放置时附带第 1 步空爪扫描原图；空爪悬停复核只需最新 1 张图且采用快速思考预算（512）提速响应
            need_first_scan = bool(active_is_place and ctx.has_initial_empty_scan and obs.holding_est and not ctx.placed_ok)
            is_quick_hover_check = bool((not ctx.at_scan_pose) and (not obs.holding_est) and (not ctx.placed_ok))
            ctx.next_subtask_needs_rescan = subtask_runner.next_needs_rescan()
            llm_res = _call_llm_with_format_retry(
                cfg,
                messages,
                surface_z_mm=ctx.surface_z_mm,
                keep_first_image=need_first_scan,
                keep_last_images=1,
                thinking_budget=512 if is_quick_hover_check else 1024,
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
            ctx.metrics.record_llm(latency_ms)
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
                )
                if handover.advanced:
                    state.set_plan(subtask_runner.ui_plan())
                    subtask_start_step = step_idx
                    done_rejects = 0
                    last_motion_alert = ""
                    if handover.reset_place_flags:
                        ctx.placed_ok = False
                        ctx.ever_held = False
                        ctx.saved_place_uv = None
                        ctx.saved_place_target_height_mm = None
                        ctx.saved_place_axis_uv = None
                        ctx._place_prefetch = None
                        ctx.clear_hover_state()
                        ctx.clear_held_object_state()
                        ctx.size_measured_by_homography = False
                        ctx.consecutive_empty_grasps = 0
                        ctx.last_grasp_height_mm = None
                        ctx.last_descent_contact = False
                        ctx.clear_place_cache(clear_prefetch=True)
                        loop_guard = LoopGuard()
                        first_empty_scan_b64 = None
                        inject_initial_scan_once = False
                    if handover.need_rescan and ctx.scan_ticks_map is not None and not abort_event.is_set():
                        ctx.scan_raw_primary = None
                        ctx.scan_depth_frame = None
                        ctx.elevation_map = None
                        ctx.clear_hover_state()
                        # 若上一步 execute_place_xy 已在松爪后融合直返标定扫描位，则跳过重复回扫，直接拍新帧！
                        if not ctx.at_scan_pose:
                            cur_t = ctx.read_ticks_now()
                            rescan_tgt = dict(ctx.scan_ticks_map)
                            rescan_tgt[6] = cur_t.get(6, kinematics.gripper_open_tick())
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
                                with state.lock:
                                    state.data["motion_s"] = round(float(state.data["motion_s"]) + mr_rs.elapsed_s, 2)
                            elif dry_arm is not None:
                                dry_arm.move_to_ticks(rescan_tgt)
                                ctx.at_scan_pose = True
                        ctx.has_initial_empty_scan = bool(ctx.at_scan_pose and not holding_now)
                    ctx.active_instruction = subtask_runner.current_instruction()
                    ctx.next_subtask_needs_rescan = subtask_runner.next_needs_rescan()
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
                        auto_fin_summary = "已完成抓取并稳妥投放至目标位置（硬件持物与投放闭环校验通过，自动极速结案）。"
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
                        auto_fin_summary = "已稳定夹起目标并抬离桌面（硬件持物+载荷+抬升二次复核通过，自动极速结案）。"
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
                with state.lock:
                    recorded_steps = list(state.data.get("steps") or [])
                rec_res = recorder_hook.finish(
                    final_status=final_status,
                    final_summary=final_summary,
                    steps=recorded_steps,
                )
                # 采完后自动安全回扫描位（不打开夹爪防高空掉物），方便用户直接放下一个物体
                if (
                    getattr(recorder_hook, "auto_return_scan", False)
                    and not spec.dry_run
                    and not abort_event.is_set()
                    and bus is not None
                    and scan_ticks_map is not None
                ):
                    try:
                        from so101.dataset.recorder import dataset_collector

                        dataset_collector.set_returning_scan()
                        cur_t = get_ticks()
                        ret_target = dict(scan_ticks_map)
                        ret_target[6] = cur_t.get(6, kinematics.gripper_open_tick())
                        safe_move_to_preset(bus, cur_t, ret_target, abort_fn=abort_event.is_set)
                    except Exception as ret_exc:
                        logger.warning("数采后自动回扫描位失败（已忽略）: %s", ret_exc)
                from so101.dataset.recorder import dataset_collector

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
