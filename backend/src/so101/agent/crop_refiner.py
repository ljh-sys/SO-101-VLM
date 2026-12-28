"""扫描位局部 3x 放大裁剪精读模块（高容器落点精读与小物体抓空复读）。"""
from __future__ import annotations

import base64
import logging
import math
import re
import threading
from typing import Any

from so101.domain.vision import draw_local_zoom_crop

logger = logging.getLogger(__name__)


def _lp():
    import so101.agent.loop as _loop_mod

    return _loop_mod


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


_KEEP_CENTER_RE = re.compile(
    r"保持(?:原(?:中心|点|位置|坐标)?|中心)?不变|维持原(?:中心|点|位置|坐标)|无需调整|已在(?:正)?中心|保持原坐标|居中无需修改"
)
_COORD_PAIR_RE = re.compile(
    r"[\(\（\[【]\s*(\d+(?:\.\d+)?)\s*[,，]\s*(\d+(?:\.\d+)?)\s*[\)\）\]】]"
)
_KV_UV_RE = re.compile(
    r'["\']?u["\']?\s*[:=]\s*["\']?(\d+(?:\.\d+)?)["\']?[^\d]{1,24}["\']?v["\']?\s*[:=]\s*["\']?(\d+(?:\.\d+)?)["\']?',
    re.IGNORECASE,
)


def _extract_uv_from_text(
    raw_txt: str,
    *,
    u0: float | None = None,
    v0: float | None = None,
    bounds: dict[str, float] | None = None,
    allow_keep_center: bool = True,
) -> dict[str, Any] | None:
    if not raw_txt:
        return None
    kv_matches: list[tuple[float, float]] = [
        (float(m.group(1)), float(m.group(2))) for m in _KV_UV_RE.finditer(raw_txt)
    ]
    if kv_matches:
        if bounds is not None:
            u_min = float(bounds.get("u_min", 0.0))
            u_max = float(bounds.get("u_max", 1000.0))
            v_min = float(bounds.get("v_min", 0.0))
            v_max = float(bounds.get("v_max", 1000.0))
            in_box = [(pu, pv) for pu, pv in kv_matches if u_min <= pu <= u_max and v_min <= pv <= v_max]
            if in_box:
                pu, pv = in_box[-1]
                return {"u": pu, "v": pv, "why": "text_kv_fallback"}
        pu, pv = kv_matches[-1]
        return {"u": pu, "v": pv, "why": "text_kv_fallback"}

    pairs: list[tuple[float, float]] = []
    for m_pair in _COORD_PAIR_RE.finditer(raw_txt):
        pu, pv = float(m_pair.group(1)), float(m_pair.group(2))
        if 0.0 <= pu <= 1000.0 and 0.0 <= pv <= 1000.0:
            pairs.append((pu, pv))
    if pairs:
        if bounds is not None:
            u_min = float(bounds.get("u_min", 0.0))
            u_max = float(bounds.get("u_max", 1000.0))
            v_min = float(bounds.get("v_min", 0.0))
            v_max = float(bounds.get("v_max", 1000.0))
            in_box = [(pu, pv) for pu, pv in pairs if u_min <= pu <= u_max and v_min <= pv <= v_max]
            if in_box:
                pu, pv = in_box[-1]
                return {"u": pu, "v": pv, "why": "text_pair_fallback"}
        else:
            pu, pv = pairs[-1]
            return {"u": pu, "v": pv, "why": "text_pair_fallback"}

    if allow_keep_center and u0 is not None and v0 is not None and _KEEP_CENTER_RE.search(raw_txt):
        return {"u": float(u0), "v": float(v0), "why": "text_keep_center_fallback"}
    return None


def _extract_refine_uv_fallback(
    res: dict[str, Any],
    *,
    u0: float | None = None,
    v0: float | None = None,
    bounds: dict[str, float] | None = None,
) -> dict[str, Any] | None:
    """当个别 VLM 在强制 tool_choice 下返回残缺工具参数、x/y 别名、推理文本、纯文本 JSON、坐标对或“保持不变”时安全兜底解析。"""
    targs = res.get("tool_args")
    if isinstance(targs, dict) and ("u" not in targs or "v" not in targs) and "x" in targs and "y" in targs:
        try:
            x_val = float(targs["x"])
            y_val = float(targs["y"])
            if math.isfinite(x_val) and math.isfinite(y_val) and bounds is not None:
                u_min = float(bounds.get("u_min", 0.0))
                u_max = float(bounds.get("u_max", 1000.0))
                v_min = float(bounds.get("v_min", 0.0))
                v_max = float(bounds.get("v_max", 1000.0))
                if u_min <= x_val <= u_max and v_min <= y_val <= v_max:
                    return {**targs, "u": x_val, "v": y_val, "why": str(targs.get("why") or "tool_args_xy_alias")}
        except (TypeError, ValueError):
            pass

    assistant = res.get("assistant_message")
    raw_tool_args_parts: list[str] = []
    if isinstance(assistant, dict):
        for tc in assistant.get("tool_calls") or []:
            if isinstance(tc, dict):
                fn = tc.get("function") or {}
                if isinstance(fn, dict) and fn.get("arguments"):
                    raw_tool_args_parts.append(str(fn.get("arguments")))
    if raw_tool_args_parts:
        parsed_raw_args = _extract_uv_from_text(
            "\n".join(raw_tool_args_parts).strip(),
            u0=u0,
            v0=v0,
            bounds=bounds,
            allow_keep_center=False,
        )
        if parsed_raw_args is not None:
            return parsed_raw_args

    text_candidates = [
        str(res.get("thought") or ""),
        str(res.get("content") or ""),
        str(res.get("text") or ""),
    ]
    if isinstance(assistant, dict):
        text_candidates.append(str(assistant.get("content") or ""))
    raw_txt = "\n".join(t for t in text_candidates if t).strip()
    parsed_main = _extract_uv_from_text(raw_txt, u0=u0, v0=v0, bounds=bounds)
    if parsed_main is not None:
        return parsed_main

    reasoning_parts = [str(res.get("reasoning") or "")]
    if isinstance(assistant, dict) and assistant.get("reasoning_content"):
        reasoning_parts.append(str(assistant.get("reasoning_content") or ""))
    reasoning_txt = "\n".join(t for t in reasoning_parts if t).strip()
    if reasoning_txt:
        return _extract_uv_from_text(reasoning_txt, u0=u0, v0=v0, bounds=bounds)
    return None


def _extract_refine_uv(
    res: dict[str, Any],
    *,
    u0: float | None = None,
    v0: float | None = None,
    bounds: dict[str, float] | None = None,
) -> dict[str, Any] | None:
    """优先读取工具调用参数（兼容字符串数值）；个别网关返回空参数时再从文本/assistant 内容兜底解析。"""
    targs = res.get("tool_args")
    if isinstance(targs, dict) and "u" in targs and "v" in targs:
        try:
            u_val = float(targs["u"])
            v_val = float(targs["v"])
            if math.isfinite(u_val) and math.isfinite(v_val):
                return {**targs, "u": u_val, "v": v_val}
        except (TypeError, ValueError):
            pass
    return _extract_refine_uv_fallback(res, u0=u0, v0=v0, bounds=bounds)


def _call_refine_with_uv(
    cfg: dict[str, str],
    messages: list[dict[str, Any]],
    abort_event: threading.Event,
    *,
    timeout_s: float,
    max_tokens: int,
    u0: float | None = None,
    v0: float | None = None,
    bounds: dict[str, float] | None = None,
) -> tuple[dict[str, Any], dict[str, Any] | None]:
    """强制工具调用精读 (u, v)；个别网关返回空参数时追加一次明确数值要求的重试。"""
    res = _lp()._call_llm_abortable(
        cfg,
        messages,
        abort_event,
        tools=_REFINE_PLACE_TOOLS,
        max_tokens=max_tokens,
        timeout_s=timeout_s,
        max_retries=0,
        enable_thinking=False,
        tool_choice={"type": "function", "function": {"name": "confirm_place_pixel"}},
    )
    if res.get("aborted"):
        return res, None
    targs = _extract_refine_uv(res, u0=u0, v0=v0, bounds=bounds)
    if targs is not None:
        return res, targs

    retry_msgs = messages + [
        {
            "role": "user",
            "content": (
                "上一轮未返回有效 u/v 数值。请重新输出目标中心的全局 [0..1000] 坐标："
                '你可以调用 confirm_place_pixel(u, v, why)，或直接回复纯 JSON：{"u": <数字>, "v": <数字>, "why": "<简短说明>"}，禁止空参数。'
            ),
        }
    ]
    retry_res = _lp()._call_llm_abortable(
        cfg,
        retry_msgs,
        abort_event,
        tools=_REFINE_PLACE_TOOLS,
        max_tokens=max_tokens,
        timeout_s=timeout_s,
        max_retries=0,
        enable_thinking=False,
        tool_choice="auto",
    )
    if retry_res.get("aborted"):
        return retry_res, None
    retry_res["latency_ms"] = int(res.get("latency_ms", 0)) + int(retry_res.get("latency_ms", 0))
    return retry_res, _extract_refine_uv(retry_res, u0=u0, v0=v0, bounds=bounds)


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
        is_container_target = bool(
            re.search(
                r"杯|盒|桶|碗|框|篮|盘|碟|槽|袋|罐|cup|box|bin|mug|bowl|basket|plate|tray|jar|container",
                instruction,
                re.IGNORECASE,
            )
        )
        is_elevated_surface = (not is_container_target) and float(target_height_mm) > 15.0
        if is_container_target:
            target_rule = (
                "- 当前放置目标为**敞口高容器（杯子/盒/碗等）**，后端会自动按 3D 相机射线扣除口沿高度视差！\n"
                "- **切勿猜测被杯壁遮挡的底部！** 请直接量取画面中最清晰、无遮挡的**顶部开口（杯口/盒口最外侧完整亮白椭圆口沿）**的左/右/上/下 4 条切线中点 `( (u_left+u_right)/2, (v_top+v_bottom)/2 )` 作为精准中心。\n"
                "- 若容器口沿有一侧超出视窗边缘被裁切，请向被裁切一侧的开口内部偏移至真实开口中心，切勿停留在近侧单边框壁上。"
            )
        elif is_elevated_surface:
            target_rule = (
                "- 当前放置目标为**具有一定高度的实体顶面（如积木/物体上方）**，后端会自动扣除顶面高度视差！\n"
                "- 请直接量取目标物体**顶部平坦表面**的左/右/上/下边缘中点作为精准中心，不要偏移到侧面阴影或底部桌面。"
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
        # 384px + SSE 流式 + 关闭冗长思考（enable_thinking=False）+ 10s 快速失败不重试：
        # 正常 1.5~3s 完成精读并命中缓存；若云节点拥塞立即放弃回退初估坐标，避免在后台重试占死专属实例并发拖慢主循环！
        res, targs = _call_refine_with_uv(
            cfg, messages, abort_event, timeout_s=10.0, max_tokens=512, u0=u0, v0=v0, bounds=bounds
        )
        if abort_event.is_set() or res.get("aborted"):
            return {"ok": False, "status": "aborted", "latency_ms": int(res.get("latency_ms", 0))}
        if targs is None:
            status = "no_tool_call" if res.get("tool_name") != "confirm_place_pixel" else "invalid_args"
            logger.warning(
                "place_pixel 局部放大精读未返回有效 (u, v)（tool=%r, status=%s, latency=%sms），回退初估坐标",
                res.get("tool_name"),
                status,
                res.get("latency_ms"),
            )
            return {"ok": False, "status": status, "latency_ms": int(res.get("latency_ms", 0))}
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
        res, targs = _call_refine_with_uv(
            cfg, messages, abort_event, timeout_s=12.0, max_tokens=512, u0=u0, v0=v0, bounds=bounds
        )
        if abort_event.is_set() or res.get("aborted"):
            return {"ok": False, "status": "aborted", "latency_ms": int(res.get("latency_ms", 0))}
        if targs is None:
            status = "no_tool_call" if res.get("tool_name") != "confirm_place_pixel" else "invalid_args"
            return {"ok": False, "status": status, "latency_ms": int(res.get("latency_ms", 0))}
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
