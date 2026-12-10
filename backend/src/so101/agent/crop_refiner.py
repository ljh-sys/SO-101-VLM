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
        res = _lp()._call_llm_abortable(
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
        res = _lp()._call_llm_abortable(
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
