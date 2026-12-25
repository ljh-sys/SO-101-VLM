"""OpenAI 兼容的大模型客户端（支持 Chat Completions 与 Responses API）。"""
from __future__ import annotations

import base64
import io
import ipaddress
import json
import logging
import re
import time
import urllib.error
import urllib.parse
import urllib.request
import uuid
from typing import Any

from PIL import Image

from so101.core.crypto import decrypt_secret
from so101.core.errors import ConfigurationError
from so101.repositories import settings_repo

_TRANSIENT_HTTP_CODES = {429, 500, 502, 503, 504}
logger = logging.getLogger(__name__)

_TRANSIENT_MARKERS = ("rpm", "rate", "timeout", "temporarily", "overloaded", "thinking")

_LLM_SETTING_KEYS = (
    "llm_api_key",
    "llm_base_url",
    "llm_model",
    "llm_provider",
    "llm_system_prompt",
)


def load_config() -> dict[str, str]:
    cfg = settings_repo.get_many(_LLM_SETTING_KEYS)
    if cfg.get("llm_api_key"):
        cfg["llm_api_key"] = decrypt_secret(cfg["llm_api_key"])
    if not cfg.get("llm_api_key"):
        raise ConfigurationError("未配置大模型 API Key，请先到「设置」页面配置")
    return cfg


def use_responses_api(cfg: dict[str, str]) -> bool:
    """判断当前配置是否应使用 OpenAI Responses API (/v1/responses)。"""
    raw_base = (cfg.get("llm_base_url") or "").strip().rstrip("/").lower()
    if raw_base.endswith("/responses"):
        return True
    if raw_base.endswith("/chat/completions"):
        return False
    model = (cfg.get("llm_model") or "").strip().lower()
    if model.startswith("gpt-6") or "astra" in model:
        return True
    return False


def build_chat_endpoint(raw_base: str) -> str:
    base = (raw_base or "https://api.openai.com/v1").strip().rstrip("/")
    if base.endswith("/chat/completions"):
        return base
    if base.endswith("/responses"):
        base = base[: -len("/responses")]
    if not base.endswith("/v1"):
        base += "/v1"
    return f"{base}/chat/completions"


def build_responses_endpoint(raw_base: str) -> str:
    base = (raw_base or "https://api.openai.com/v1").strip().rstrip("/")
    if base.endswith("/responses"):
        return base
    if base.endswith("/chat/completions"):
        base = base[: -len("/chat/completions")]
    if not base.endswith("/v1"):
        base += "/v1"
    return f"{base}/responses"


def build_models_endpoint(raw_base: str) -> str:
    """构造 OpenAI 兼容的 `/models` 列表拉取地址。"""
    base = (raw_base or "https://api.openai.com/v1").strip().rstrip("/")
    for suffix in ("/chat/completions", "/responses", "/models"):
        if base.endswith(suffix):
            base = base[: -len(suffix)]
    if not re.search(r"/v\d+(beta)?$", base, re.IGNORECASE):
        base += "/v1"
    return f"{base}/models"


def _make_probe_jpeg_b64() -> str:
    """生成 48x48 红蓝双色块测试图，用于校验接口是否支持多模态视觉输入。"""
    img = Image.new("RGB", (48, 48), (255, 255, 255))
    px = img.load()
    for y in range(8, 40):
        for x in range(8, 24):
            px[x, y] = (220, 20, 20)
        for x in range(24, 40):
            px[x, y] = (20, 90, 220)
    buf = io.BytesIO()
    img.save(buf, format="JPEG", quality=85)
    return base64.b64encode(buf.getvalue()).decode("ascii")


_BLOCKED_METADATA_HOSTS = frozenset(
    {
        "169.254.169.254",
        "100.100.100.200",
        "fd00:ec2::254",
        "metadata.google.internal",
        "metadata.goog",
        "metadata.aliyuncs.com",
    }
)


def validate_llm_endpoint_url(url: str) -> str:
    """校验大模型请求地址仅使用 http/https 且禁止访问云主机元数据地址（保留公网与局域网本地模型可用）。"""
    clean = (url or "").strip()
    parsed = urllib.parse.urlparse(clean)
    if parsed.scheme not in ("http", "https") or not parsed.hostname:
        raise ValueError(f"非法大模型接口地址（仅允许 http/https 协议）: {clean!r}")
    host = parsed.hostname.strip().lower().rstrip(".")
    if host in _BLOCKED_METADATA_HOSTS:
        raise ValueError(f"已拦截受限云元数据地址: {host}")
    try:
        ip_obj = ipaddress.ip_address(host)
        if ip_obj.is_link_local or str(ip_obj) == "100.100.100.200":
            raise ValueError(f"已拦截链路本地/云元数据地址: {host}")
    except ValueError as exc:
        if "已拦截" in str(exc):
            raise
    return clean


def fetch_available_models(base_url: str, api_key: str, *, timeout_s: float = 12.0) -> dict[str, Any]:
    """向大模型网关拉取可用模型列表（OpenAI 兼容 `/models` 接口）。"""
    endpoint = validate_llm_endpoint_url(build_models_endpoint(base_url))
    headers = {"User-Agent": "so101-agent/1.0"}
    if api_key.strip():
        headers["Authorization"] = f"Bearer {api_key.strip()}"
    req = urllib.request.Request(endpoint, headers=headers, method="GET")
    t0 = time.monotonic()
    try:
        with urllib.request.urlopen(req, timeout=timeout_s) as resp:
            raw = resp.read().decode("utf-8", errors="replace")
    except urllib.error.HTTPError as exc:
        body = exc.read().decode("utf-8", errors="replace")
        raise RuntimeError(f"拉取模型列表失败 (HTTP {exc.code}): {body[:260]}") from exc
    except Exception as exc:
        raise RuntimeError(f"拉取模型列表失败: {exc}") from exc

    latency_ms = int((time.monotonic() - t0) * 1000)
    try:
        data = json.loads(raw)
    except json.JSONDecodeError as exc:
        raise RuntimeError(f"模型列表响应不是合法 JSON: {raw[:160]}") from exc

    models: list[str] = []
    if isinstance(data, dict):
        items = data.get("data") if isinstance(data.get("data"), list) else data.get("models")
        if isinstance(items, list):
            for item in items:
                if isinstance(item, str) and item.strip():
                    models.append(item.strip())
                elif isinstance(item, dict):
                    mid = item.get("id") or item.get("name") or item.get("model")
                    if isinstance(mid, str) and mid.strip():
                        models.append(mid.strip().removeprefix("models/"))
    elif isinstance(data, list):
        for item in data:
            if isinstance(item, str) and item.strip():
                models.append(item.strip())
            elif isinstance(item, dict) and isinstance(item.get("id"), str):
                models.append(item["id"].strip())

    unique_models = sorted(dict.fromkeys(models))
    return {
        "ok": True,
        "endpoint": endpoint,
        "latency_ms": latency_ms,
        "count": len(unique_models),
        "models": unique_models,
    }


def test_vlm_connectivity(
    *,
    base_url: str,
    api_key: str,
    model: str,
    check_vision: bool = True,
    timeout_s: float = 20.0,
) -> dict[str, Any]:
    """测试大模型 API 连通性与多模态识图能力（自动兼容 Chat Completions 与 Responses API）。"""
    clean_model = (model or "").strip()
    if not clean_model:
        return {"ok": False, "error": "请先填写模型名称"}
    cfg = {"llm_base_url": base_url.strip(), "llm_model": clean_model, "llm_api_key": api_key.strip()}
    responses_mode = use_responses_api(cfg)
    endpoint = build_responses_endpoint(base_url) if responses_mode else build_chat_endpoint(base_url)

    t0 = time.monotonic()
    if responses_mode:
        content_parts: list[dict[str, Any]] = [
            {"type": "input_text", "text": "只回复 OK 两个字母，用于连通性测试。"}
        ]
        if check_vision:
            b64 = _make_probe_jpeg_b64()
            content_parts.append({"type": "input_image", "image_url": f"data:image/jpeg;base64,{b64}"})
        payload: dict[str, Any] = {
            "model": clean_model,
            "input": [{"type": "message", "role": "user", "content": content_parts}],
            "max_output_tokens": 32,
        }
    else:
        user_content: Any
        if check_vision:
            b64 = _make_probe_jpeg_b64()
            user_content = [
                {"type": "text", "text": "只回复 OK 两个字母，用于多模态连通性测试。"},
                {"type": "image_url", "image_url": {"url": f"data:image/jpeg;base64,{b64}"}},
            ]
        else:
            user_content = "只回复 OK 两个字母，用于连通性测试。"
        payload = {
            "model": clean_model,
            "messages": [{"role": "user", "content": user_content}],
            "max_tokens": 32,
            "temperature": 0.0,
        }

    headers = {"Content-Type": "application/json", "User-Agent": "so101-agent/1.0"}
    if api_key.strip():
        headers["Authorization"] = f"Bearer {api_key.strip()}"
    endpoint = validate_llm_endpoint_url(endpoint)
    req = urllib.request.Request(
        endpoint,
        data=json.dumps(payload, ensure_ascii=False).encode("utf-8"),
        headers=headers,
        method="POST",
    )
    try:
        with urllib.request.urlopen(req, timeout=timeout_s) as resp:
            raw = resp.read().decode("utf-8", errors="replace")
        latency_ms = int((time.monotonic() - t0) * 1000)
        data = json.loads(raw)
    except urllib.error.HTTPError as exc:
        latency_ms = int((time.monotonic() - t0) * 1000)
        body = exc.read().decode("utf-8", errors="replace")
        return {
            "ok": False,
            "endpoint": endpoint,
            "api_mode": "responses" if responses_mode else "chat",
            "vision_checked": check_vision,
            "latency_ms": latency_ms,
            "error": f"HTTP {exc.code}: {body[:260]}",
        }
    except Exception as exc:
        latency_ms = int((time.monotonic() - t0) * 1000)
        return {
            "ok": False,
            "endpoint": endpoint,
            "api_mode": "responses" if responses_mode else "chat",
            "vision_checked": check_vision,
            "latency_ms": latency_ms,
            "error": str(exc),
        }

    reply_text = ""
    if responses_mode:
        if isinstance(data.get("output_text"), str):
            reply_text = data["output_text"].strip()
        else:
            chunks: list[str] = []
            for item in data.get("output") or []:
                if isinstance(item, dict) and item.get("type") == "message":
                    for part in item.get("content") or []:
                        if isinstance(part, dict) and isinstance(part.get("text"), str):
                            chunks.append(part["text"])
            reply_text = "".join(chunks).strip()
    else:
        choice = (data.get("choices") or [{}])[0]
        msg = choice.get("message") or {}
        reply_text = str(msg.get("content") or msg.get("reasoning_content") or "").strip()

    return {
        "ok": True,
        "endpoint": endpoint,
        "api_mode": "responses" if responses_mode else "chat",
        "vision_checked": check_vision,
        "latency_ms": latency_ms,
        "reply": reply_text[:120] or "(空响应)",
    }


def _clean_json_text(raw: str) -> str:
    """清洗模型偶发包裹的 Markdown 代码块、多余尾随逗号及前后杂文本。"""
    clean = raw.strip()
    if "```json" in clean:
        clean = clean.split("```json", 1)[1].split("```", 1)[0].strip()
    elif "```" in clean:
        clean = clean.split("```", 1)[1].split("```", 1)[0].strip()
    start = clean.find("{")
    end = clean.rfind("}")
    if start != -1 and end > start:
        clean = clean[start : end + 1]
    # 去掉对象或数组末尾多余逗号，如 {"u": 500,}
    clean = re.sub(r",\s*([}\]])", r"\1", clean)
    return clean


def parse_tool_arguments(raw_args: Any) -> tuple[dict[str, Any], str]:
    """容错解析 VLM 工具参数，返回 (args_dict, parse_error)。"""
    if raw_args is None:
        return {}, ""
    if isinstance(raw_args, dict):
        return dict(raw_args), ""
    if not isinstance(raw_args, str):
        return {}, f"工具参数类型错误（期望 JSON 对象，收到 {type(raw_args).__name__}）"
    text = raw_args.strip()
    if not text:
        return {}, ""
    for candidate in (text, _clean_json_text(text)):
        try:
            obj = json.loads(candidate)
            if isinstance(obj, dict):
                return obj, ""
            return {}, "工具参数必须为 JSON 对象"
        except json.JSONDecodeError:
            continue
    return {}, f"工具参数 JSON 解析失败: {text[:120]}"


def extract_json_fallback(text: str) -> tuple[str, dict[str, Any]] | None:
    """解析模型输出的 JSON 文本动作（自动清洗 Markdown 围栏与尾逗号）。"""
    clean = _clean_json_text(text)
    if not clean.startswith("{"):
        return None
    try:
        obj = json.loads(clean)
    except json.JSONDecodeError:
        return None
    if not isinstance(obj, dict):
        return None
    if isinstance(obj.get("tool"), str):
        args = obj.get("args") or obj.get("arguments") or {}
        if isinstance(args, dict):
            return obj["tool"].strip(), args
    if isinstance(obj.get("name"), str) and isinstance(obj.get("arguments"), dict):
        return obj["name"].strip(), obj["arguments"]
    return None


def _convert_messages_for_responses(
    messages: list[dict[str, Any]],
) -> tuple[str, list[dict[str, Any]]]:
    """将内部 Chat Completions 格式的 messages 转换为 Responses API 的 instructions + input。"""
    instructions_parts: list[str] = []
    input_items: list[dict[str, Any]] = []

    for msg in messages:
        role = str(msg.get("role") or "user")
        content = msg.get("content")

        if role == "system":
            if isinstance(content, str) and content.strip():
                instructions_parts.append(content.strip())
            elif isinstance(content, list):
                texts = [str(p.get("text", "")) for p in content if isinstance(p, dict) and p.get("type") == "text"]
                joined = "\n".join(t for t in texts if t).strip()
                if joined:
                    instructions_parts.append(joined)
            continue

        if role == "tool":
            input_items.append(
                {
                    "type": "function_call_output",
                    "call_id": str(msg.get("tool_call_id") or ""),
                    "output": str(content or ""),
                }
            )
            continue

        if role == "assistant":
            if isinstance(content, str) and content.strip():
                input_items.append(
                    {
                        "role": "assistant",
                        "content": [{"type": "output_text", "text": content}],
                    }
                )
            for tc in msg.get("tool_calls") or []:
                fn = tc.get("function") or {}
                call_id = str(tc.get("id") or f"call_{uuid.uuid4().hex[:8]}")
                raw_args = fn.get("arguments", "{}")
                if not isinstance(raw_args, str):
                    raw_args = json.dumps(raw_args, ensure_ascii=False)
                input_items.append(
                    {
                        "type": "function_call",
                        "call_id": call_id,
                        "name": str(fn.get("name", "")),
                        "arguments": raw_args,
                    }
                )
            continue

        # user (or other)
        if isinstance(content, str):
            input_items.append(
                {
                    "role": "user",
                    "content": [{"type": "input_text", "text": content}],
                }
            )
        elif isinstance(content, list):
            parts: list[dict[str, Any]] = []
            for part in content:
                if not isinstance(part, dict):
                    continue
                ptype = part.get("type")
                if ptype == "text":
                    parts.append({"type": "input_text", "text": str(part.get("text", ""))})
                elif ptype == "image_url":
                    img = part.get("image_url")
                    url = img.get("url", "") if isinstance(img, dict) else str(img or "")
                    if url:
                        parts.append({"type": "input_image", "image_url": url})
            if parts:
                input_items.append({"role": "user", "content": parts})

    return "\n\n".join(instructions_parts), input_items


def _convert_tools_for_responses(tools: list[dict[str, Any]]) -> list[dict[str, Any]]:
    converted: list[dict[str, Any]] = []
    for tool in tools:
        if tool.get("type") == "function" and isinstance(tool.get("function"), dict):
            fn = tool["function"]
            converted.append(
                {
                    "type": "function",
                    "name": fn["name"],
                    "description": fn.get("description", ""),
                    "parameters": fn.get("parameters", {"type": "object", "properties": {}}),
                }
            )
        else:
            converted.append(tool)
    return converted


def _read_sse_chat_response(resp: Any, *, total_deadline: float) -> dict[str, Any]:
    """将 OpenAI 兼容 SSE 流式响应聚合为标准 Chat Completions JSON，防网关无响应断连。"""
    content_type = str(getattr(resp, "headers", {}).get("Content-Type") or "").lower()
    if "application/json" in content_type:
        return json.loads(resp.read().decode("utf-8"))

    content_parts: list[str] = []
    reasoning_parts: list[str] = []
    tool_calls_by_idx: dict[int, dict[str, Any]] = {}
    usage: dict[str, Any] | None = None
    finish_reason: str | None = None
    first_raw_lines: list[str] = []
    saw_sse = False

    while True:
        if time.monotonic() > total_deadline:
            raise TimeoutError("SSE stream exceeded total deadline")
        raw_line = resp.readline()
        if not raw_line:
            break
        line = raw_line.decode("utf-8", errors="replace").strip()
        if not line:
            continue
        if not saw_sse and line.startswith("{"):
            first_raw_lines.append(line)
            rest = resp.read().decode("utf-8", errors="replace")
            return json.loads("".join(first_raw_lines) + rest)
        if not line.startswith("data:"):
            continue
        saw_sse = True
        data_str = line[5:].strip()
        if not data_str or data_str == "[DONE]":
            if data_str == "[DONE]":
                break
            continue
        try:
            chunk = json.loads(data_str)
        except json.JSONDecodeError:
            continue
        if isinstance(chunk.get("usage"), dict) and chunk["usage"]:
            usage = chunk["usage"]
        choices = chunk.get("choices") or []
        if not choices or not isinstance(choices[0], dict):
            continue
        ch0 = choices[0]
        if ch0.get("finish_reason"):
            finish_reason = str(ch0["finish_reason"])
        delta = ch0.get("delta") or {}
        if not isinstance(delta, dict):
            continue
        if isinstance(delta.get("content"), str) and delta["content"]:
            content_parts.append(delta["content"])
        r_piece = delta.get("reasoning_content")
        if r_piece is None:
            r_piece = delta.get("reasoning")
        if isinstance(r_piece, str) and r_piece:
            reasoning_parts.append(r_piece)
        for tc in delta.get("tool_calls") or []:
            if not isinstance(tc, dict):
                continue
            idx = int(tc.get("index", 0))
            slot = tool_calls_by_idx.setdefault(
                idx,
                {"id": "", "type": "function", "function": {"name": "", "arguments": ""}},
            )
            if tc.get("id"):
                slot["id"] = str(tc["id"])
            if tc.get("type"):
                slot["type"] = str(tc["type"])
            fn = tc.get("function") or {}
            if isinstance(fn, dict):
                if isinstance(fn.get("name"), str) and fn["name"]:
                    slot["function"]["name"] += fn["name"]
                if isinstance(fn.get("arguments"), str) and fn["arguments"]:
                    slot["function"]["arguments"] += fn["arguments"]

    if not saw_sse and not content_parts and not tool_calls_by_idx:
        raise RuntimeError("SSE 响应为空或连接提前关闭")

    msg: dict[str, Any] = {"role": "assistant", "content": "".join(content_parts)}
    if reasoning_parts:
        msg["reasoning_content"] = "".join(reasoning_parts)
    if tool_calls_by_idx:
        msg["tool_calls"] = [tool_calls_by_idx[i] for i in sorted(tool_calls_by_idx)]
    out: dict[str, Any] = {
        "choices": [{"index": 0, "message": msg, "finish_reason": finish_reason or "stop"}]
    }
    if usage is not None:
        out["usage"] = usage
    return out


def _post_json_with_retry(
    endpoint: str,
    api_key: str,
    payload: dict[str, Any],
    *,
    timeout_s: float = 45.0,
    max_retries: int = 3,
) -> tuple[dict[str, Any], int]:
    t0 = time.monotonic()
    last_err: Exception | None = None
    data: dict[str, Any] | None = None
    backoff_delays = (0.4, 1.0, 2.0)[: max(0, int(max_retries))]
    req_timeout = max(5.0, float(timeout_s))

    endpoint = validate_llm_endpoint_url(endpoint)
    total_attempts = len(backoff_delays) + 1
    for attempt in range(total_attempts):
        is_stream = bool(payload.get("stream"))
        # 多模态首帧预填充 + 思考模型首包在云网关高峰期常需 15~26s：
        # 首轮给足合理首包窗口（非思考 20s / 思考 26s），若发生读超时重试则逐次放宽至 req_timeout。
        base_chunk_cap = 20.0 if payload.get("enable_thinking") is False else 26.0
        if not is_stream:
            sock_timeout = req_timeout
        elif attempt == 0:
            sock_timeout = min(req_timeout, base_chunk_cap)
        elif attempt < len(backoff_delays):
            sock_timeout = min(req_timeout, base_chunk_cap * 1.5)
        else:
            sock_timeout = req_timeout
        # 若流式通道遇到网关提前断连（RemoteDisconnected / 空 SSE），第 2 次重试立即降级非流式，
        # 不再硬扛到末次重试才切通道白耗 30~60s。
        if (
            is_stream
            and attempt >= 1
            and last_err is not None
            and any(k in str(last_err).lower() for k in ("remote end closed", "remotedisconnected", "incompleteread", "sse 响应为空"))
        ):
            payload = {k: v for k, v in payload.items() if k not in ("stream", "stream_options")}
            is_stream = False
            sock_timeout = req_timeout
        headers = {
            "Content-Type": "application/json",
            "Authorization": f"Bearer {api_key}",
            **({"Accept": "text/event-stream"} if is_stream else {}),
        }
        if attempt > 0:
            headers["Connection"] = "close"
        req = urllib.request.Request(
            endpoint,
            data=json.dumps(payload).encode("utf-8"),
            headers=headers,
        )
        try:
            attempt_deadline = time.monotonic() + max(req_timeout, sock_timeout)
            with urllib.request.urlopen(req, timeout=sock_timeout) as resp:
                if is_stream:
                    data = _read_sse_chat_response(resp, total_deadline=attempt_deadline)
                else:
                    data = json.loads(resp.read().decode("utf-8"))
            break
        except urllib.error.HTTPError as exc:
            body = exc.read().decode("utf-8", errors="replace")
            body_l = body.lower()
            # 部分网关不支持 stream_options / stream 时自动降级重试
            if "stream_options" in payload and exc.code in (400, 422) and ("stream_options" in body_l or "extra" in body_l or "unknown" in body_l):
                payload.pop("stream_options", None)
                last_err = exc
                continue
            if payload.get("stream") and exc.code in (400, 422) and "stream" in body_l:
                payload.pop("stream", None)
                payload.pop("stream_options", None)
                last_err = exc
                continue
            # 端点不支持 tools 时去掉后重试
            if "tools" in payload and exc.code in (400, 422) and "tool" in body_l:
                payload.pop("tools", None)
                payload.pop("tool_choice", None)
                last_err = exc
                continue
            # 某些推理模型不支持 temperature 时去掉后重试
            if "temperature" in payload and exc.code in (400, 422) and "temperature" in body_l:
                payload.pop("temperature", None)
                last_err = exc
                continue
            # 某些非阿里云兼容网关不支持 thinking_budget / enable_thinking 时自动剥离重试
            if (
                ("thinking_budget" in payload or "enable_thinking" in payload)
                and exc.code in (400, 422)
                and ("thinking" in body_l or "extra" in body_l or "unknown" in body_l or "invalid" in body_l)
            ):
                payload.pop("thinking_budget", None)
                payload.pop("enable_thinking", None)
                last_err = exc
                continue
            is_transient = exc.code in _TRANSIENT_HTTP_CODES or any(m in body_l for m in _TRANSIENT_MARKERS)
            if is_transient and attempt < len(backoff_delays):
                last_err = exc
                time.sleep(backoff_delays[attempt])
                continue
            raise RuntimeError(f"大模型 API 请求失败 HTTP {exc.code}: {body[:300]}") from exc
        except Exception as exc:
            last_err = exc
            if attempt < len(backoff_delays):
                logger.warning(
                    "LLM API 第 %d/%d 次请求异常 (%s, timeout=%.1fs)，%.1fs 后重试",
                    attempt + 1,
                    total_attempts,
                    exc,
                    sock_timeout,
                    backoff_delays[attempt],
                )
                time.sleep(backoff_delays[attempt])
                continue

    if data is None:
        raise RuntimeError(f"大模型 API 请求异常: {last_err}")

    latency_ms = int((time.monotonic() - t0) * 1000)
    return data, latency_ms



def sanitize_messages_for_llm(messages: list[dict[str, Any]]) -> list[dict[str, Any]]:
    """清洗多轮消息：移除供应商私有字段，并合并连续重复 user 消息防止网关模板错乱或乱码幻觉。"""
    cleaned: list[dict[str, Any]] = []
    for raw in messages:
        if not isinstance(raw, dict):
            continue
        role = str(raw.get("role") or "user")
        content = raw.get("content")
        if role == "assistant":
            msg: dict[str, Any] = {"role": "assistant", "content": content if isinstance(content, str) else ""}
            tcs = raw.get("tool_calls")
            if isinstance(tcs, list) and tcs:
                clean_tcs = []
                for tc in tcs:
                    if not isinstance(tc, dict):
                        continue
                    fn = tc.get("function") or {}
                    raw_args = fn.get("arguments", "{}")
                    if not isinstance(raw_args, str):
                        raw_args = json.dumps(raw_args, ensure_ascii=False)
                    clean_tcs.append(
                        {
                            "id": str(tc.get("id") or f"call_{uuid.uuid4().hex[:8]}"),
                            "type": "function",
                            "function": {"name": str(fn.get("name", "")), "arguments": raw_args},
                        }
                    )
                if clean_tcs:
                    msg["tool_calls"] = clean_tcs
            cleaned.append(msg)
            continue
        if role == "tool":
            cleaned.append(
                {
                    "role": "tool",
                    "tool_call_id": str(raw.get("tool_call_id") or ""),
                    "content": content if isinstance(content, str) else json.dumps(content, ensure_ascii=False),
                }
            )
            continue
        if role == "user" and cleaned and cleaned[-1].get("role") == "user":
            # 合并相邻两条 user 消息，严格维持角色交替
            prev = cleaned[-1]
            prev_c = prev.get("content")
            if isinstance(prev_c, list) and isinstance(content, str):
                prev["content"] = list(prev_c) + [{"type": "text", "text": content}]
            elif isinstance(prev_c, str) and isinstance(content, str):
                prev["content"] = f"{prev_c}\n{content}" if prev_c else content
            elif isinstance(prev_c, str) and isinstance(content, list):
                prev["content"] = ([{"type": "text", "text": prev_c}] if prev_c else []) + list(content)
            elif isinstance(prev_c, list) and isinstance(content, list):
                prev["content"] = list(prev_c) + list(content)
            continue
        cleaned.append({"role": role, "content": content})
    return cleaned


def extract_usage_telemetry(data: dict[str, Any]) -> dict[str, int]:
    """统一提取 Chat Completions / Responses API 响应中的 Token 用量与前缀缓存命中统计。"""
    raw = data.get("usage") if isinstance(data, dict) else None
    if not isinstance(raw, dict):
        return {}

    def _int_val(val: Any) -> int:
        try:
            return max(0, int(val))
        except (TypeError, ValueError):
            return 0

    prompt_tokens = _int_val(raw.get("prompt_tokens", raw.get("input_tokens", 0)))
    completion_tokens = _int_val(raw.get("completion_tokens", raw.get("output_tokens", 0)))
    total_tokens = _int_val(raw.get("total_tokens", prompt_tokens + completion_tokens))

    p_details = raw.get("prompt_tokens_details") or raw.get("input_tokens_details") or {}
    c_details = raw.get("completion_tokens_details") or raw.get("output_tokens_details") or {}
    cached_tokens = _int_val(
        (p_details.get("cached_tokens") if isinstance(p_details, dict) else 0)
        or raw.get("cached_tokens")
        or raw.get("cache_read_input_tokens")
        or 0
    )
    reasoning_tokens = _int_val(
        (c_details.get("reasoning_tokens") if isinstance(c_details, dict) else 0)
        or raw.get("reasoning_tokens")
        or 0
    )
    if prompt_tokens == 0 and completion_tokens == 0 and total_tokens == 0:
        return {}
    return {
        "prompt_tokens": prompt_tokens,
        "cached_tokens": cached_tokens,
        "completion_tokens": completion_tokens,
        "reasoning_tokens": reasoning_tokens,
        "total_tokens": total_tokens,
    }


def _call_responses_step(
    cfg: dict[str, str],
    messages: list[dict[str, Any]],
    tools: list[dict[str, Any]],
    *,
    max_tokens: int = 4096,
    timeout_s: float = 45.0,
    max_retries: int = 3,
    tool_choice: Any = "auto",
) -> dict[str, Any]:
    endpoint = build_responses_endpoint(cfg.get("llm_base_url", ""))
    instructions, input_items = _convert_messages_for_responses(sanitize_messages_for_llm(messages))
    resp_tools = _convert_tools_for_responses(tools)

    payload: dict[str, Any] = {
        "model": cfg["llm_model"],
        "input": input_items,
        "max_output_tokens": int(max_tokens),
    }
    if instructions:
        payload["instructions"] = instructions
    if resp_tools:
        payload["tools"] = resp_tools
        payload["tool_choice"] = tool_choice

    try:
        data, latency_ms = _post_json_with_retry(
            endpoint, cfg["llm_api_key"], payload, timeout_s=timeout_s, max_retries=max_retries
        )
    except RuntimeError as exc:
        if payload.get("tool_choice") != "auto" and "HTTP 400" in str(exc):
            payload["tool_choice"] = "auto"
            data, latency_ms = _post_json_with_retry(
                endpoint, cfg["llm_api_key"], payload, timeout_s=timeout_s, max_retries=max_retries
            )
        else:
            raise

    output_items = data.get("output") or []
    text_parts: list[str] = []
    reasoning_parts: list[str] = []
    fn_call: dict[str, Any] | None = None

    for item in output_items:
        if not isinstance(item, dict):
            continue
        itype = item.get("type")
        if itype == "function_call" and fn_call is None:
            fn_call = item
        elif itype == "message":
            for part in item.get("content") or []:
                if isinstance(part, dict) and part.get("type") in ("output_text", "text"):
                    txt = str(part.get("text") or "").strip()
                    if txt:
                        text_parts.append(txt)
        elif itype == "reasoning":
            for part in item.get("summary") or []:
                if isinstance(part, dict) and part.get("text"):
                    reasoning_parts.append(str(part["text"]).strip())

    content = "\n".join(text_parts).strip()
    if not content and isinstance(data.get("output_text"), str):
        content = data["output_text"].strip()
    reasoning = "\n".join(reasoning_parts).strip()

    if fn_call is not None:
        call_id = str(fn_call.get("call_id") or fn_call.get("id") or f"call_{uuid.uuid4().hex[:8]}")
        tool_name = str(fn_call.get("name", "")).strip()
        raw_args = fn_call.get("arguments", "{}")
        args, parse_err = parse_tool_arguments(raw_args)
        assistant_message = {
            "role": "assistant",
            "content": content,
            "tool_calls": [
                {
                    "id": call_id,
                    "type": "function",
                    "function": {
                        "name": tool_name,
                        "arguments": json.dumps(args, ensure_ascii=False) if not parse_err else str(raw_args),
                    },
                }
            ],
        }
        usage_info = extract_usage_telemetry(data)
        out: dict[str, Any] = {
            "latency_ms": latency_ms,
            "usage": usage_info,
            "assistant_message": assistant_message,
            "tool_call_id": call_id,
            "has_native_tool_call": True,
            "tool_name": tool_name,
            "tool_args": args,
            "parse_error": parse_err,
            "content": content,
            "thought": str(args.get("why") or args.get("summary") or "").strip() or f"执行 {tool_name}",
        }
        if reasoning:
            out["reasoning"] = reasoning
        return out

    usage_info = extract_usage_telemetry(data)
    parsed = extract_json_fallback(content)
    if parsed is not None:
        tool_name, args = parsed
        out = {
            "latency_ms": latency_ms,
            "usage": usage_info,
            "assistant_message": {"role": "assistant", "content": content},
            "tool_call_id": None,
            "has_native_tool_call": False,
            "tool_name": tool_name,
            "tool_args": args,
            "content": content,
            "thought": str(args.get("why") or args.get("summary") or "").strip() or f"执行 {tool_name}",
        }
        if reasoning:
            out["reasoning"] = reasoning
        return out

    out = {
        "latency_ms": latency_ms,
        "usage": usage_info,
        "assistant_message": {"role": "assistant", "content": content},
        "tool_call_id": None,
        "has_native_tool_call": False,
        "tool_name": "",
        "tool_args": {},
        "content": content,
        "thought": (content[:160] if content and not content.isascii() else "模型未返回有效工具调用"),
    }
    if reasoning:
        out["reasoning"] = reasoning
    return out


def call_llm_step(
    cfg: dict[str, str],
    messages: list[dict[str, Any]],
    tools: list[dict[str, Any]],
    *,
    max_tokens: int = 4096,
    timeout_s: float = 45.0,
    max_retries: int = 3,
    thinking_budget: int | None = None,
    enable_thinking: bool | None = None,
    tool_choice: Any = "auto",
) -> dict[str, Any]:
    """调用大模型单步决策（自动适配 Chat Completions 与 Responses API），失败时退避重试。"""
    if use_responses_api(cfg):
        return _call_responses_step(
            cfg,
            messages,
            tools,
            max_tokens=max_tokens,
            timeout_s=timeout_s,
            max_retries=max_retries,
            tool_choice=tool_choice,
        )

    endpoint = build_chat_endpoint(cfg.get("llm_base_url", ""))

    payload: dict[str, Any] = {
        "model": cfg["llm_model"],
        "messages": sanitize_messages_for_llm(messages),
        "tools": tools,
        "tool_choice": tool_choice,
        "temperature": 0.2,
        "max_tokens": int(max_tokens),
        # 默认开启 SSE 流式接收，使思考模型首包在 ~1s 内持续保活，彻底避免云网关静默超时断连（RemoteDisconnected）
        "stream": True,
        "stream_options": {"include_usage": True},
    }
    if enable_thinking is False:
        payload["enable_thinking"] = False
    elif thinking_budget is not None and int(thinking_budget) > 0:
        payload["thinking_budget"] = int(thinking_budget)

    try:
        data, latency_ms = _post_json_with_retry(
            endpoint, cfg["llm_api_key"], payload, timeout_s=timeout_s, max_retries=max_retries
        )
    except RuntimeError as exc:
        # 兼容不支持 thinking_budget 或强制 tool_choice 对象语法的网关：HTTP 400 时自动降级重试一次
        if ("thinking_budget" in payload or payload.get("tool_choice") != "auto") and "HTTP 400" in str(exc):
            payload.pop("thinking_budget", None)
            payload["tool_choice"] = "auto"
            data, latency_ms = _post_json_with_retry(
                endpoint, cfg["llm_api_key"], payload, timeout_s=timeout_s, max_retries=max_retries
            )
        else:
            raise

    usage_info = extract_usage_telemetry(data)
    choice = (data.get("choices") or [{}])[0]
    message = choice.get("message") or {}
    content = (message.get("content") or "").strip()
    reasoning = (message.get("reasoning_content") or message.get("reasoning") or "").strip()
    tool_calls = message.get("tool_calls") or []

    if tool_calls:
        tc = tool_calls[0]
        fn = tc.get("function") or {}
        tool_name = str(fn.get("name", "")).strip()
        raw_args = fn.get("arguments", "{}")
        args, parse_err = parse_tool_arguments(raw_args)
        call_id = str(tc.get("id") or f"call_{uuid.uuid4().hex[:8]}")
        clean_assistant_msg = {
            "role": "assistant",
            "content": content,
            "tool_calls": [
                {
                    "id": call_id,
                    "type": "function",
                    "function": {
                        "name": tool_name,
                        "arguments": json.dumps(args, ensure_ascii=False) if not parse_err else str(raw_args),
                    },
                }
            ],
        }
        out: dict[str, Any] = {
            "latency_ms": latency_ms,
            "usage": usage_info,
            "assistant_message": clean_assistant_msg,
            "tool_call_id": call_id,
            "has_native_tool_call": True,
            "tool_name": tool_name,
            "tool_args": args,
            "parse_error": parse_err,
            "content": content,
            "thought": str(args.get("why") or args.get("summary") or "").strip() or f"执行 {tool_name}",
        }
        if reasoning:
            out["reasoning"] = reasoning
        return out

    # 没有原生 tool_call 时尝试解析 JSON 文本
    parsed = extract_json_fallback(content)
    if parsed is not None:
        tool_name, args = parsed
        out = {
            "latency_ms": latency_ms,
            "usage": usage_info,
            "assistant_message": {"role": "assistant", "content": content},
            "tool_call_id": None,
            "has_native_tool_call": False,
            "tool_name": tool_name,
            "tool_args": args,
            "content": content,
            "thought": str(args.get("why") or args.get("summary") or "").strip() or f"执行 {tool_name}",
        }
        if reasoning:
            out["reasoning"] = reasoning
        return out

    out = {
        "latency_ms": latency_ms,
        "usage": usage_info,
        "assistant_message": {"role": "assistant", "content": content},
        "tool_call_id": None,
        "has_native_tool_call": False,
        "tool_name": "",
        "tool_args": {},
        "content": content,
        "thought": (content[:160] if content and not content.isascii() else "模型未返回有效工具调用"),
    }
    if reasoning:
        out["reasoning"] = reasoning
    return out
