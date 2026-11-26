"""OpenAI 兼容的 Chat Completions 客户端。"""
from __future__ import annotations

import json
import time
import urllib.error
import urllib.request
import uuid
from typing import Any

from so101.core.errors import ConfigurationError
from so101.repositories import settings_repo

_TRANSIENT_HTTP_CODES = {429, 500, 502, 503, 504}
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
    if not cfg.get("llm_api_key"):
        raise ConfigurationError("未配置大模型 API Key，请先到「设置」页面配置")
    return cfg


def build_chat_endpoint(raw_base: str) -> str:
    base = (raw_base or "https://api.openai.com/v1").strip().rstrip("/")
    if base.endswith("/chat/completions"):
        return base
    if not base.endswith("/v1"):
        base += "/v1"
    return f"{base}/chat/completions"


def extract_json_fallback(text: str) -> tuple[str, dict[str, Any]] | None:
    """解析模型输出的 JSON 文本动作。"""
    clean = text.strip()
    if "```json" in clean:
        clean = clean.split("```json")[1].split("```")[0].strip()
    elif "```" in clean:
        clean = clean.split("```")[1].split("```")[0].strip()
    start = clean.find("{")
    end = clean.rfind("}")
    if start == -1 or end == -1 or end <= start:
        return None
    try:
        obj = json.loads(clean[start : end + 1])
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


def call_llm_step(
    cfg: dict[str, str],
    messages: list[dict[str, Any]],
    tools: list[dict[str, Any]],
) -> dict[str, Any]:
    """调用 Chat Completions，失败时退避重试。"""
    endpoint = build_chat_endpoint(cfg.get("llm_base_url", ""))

    payload: dict[str, Any] = {
        "model": cfg["llm_model"],
        "messages": messages,
        "tools": tools,
        "tool_choice": "auto",
        "temperature": 0.2,
        "max_tokens": 4096,
    }

    t0 = time.monotonic()
    last_err: Exception | None = None
    data: dict[str, Any] | None = None
    backoff_delays = (0.8, 1.8, 3.2)

    for attempt in range(len(backoff_delays) + 1):
        req = urllib.request.Request(
            endpoint,
            data=json.dumps(payload).encode("utf-8"),
            headers={
                "Content-Type": "application/json",
                "Authorization": f"Bearer {cfg['llm_api_key']}",
            },
        )
        try:
            with urllib.request.urlopen(req, timeout=45) as resp:
                data = json.loads(resp.read().decode("utf-8"))
            break
        except urllib.error.HTTPError as exc:
            body = exc.read().decode("utf-8", errors="replace")
            # 端点不支持 tools 时去掉后重试
            if "tools" in payload and exc.code in (400, 422) and "tool" in body.lower():
                payload.pop("tools", None)
                payload.pop("tool_choice", None)
                last_err = exc
                continue
            body_l = body.lower()
            is_transient = exc.code in _TRANSIENT_HTTP_CODES or any(m in body_l for m in _TRANSIENT_MARKERS)
            if is_transient and attempt < len(backoff_delays):
                last_err = exc
                time.sleep(backoff_delays[attempt])
                continue
            raise RuntimeError(f"大模型 API 请求失败 HTTP {exc.code}: {body[:300]}") from exc
        except Exception as exc:
            last_err = exc
            if attempt < len(backoff_delays):
                time.sleep(backoff_delays[attempt])
                continue

    if data is None:
        raise RuntimeError(f"大模型 API 请求异常: {last_err}")

    latency_ms = int((time.monotonic() - t0) * 1000)
    choice = (data.get("choices") or [{}])[0]
    message = choice.get("message") or {}
    content = (message.get("content") or "").strip()
    reasoning = (message.get("reasoning_content") or "").strip()
    tool_calls = message.get("tool_calls") or []

    if tool_calls:
        tc = tool_calls[0]
        fn = tc.get("function") or {}
        tool_name = str(fn.get("name", "")).strip()
        raw_args = fn.get("arguments", "{}")
        try:
            args = json.loads(raw_args) if isinstance(raw_args, str) else dict(raw_args)
        except json.JSONDecodeError:
            args = {}
        return {
            "latency_ms": latency_ms,
            "assistant_message": message,
            "tool_call_id": tc.get("id") or f"call_{uuid.uuid4().hex[:8]}",
            "has_native_tool_call": True,
            "tool_name": tool_name,
            "tool_args": args,
            "thought": args.get("why") or reasoning or content or f"调用 {tool_name}",
        }

    # 没有原生 tool_call 时尝试解析 JSON 文本
    parsed = extract_json_fallback(content)
    if parsed is not None:
        tool_name, args = parsed
        return {
            "latency_ms": latency_ms,
            "assistant_message": {"role": "assistant", "content": content},
            "tool_call_id": None,
            "has_native_tool_call": False,
            "tool_name": tool_name,
            "tool_args": args,
            "thought": args.get("why") or reasoning or content,
        }

    return {
        "latency_ms": latency_ms,
        "assistant_message": {"role": "assistant", "content": content},
        "tool_call_id": None,
        "has_native_tool_call": False,
        "tool_name": "",
        "tool_args": {},
        "thought": reasoning or content or "模型未返回有效工具调用",
    }
