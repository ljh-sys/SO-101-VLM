"""OpenAI 兼容的大模型客户端（支持 Chat Completions 与 Responses API）。"""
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


def _post_json_with_retry(
    endpoint: str,
    api_key: str,
    payload: dict[str, Any],
) -> tuple[dict[str, Any], int]:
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
                "Authorization": f"Bearer {api_key}",
            },
        )
        try:
            with urllib.request.urlopen(req, timeout=45) as resp:
                data = json.loads(resp.read().decode("utf-8"))
            break
        except urllib.error.HTTPError as exc:
            body = exc.read().decode("utf-8", errors="replace")
            body_l = body.lower()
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
    return data, latency_ms


def _call_responses_step(
    cfg: dict[str, str],
    messages: list[dict[str, Any]],
    tools: list[dict[str, Any]],
) -> dict[str, Any]:
    endpoint = build_responses_endpoint(cfg.get("llm_base_url", ""))
    instructions, input_items = _convert_messages_for_responses(messages)
    resp_tools = _convert_tools_for_responses(tools)

    payload: dict[str, Any] = {
        "model": cfg["llm_model"],
        "input": input_items,
        "max_output_tokens": 4096,
    }
    if instructions:
        payload["instructions"] = instructions
    if resp_tools:
        payload["tools"] = resp_tools
        payload["tool_choice"] = "auto"

    data, latency_ms = _post_json_with_retry(endpoint, cfg["llm_api_key"], payload)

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
        try:
            args = json.loads(raw_args) if isinstance(raw_args, str) else dict(raw_args)
        except json.JSONDecodeError:
            args = {}
        assistant_message = {
            "role": "assistant",
            "content": content,
            "tool_calls": [
                {
                    "id": call_id,
                    "type": "function",
                    "function": {
                        "name": tool_name,
                        "arguments": raw_args if isinstance(raw_args, str) else json.dumps(args, ensure_ascii=False),
                    },
                }
            ],
        }
        return {
            "latency_ms": latency_ms,
            "assistant_message": assistant_message,
            "tool_call_id": call_id,
            "has_native_tool_call": True,
            "tool_name": tool_name,
            "tool_args": args,
            "thought": args.get("why") or reasoning or content or f"调用 {tool_name}",
        }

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


def call_llm_step(
    cfg: dict[str, str],
    messages: list[dict[str, Any]],
    tools: list[dict[str, Any]],
) -> dict[str, Any]:
    """调用大模型单步决策（自动适配 Chat Completions 与 Responses API），失败时退避重试。"""
    if use_responses_api(cfg):
        return _call_responses_step(cfg, messages, tools)

    endpoint = build_chat_endpoint(cfg.get("llm_base_url", ""))

    payload: dict[str, Any] = {
        "model": cfg["llm_model"],
        "messages": messages,
        "tools": tools,
        "tool_choice": "auto",
        "temperature": 0.2,
        "max_tokens": 4096,
    }

    data, latency_ms = _post_json_with_retry(endpoint, cfg["llm_api_key"], payload)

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
