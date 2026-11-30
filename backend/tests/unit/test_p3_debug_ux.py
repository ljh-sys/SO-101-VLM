"""P3 后端调试体验能力单元测试：VLM 连通性与模型拉取 + 舵机状态码中文翻译。"""
from __future__ import annotations

import json
from typing import Any

from so101.hardware.servo_bus import describe_status_bits
from so101.integrations.llm import (
    build_models_endpoint,
    fetch_available_models,
    test_vlm_connectivity,
)


class _FakeHTTPResp:
    def __init__(self, payload: dict[str, Any]) -> None:
        self._raw = json.dumps(payload, ensure_ascii=False).encode("utf-8")

    def read(self) -> bytes:
        return self._raw

    def __enter__(self) -> "_FakeHTTPResp":
        return self

    def __exit__(self, *args: Any) -> None:
        return None


def test_build_models_endpoint_variants():
    assert build_models_endpoint("https://api.openai.com/v1") == "https://api.openai.com/v1/models"
    assert build_models_endpoint("https://api.openai.com") == "https://api.openai.com/v1/models"
    assert build_models_endpoint("https://proxy.example/v1/chat/completions") == "https://proxy.example/v1/models"
    assert build_models_endpoint("https://proxy.example/v1/responses") == "https://proxy.example/v1/models"
    assert build_models_endpoint("https://open.bigmodel.cn/api/paas/v4") == "https://open.bigmodel.cn/api/paas/v4/models"


def test_fetch_available_models_parses_openai_and_gemini_formats(monkeypatch):
    def fake_urlopen_openai(req, timeout=10):
        assert req.full_url == "https://api.openai.com/v1/models"
        assert req.headers.get("Authorization") == "Bearer sk-test"
        return _FakeHTTPResp({"data": [{"id": "gpt-4o"}, {"id": "gpt-6.2-astra"}, {"id": "gpt-4o"}]})

    monkeypatch.setattr("urllib.request.urlopen", fake_urlopen_openai)
    res = fetch_available_models("https://api.openai.com/v1", "sk-test")
    assert res["ok"] is True
    assert res["models"] == ["gpt-4o", "gpt-6.2-astra"]
    assert res["count"] == 2

    def fake_urlopen_gemini(req, timeout=10):
        return _FakeHTTPResp({"models": [{"name": "models/gemini-2.5-pro"}, {"name": "models/gemini-2.5-flash"}]})

    monkeypatch.setattr("urllib.request.urlopen", fake_urlopen_gemini)
    res2 = fetch_available_models("https://generativelanguage.googleapis.com/v1beta", "")
    assert res2["models"] == ["gemini-2.5-flash", "gemini-2.5-pro"]


def test_vlm_connectivity_checks_vision_in_chat_and_responses_modes(monkeypatch):
    captured: list[tuple[str, dict[str, Any]]] = []

    def fake_urlopen(req, timeout=20):
        body = json.loads(req.data.decode("utf-8"))
        captured.append((req.full_url, body))
        if req.full_url.endswith("/responses"):
            return _FakeHTTPResp({"output_text": "OK"})
        return _FakeHTTPResp({"choices": [{"message": {"content": "OK"}}]})

    monkeypatch.setattr("urllib.request.urlopen", fake_urlopen)

    # 1. Chat Completions 多模态模式
    res_chat = test_vlm_connectivity(
        base_url="https://api.openai.com/v1",
        api_key="sk-demo",
        model="gpt-4o",
        check_vision=True,
    )
    assert res_chat["ok"] is True
    assert res_chat["api_mode"] == "chat"
    assert res_chat["vision_checked"] is True
    assert res_chat["reply"] == "OK"
    url1, body1 = captured[0]
    assert url1.endswith("/chat/completions")
    parts1 = body1["messages"][0]["content"]
    assert any(p.get("type") == "image_url" and "data:image/jpeg;base64," in p["image_url"]["url"] for p in parts1)

    # 2. Responses API 多模态模式
    res_resp = test_vlm_connectivity(
        base_url="https://api.openai.com/v1",
        api_key="sk-demo",
        model="gpt-6.2-astra",
        check_vision=True,
    )
    assert res_resp["ok"] is True
    assert res_resp["api_mode"] == "responses"
    assert res_resp["reply"] == "OK"
    url2, body2 = captured[1]
    assert url2.endswith("/responses")
    parts2 = body2["input"][0]["content"]
    assert any(p.get("type") == "input_image" and "data:image/jpeg;base64," in p["image_url"] for p in parts2)


def test_servo_status_bits_chinese_translation():
    assert describe_status_bits(0x01) == "电压异常"
    assert describe_status_bits(0x04) == "过热保护"
    assert describe_status_bits(0x20) == "过载堵转"
    assert describe_status_bits(0x24) == "过热保护、过载堵转"
    assert describe_status_bits(0x10) == "通信校验错误"


def test_manual_jog_preserves_current_wrist_roll():
    from so101 import kinematics
    from so101.motion.commands import parse_and_apply_command

    # 构造 roll=-90° 的悬停姿态（与实机一致）
    sol, _, _ = kinematics.solve_ik_flexible_pitch(190.0, 0.0, 90.0, 90.0, -90.0, kinematics.SAFE_HOME_TICKS)
    assert sol is not None
    curr = dict(kinematics.SAFE_HOME_TICKS)
    curr.update(sol)
    j5_before = curr[5]

    for action in ("向前", "向后", "向左", "向右", "向上", "向下"):
        target, _, desc = parse_and_apply_command(action, 15.0, curr)
        assert target is not None, f"{action} failed: {desc}"
        assert abs(target[5] - j5_before) <= 3, f"{action} rotated J5 from {j5_before} to {target[5]}"
