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


def test_handeye_and_end_effector_calibration_export_import_roundtrip(monkeypatch):
    import pytest
    from fastapi import HTTPException
    from so101 import kinematics
    from so101.api.routers import calibration as cal_router
    from so101.kinematics import gripper as ee_mod

    store: dict[str, str] = {}
    monkeypatch.setattr(cal_router.settings_repo, "get", lambda k: store.get(k))
    monkeypatch.setattr(cal_router.settings_repo, "set", lambda k, v: store.__setitem__(k, v))
    monkeypatch.setattr(ee_mod.settings_repo, "get", lambda k: store.get(k))
    monkeypatch.setattr(ee_mod.settings_repo, "set", lambda k, v: store.__setitem__(k, v))
    monkeypatch.setattr(ee_mod.settings_repo, "delete", lambda k: store.pop(k, None))
    ee_mod.refresh_end_effector_calib()

    # 1. 手眼标定导入（含仅给出 P1~P4 时自动求解单应性矩阵）+ 导出往返
    handeye_payload = {
        "schema": "so101.handeye_calibration.v1",
        "calibration": {
            "calibrated": True,
            "image_width": 640,
            "image_height": 480,
            "scan_ticks": {"1": 2000, "2": 1650, "3": 2550, "4": 2500, "5": 1024, "6": 2950},
            "points": {
                "P1": {"u": 180, "v": 300, "x_mm": 210.0, "y_mm": 105.0, "z_mm": -1.0},
                "P2": {"u": 440, "v": 270, "x_mm": 225.0, "y_mm": -60.0, "z_mm": -1.0},
                "P3": {"u": 165, "v": 130, "x_mm": 315.0, "y_mm": 108.0, "z_mm": -9.0},
                "P4": {"u": 420, "v": 100, "x_mm": 330.0, "y_mm": -48.0, "z_mm": -8.0},
                "P0": {"u": 300, "v": 200, "x_mm": 268.0, "y_mm": 26.0, "z_mm": -5.0},
            },
        },
    }
    res_hi = cal_router.import_handeye_calibration(handeye_payload)
    assert res_hi["ok"] is True
    assert res_hi["calibration"]["calibrated"] is True
    assert res_hi["calibration"]["finalized"] is True
    assert res_hi["calibration"]["homography"] is not None
    assert res_hi["calibration"]["surface_z_mm"] is not None
    exported_h = cal_router.export_handeye_calibration()
    assert exported_h["schema"] == "so101.handeye_calibration.v1"
    assert exported_h["calibration"]["points"]["P1"]["x_mm"] == 210.0

    # 已锁定手眼标定不允许直接修改点位或重新解算，必须 reset 后解锁
    with pytest.raises(HTTPException):
        cal_router.record_point_pixel(cal_router.PointPixelRequest(point_id="P1", u=100, v=100))
    with pytest.raises(HTTPException):
        cal_router.solve_calibration()
    cal_router.reset_calibration()
    handeye_payload["calibration"]["finalized"] = False
    res_hi_open = cal_router.import_handeye_calibration(handeye_payload)
    assert res_hi_open["calibration"]["finalized"] is False
    res_fin_h = cal_router.finalize_handeye_calibration()
    assert res_fin_h["calibration"]["finalized"] is True

    # 错传末端文件到手眼接口时应给出清晰中文提示
    with pytest.raises(HTTPException):
        cal_router.import_handeye_calibration({"schema": "so101.end_effector_calibration.v1", "calibration": {}})

    # 2. 末端标定导入 + 导出往返 + 非法物理范围拦截
    ee_payload = {
        "schema": "so101.end_effector_calibration.v1",
        "calibration": {
            "calibrated": True,
            "gripper_calibrated": True,
            "tcp_calibrated": True,
            "open_tick": 3060,
            "close_tick": 1595,
            "hold_min_tick": 1680,
            "hold_max_tick": 2650,
            "relief_ticks": 35,
            "tip_x_mm": -6.5,
            "tip_y_mm": 0.4,
            "tip_z_mm": -97.5,
        },
    }
    res_ei = cal_router.import_end_effector_calibration(ee_payload)
    assert res_ei["ok"] is True
    assert res_ei["calibration"]["open_tick"] == 3060
    assert res_ei["calibration"]["tip_z_mm"] == -97.5
    assert res_ei["calibration"]["finalized"] is True
    assert kinematics.gripper_open_tick() == 3060
    exported_e = cal_router.export_end_effector_calibration()
    assert exported_e["schema"] == "so101.end_effector_calibration.v1"
    assert exported_e["calibration"]["tip_x_mm"] == -6.5

    # 已锁定末端标定不允许直接修改参数，必须 reset 解锁后方可编辑及重新锁定
    with pytest.raises(HTTPException):
        cal_router.save_end_effector_params(cal_router.EndEffectorSaveRequest(tip_z_mm=-95.0))
    cal_router.reset_end_effector()
    res_save = cal_router.save_end_effector_params(cal_router.EndEffectorSaveRequest(tip_z_mm=-96.0))
    assert res_save["calibration"]["finalized"] is False
    res_fin_e = cal_router.finalize_end_effector_calibration()
    assert res_fin_e["calibration"]["finalized"] is True

    # 非法行程（差值过小）与错传手眼配置均应报错
    with pytest.raises(HTTPException):
        cal_router.import_end_effector_calibration({"open_tick": 1600, "close_tick": 1590})
    with pytest.raises(HTTPException):
        cal_router.import_end_effector_calibration({"schema": "so101.handeye_calibration.v1", "calibration": {}})
