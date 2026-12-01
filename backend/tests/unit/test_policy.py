"""本地 ACT 策略发现、纯 PyTorch 推理与 API 路由单元测试。"""
from __future__ import annotations

import numpy as np

from so101.api.app import create_app
from so101.policy.act_model import ACTPolicyRuntime
from so101.policy.registry import inspect_model, list_local_models, resolve_pretrained_dir


def test_local_act_model_discovery_and_cpu_inference() -> None:
    models = list_local_models()
    ids = [m["id"] for m in models]
    assert "tennis_pick_act" in ids

    meta = inspect_model("tennis_pick_act")
    assert meta["type"] == "act"
    assert meta["chunk_size"] == 50
    assert meta["state_dim"] == 6
    assert meta["action_dim"] == 6

    rt = ACTPolicyRuntime(resolve_pretrained_dir("tennis_pick_act"), device="cpu")
    dummy_img = np.full((480, 640, 3), 120, dtype=np.uint8)
    dummy_state = [-6.8, -36.8, 2.4, 97.9, -98.8, 99.3]
    chunk, infer_ms = rt.predict_chunk(dummy_state, dummy_img)
    assert chunk.shape == (50, 6)
    assert np.isfinite(chunk).all()
    assert infer_ms > 0.0
    # 输出角度与夹爪开度位于合理物理区间
    assert np.all(np.abs(chunk[:, :5]) < 200.0)
    assert np.all((chunk[:, 5] > -20.0) & (chunk[:, 5] < 120.0))


def test_policy_api_routes_registered() -> None:
    app = create_app()
    openapi_paths = set(app.openapi()["paths"].keys())
    assert "/api/policies" in openapi_paths
    assert "/api/policies/status" in openapi_paths
    assert "/api/policies/stop" in openapi_paths
    assert "/api/policies/{model_id}" in openapi_paths
    assert "/api/policies/{model_id}/start" in openapi_paths
