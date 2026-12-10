"""System Prompt 前缀缓存、Token 遥测、轨迹质检告警与标定路由拆分单元测试。"""
from __future__ import annotations

import numpy as np

from so101.agent.harness import HarnessMetrics
from so101.agent.prompts import build_system_prompt
from so101.api.routers.calibration import router as calibration_router
from so101.dataset.quality import inspect_episode_trajectory_warnings
from so101.integrations.llm import extract_usage_telemetry


def test_system_prompt_keeps_static_prefix_for_kv_caching() -> None:
    """不同指令与子任务进度共享超长静态前缀，且动态用户任务位于防错规则之后。"""
    p1 = build_system_prompt(
        "把红球放进左木盒",
        handeye_calibrated=True,
        surface_z_mm=-5.0,
        depth_available=True,
    )
    p2 = build_system_prompt(
        "把绿球放进右纸杯",
        handeye_calibrated=True,
        surface_z_mm=-5.0,
        depth_available=True,
        subtask_note="【当前执行阶段 2/3】",
    )
    # 找出最长公共前缀长度
    prefix_len = 0
    for c1, c2 in zip(p1, p2):
        if c1 != c2:
            break
        prefix_len += 1
    assert prefix_len >= 2200, f"静态前缀过短({prefix_len})，无法有效命中 Prompt Cache"
    assert p1.index("【防错与明确收尾纪律】") < p1.index("【用户任务】")
    assert p2.index("【防错与明确收尾纪律】") < p2.index("【用户任务】")


def test_extract_usage_telemetry_and_harness_metrics_aggregation() -> None:
    """兼容 Chat Completions 与 Responses API usage 提取，并在 HarnessMetrics 中累计缓存命中率。"""
    u_chat = extract_usage_telemetry(
        {
            "usage": {
                "prompt_tokens": 2000,
                "completion_tokens": 300,
                "total_tokens": 2300,
                "prompt_tokens_details": {"cached_tokens": 1500},
                "completion_tokens_details": {"reasoning_tokens": 180},
            }
        }
    )
    assert u_chat == {
        "prompt_tokens": 2000,
        "cached_tokens": 1500,
        "completion_tokens": 300,
        "reasoning_tokens": 180,
        "total_tokens": 2300,
    }

    u_resp = extract_usage_telemetry(
        {
            "usage": {
                "input_tokens": 1000,
                "output_tokens": 200,
                "input_tokens_details": {"cached_tokens": 600},
                "output_tokens_details": {"reasoning_tokens": 90},
            }
        }
    )
    assert u_resp["prompt_tokens"] == 1000
    assert u_resp["cached_tokens"] == 600
    assert u_resp["reasoning_tokens"] == 90

    metrics = HarnessMetrics()
    metrics.record_llm(1200, u_chat)
    metrics.record_llm(800, u_resp)
    snap = metrics.to_dict()
    tu = snap["token_usage"]
    assert tu["prompt_tokens"] == 3000
    assert tu["cached_tokens"] == 2100
    assert tu["completion_tokens"] == 500
    assert tu["reasoning_tokens"] == 270
    assert tu["cache_hit_pct"] == 70.0


def test_trajectory_quality_warnings_detect_dirty_episodes_and_pass_clean_ones() -> None:
    """轨迹体检准确检出死帧过多、采样断层、夹爪无动作，且对正常抓放轨迹零误报。"""
    n = 40
    t_clean = np.linspace(0.0, (n - 1) / 30.0, n, dtype=np.float32)
    s_clean = np.zeros((n, 6), dtype=np.float32)
    s_clean[:, 0] = np.linspace(0.0, 25.0, n)
    s_clean[:, 5] = np.linspace(95.0, 25.0, n)
    assert inspect_episode_trajectory_warnings(0, s_clean, t_clean) == []

    # 1. 静止死帧 >60% + 夹爪全程无动作 + 采样断层
    s_dirty = np.zeros((n, 6), dtype=np.float32)
    s_dirty[:5, 0] = np.linspace(0.0, 10.0, 5)
    s_dirty[5:, 0] = 10.0  # 34/39 ≈ 87% 静止
    s_dirty[:, 5] = 80.0  # 夹爪变化 0%
    t_dirty = t_clean.copy()
    t_dirty[20:] += 0.25  # 250ms 卡顿断层
    warns = inspect_episode_trajectory_warnings(2, s_dirty, t_dirty)
    joined = "\n".join(warns)
    assert "静止死帧占比偏高" in joined
    assert "采样间隔出现卡顿抖动" in joined
    assert "夹爪开合变化过小" in joined


def test_calibration_router_preserves_handeye_and_end_effector_routes() -> None:
    """拆分 calibration.py 后所有手眼与末端标定接口路径保持 100% 完整一致。"""
    from fastapi import FastAPI

    app = FastAPI()
    app.include_router(calibration_router)
    paths = set(app.openapi()["paths"].keys())
    expected = {
        "/api/calibration/state",
        "/api/calibration/solve",
        "/api/calibration/verify-goto",
        "/api/calibration/end-effector/state",
        "/api/calibration/end-effector/record-gripper",
        "/api/calibration/end-effector/tcp/solve",
        "/api/calibration/end-effector/import",
    }
    assert expected.issubset(paths), f"缺失标定路由: {expected - paths}"
